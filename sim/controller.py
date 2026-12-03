"""Track-control decisions from main_joint_test.c, with an optional PD variant."""

import numpy as np


SAMPLE_COUNT = 7
SAMPLE_GAP = 0.008
# Left IV, right I. v16 filters in ADC units before converting to darkness.
WHITE = np.array([454, 466])
DARK = np.array([267, 247])


def filtered_darkness(samples, white=WHITE, dark=DARK):
    samples = np.asarray(samples)
    center = np.median(samples, axis=0)
    deviation = np.abs(samples - center)
    accepted = deviation <= np.maximum(12, 3 * np.median(deviation, axis=0))
    count = accepted.sum(axis=0)
    adc = ((samples * accepted).sum(axis=0) + count // 2) // count
    return np.clip(100 * (white - adc) // (white - dark), 0, 100)


def side(left, right, dark_floor, light_ceiling):
    if right >= dark_floor and left <= light_ceiling:
        return 1
    if left >= dark_floor and right <= light_ceiling:
        return -1
    return 0


class SweepHint:
    def __init__(self, white=WHITE, dark=DARK):
        self.white = white
        self.dark = dark
        self.samples = []
        self.candidate = 0
        self.agreement = 0
        self.direction = 0

    def observe(self, adc):
        self.samples.append(adc)
        if len(self.samples) < SAMPLE_COUNT:
            return
        recent = self.samples[-SAMPLE_COUNT:]
        candidate = side(*filtered_darkness(recent, self.white, self.dark), 68, 28)
        if candidate != self.candidate:
            self.candidate = candidate
            self.agreement = 1
        elif candidate and self.agreement < 2:
            self.agreement += 1
            self.direction = candidate


class LineController:
    steering_deadband = 14
    direction_threshold = 18
    edge_dark = 32
    edge_light = 16
    correction_limit = 18
    corner_ticks = 56

    def __init__(self, stride, derivative_gain=0.0):
        self.stride = stride
        self.derivative_gain = derivative_gain
        self.last_direction = 0
        self.previous_edge = 0
        self.previous_error = None
        self.correction = 0
        self.last_travel = (stride, stride)
        self.search_steps = 0
        self.corner_steps = 0

    @property
    def line_minimum(self):
        return 23 if self.search_steps else 13

    def pivot(self, direction):
        if self.corner_steps >= 8:
            return "corner_limit", None
        self.corner_steps += 1
        self.last_direction = direction
        self.correction = 0
        self.previous_error = None
        return "corner", (self.corner_ticks * direction, -self.corner_ticks * direction)

    def recover(self, direction):
        self.previous_edge = 0
        self.previous_error = None
        if not direction or self.search_steps >= 9:
            return "no_direction" if not direction else "recovery_exhausted", None
        self.last_direction = direction
        self.correction = 0
        self.corner_steps = 0
        self.search_steps += 1
        if self.search_steps <= 2:
            return "backtrack", tuple(-v for v in self.last_travel)
        if self.search_steps <= 5:
            return "search_pivot", (48 * direction, -48 * direction)
        return "search_arc", (42, 6) if direction > 0 else (6, 42)

    def decide(self, left, right, sweep_hint=0):
        if max(left, right) < self.line_minimum:
            return self.recover(sweep_hint or self.last_direction)

        self.search_steps = 0
        edge = side(left, right, self.edge_dark, self.edge_light)
        confirmed_corner = edge and edge in (self.previous_edge, sweep_hint)
        self.previous_edge = edge
        if confirmed_corner:
            return self.pivot(edge)
        if sweep_hint and max(left, right) < 32:
            return self.pivot(sweep_hint)

        self.corner_steps = 0
        error = int(right - left)
        if abs(error) >= self.direction_threshold:
            self.last_direction = 1 if error > 0 else -1
            if self.correction * self.last_direction < 0:
                self.correction = 0
        if abs(error) <= self.steering_deadband:
            self.correction = 0
            target = 0
        else:
            change = 0 if self.previous_error is None else error - self.previous_error
            target = int(error * 2 / 3 + self.derivative_gain * change)
        self.previous_error = error
        target = max(-self.correction_limit, min(self.correction_limit, target))
        self.correction = max(self.correction - 12, min(self.correction + 12, target))
        stride = self.stride - (6 if abs(error) >= 24 else 0)
        self.last_travel = (stride + self.correction, stride - self.correction)
        return "follow", self.last_travel
