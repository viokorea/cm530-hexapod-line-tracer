"""Polyline geometry for the benchmark's tape, route progress and finish gate."""

import numpy as np


def project_to_segments(points, starts, directions, lengths):
    relative = np.atleast_2d(points)[:, None, :] - starts
    along = np.sum(relative * directions, axis=2)
    clipped = np.clip(along, 0, lengths)
    distance = np.linalg.norm(relative - clipped[..., None] * directions, axis=2)
    return clipped, distance


def arc(center, radius, start, end):
    count = int(np.ceil(radius * abs(end - start) / 0.09)) + 1
    angles = np.linspace(start, end, count)
    return np.asarray(center) + radius * np.column_stack((np.cos(angles), np.sin(angles)))


def s_bend(start):
    x, y = start
    radius = 0.48
    angle = np.pi / 3
    first = arc((x, y + radius), radius, -np.pi / 2, angle - np.pi / 2)
    end_x, end_y = first[-1]
    second = arc((end_x + radius * np.sin(angle), end_y - radius * np.cos(angle)),
                 radius, angle + np.pi / 2, np.pi / 2)
    return first.tolist() + second[1:].tolist()


def courses(scale=(1.0, 1.0)):
    quarter = arc((0.65, 0.48), 0.48, -np.pi / 2, 0).tolist()
    hairpin = arc((0.80, 0.23), 0.23, -np.pi / 2, np.pi / 2).tolist()
    bend = s_bend((0.65, 0.0))
    x, y = bend[-1]
    suite = {
        "straight": [(0, 0), (1.8, 0)],
        "curve": [(0, 0), *quarter, (1.13, 1.05)],
        "corner": [(0, 0), (0.80, 0), (0.80, 0.85)],
        "s-bend": [(0, 0), *bend, (x + 0.6, y)],
        "hairpin": [(0, 0), *hairpin, (0.17, 0.46)],
        "mixed": [(0, 0), *bend, (x + 0.55, y), (x + 0.55, y - 0.85)],
    }
    return {name: np.asarray(points) * scale for name, points in suite.items()}


class Track:
    def __init__(self, points):
        points = np.asarray(points, dtype=float)
        self.starts = points[:-1]
        self.vectors = np.diff(points, axis=0)
        self.lengths = np.linalg.norm(self.vectors, axis=1)
        if np.any(self.lengths <= 1e-9):
            raise ValueError("track has consecutive duplicate points")
        self.directions = self.vectors / self.lengths[:, None]
        self.offsets = np.r_[0.0, np.cumsum(self.lengths)]
        self.finish = points[-1]
        self.length = float(self.offsets[-1])
        # The IR sensors are ahead of the chassis. Keep tape past both timing
        # gates so the finish does not itself trigger a loss of the line.
        self.tape_starts = np.vstack((points[0] - 0.20 * self.directions[0], self.starts, self.finish))
        self.tape_directions = np.vstack((self.directions[0], self.directions, self.directions[-1]))
        self.tape_lengths = np.r_[0.20, self.lengths, 0.20]

    def darkness_distance(self, points):
        _, distance = project_to_segments(points, self.tape_starts, self.tape_directions, self.tape_lengths)
        return distance.min(axis=1)

    def progress(self, point, segment):
        # Restrict scoring to neighboring segments, so nearby return lanes do
        # not advance the active route. Prefer the current segment on ties.
        indices = np.array([segment, *range(max(0, segment - 1), segment),
                            *range(segment + 1, min(len(self.starts), segment + 2))])
        along, distance = project_to_segments(point, self.starts[indices], self.directions[indices],
                                              self.lengths[indices])
        closest = int(np.argmin(distance[0]))
        segment = int(indices[closest])
        return segment, float(self.offsets[segment] + along[0, closest]), float(distance[0, closest])

    def crossed_finish(self, previous, current, segment, gate_half_width):
        if segment != len(self.starts) - 1:
            return False
        tangent = self.directions[-1]
        before = float((previous - self.finish) @ tangent)
        after = float((current - self.finish) @ tangent)
        if not before < 0 <= after:
            return False
        crossing = previous + (current - previous) * (-before / (after - before))
        return bool(np.linalg.norm(crossing - self.finish) <= gate_half_width)
