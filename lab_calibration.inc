/* Included only by the lab-cal profile. Commands are armed explicitly with !. */
#include <stdlib.h>
#include <string.h>

#define LAB_CAPACITY 900U
#define LAB_SYNC_PIN GPIO_Pin_12

enum LabJob { LAB_IDLE, LAB_IR, LAB_SERVO, LAB_GAIT, LAB_TRACK, LAB_HOME, LAB_SYNC, LAB_MONITOR, LAB_TEACH,
              LAB_VIDEO_WAIT };
enum LabResult { LAB_START, LAB_DONE, LAB_ABORT, LAB_FAULT, LAB_LIMIT, LAB_BAD_COMMAND };

typedef struct {
    u32 seq;
    u32 time;
    short fields[6];
    byte type;
    byte length;
} LabRow;

static LabRow lab_buffer[LAB_CAPACITY];
static u32 lab_seq, lab_ms, lab_deadline;
static word lab_clock_previous, lab_count, lab_halfstep;
static byte lab_job, lab_aborted, lab_timeout, lab_submillisecond;
static byte lab_released_id;
static word lab_release_position;
#ifdef CM530_LAB02
static word lab_dropped;
static byte lab02_detail, lab02_phase, lab02_reason, lab02_halfstep_limit;

static int lab02_motion(void)
{
    return lab_job == LAB_TRACK || lab02_fixed;
}
#endif

static u32 lab_now(void)
{
    word now = TIM_GetCounter(TIM2);
    u32 ticks = (word)(now - lab_clock_previous) + (u32)lab_submillisecond;
    lab_ms += ticks / 2U;
    lab_submillisecond = (byte)(ticks % 2U);
    lab_clock_previous = now;
    return lab_ms;
}

static void lab_init(void)
{
    RCC_ClocksTypeDef clocks;
    TIM_TimeBaseInitTypeDef timer;
    RCC_GetClocksFreq(&clocks);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    TIM_TimeBaseStructInit(&timer);
    timer.TIM_Prescaler = (word)((clocks.PCLK1_Frequency == clocks.HCLK_Frequency ?
                                 clocks.PCLK1_Frequency : 2U * clocks.PCLK1_Frequency) / 2000U - 1U);
    timer.TIM_Period = 65535U;
    TIM_TimeBaseInit(TIM2, &timer);
    TIM_Cmd(TIM2, ENABLE);
    GPIO_ResetBits(GPIOB, LAB_SYNC_PIN);
#ifdef CM530_LAB02
    TX("CM530 LAB02 BOOT\r\n");
#endif
}

static int lab_interrupt(void)
{
    u32 now = lab_now();
    if (lab_job == LAB_IDLE)
        return 0;
    if (lab_deadline && (int)(now - lab_deadline) >= 0)
        lab_timeout = 1U;
    if (USART_GetFlagStatus(USART3, USART_FLAG_RXNE) != RESET) {
        byte key = (byte)USART_ReceiveData(USART3);
        if (key == 'q' || key == 27U)
            lab_aborted = 1U;
    }
    return lab_aborted || lab_timeout;
}

static int lab_wait(u32 milliseconds)
{
    u32 end = lab_now() + milliseconds;
    do {
        if (lab_interrupt())
            return 0;
        uDelay(1000U);
    } while ((int)(lab_now() - end) < 0);
    return !lab_interrupt();
}

static void lab_wait_period(u32 start, u32 period)
{
    u32 elapsed = lab_now() - start;
    if (elapsed < period) (void)lab_wait(period - elapsed);
}

static void lab_emit(const LabRow *row)
{
    byte i;
    TX("@L,"); TXD(row->seq); TX(","); TXD(row->time); TX(",");
    TxDByte_PC(row->type);
    for (i = 0U; i < row->length; ++i) {
        TX(","); TXS(row->fields[i]);
    }
    TX("\r\n");
}

static void lab_row(u32 timestamp, byte type, byte length, int a, int b, int c, int d, int e, int f)
{
    LabRow row = {lab_seq++, timestamp, {a, b, c, d, e, f}, type, length};
    if (lab_job == LAB_GAIT || lab_job == LAB_TRACK) {
        if (lab_count < LAB_CAPACITY)
            lab_buffer[lab_count++] = row;
#ifdef CM530_LAB02
        else if (lab_dropped < 32767U)
            ++lab_dropped;
#endif
    } else {
        lab_emit(&row);
    }
}

static void lab_start(byte job, u32 limit)
{
    lab_count = 0U;
#ifdef CM530_LAB02
    lab_dropped = 0U;
    lab02_reason = 0U;
    lab02_phase = 0U;
#endif
    lab_halfstep = 0U;
    lab_aborted = lab_timeout = 0U;
    lab_job = job;
    lab_deadline = limit ? lab_now() + limit : 0U;
    lab_row(lab_now(), 'R', 2U, job, LAB_START, 0, 0, 0, 0);
}

static void lab_end(byte result)
{
    word index;
    byte job = lab_job;
    u32 finished = lab_now();
    if (lab_aborted) result = LAB_ABORT;
    else if (lab_timeout) result = LAB_LIMIT;
    lab_job = LAB_IDLE;
    lab_deadline = 0U;
    for (index = 0U; index < lab_count; ++index)
        lab_emit(&lab_buffer[index]);
#ifdef CM530_LAB02
    if (job == LAB_GAIT || job == LAB_TRACK) {
        lab_row(finished, 'O', 3U, lab_count, lab_dropped, LAB_CAPACITY, 0, 0, 0);
        if (lab_dropped && result == LAB_DONE) result = LAB_FAULT;
    }
#endif
    lab_count = 0U;
    lab_row(finished, 'R', 2U, job, result, 0, 0, 0, 0);
}

static void lab_ir(word points, word period)
{
    word index;
    lab_start(LAB_IR, 0U);
    for (index = 0U; index < points && !lab_interrupt(); ++index) {
        u32 begin = lab_now();
        IR_Read();
        if (IR_4 > 4095U || IR_1 > 4095U) {
            if (IR_1 > 4095U) TX("IR port I conversion timeout\r\n");
            if (IR_4 > 4095U) TX("IR port IV conversion timeout\r\n");
            lab_end(LAB_FAULT);
            return;
        }
        lab_row(lab_now(), 'I', 2U, IR_4, IR_1, 0, 0, 0, 0);
        lab_wait_period(begin, period);
    }
    lab_end(LAB_DONE);
}

static int lab_position(byte id, word *present)
{
    return dxl_read_register_once(id, P_PRESENT_POSITION_L, 2U, present) == 1 && *present <= 1023U;
}

static Joint *lab_joint(byte id)
{
    byte index;
    for (index = 0U; index < LEG_COUNT; ++index) {
        if (legs[index].hip.id == id) return &legs[index].hip;
        if (legs[index].knee.id == id) return &legs[index].knee;
    }
    return 0;
}

static int lab_joint_limits(byte id, word *low, word *high)
{
    return dxl_read_register_once(id, P_CW_ANGLE_LIMIT_L, 2U, low) == 1 &&
           dxl_read_register_once(id, P_CCW_ANGLE_LIMIT_L, 2U, high) == 1 && *low < *high && *high <= 1023U;
}

static void lab_monitor(word snapshots, word period)
{
    word snapshot;
    byte index;
    lab_start(LAB_MONITOR, 60000U);
    for (index = 0U; index < 2U * LEG_COUNT && !lab_interrupt(); ++index) {
        Joint *joint = index % 2U ? &legs[index / 2U].knee : &legs[index / 2U].hip;
        word low, high;
        int valid = lab_joint_limits(joint->id, &low, &high);
        lab_row(lab_now(), 'L', 4U, joint->id, valid ? low : -1, valid ? high : -1, valid, 0, 0);
    }
    for (snapshot = 0U; snapshot < snapshots && !lab_interrupt(); ++snapshot) {
        u32 start = lab_now();
        for (index = 0U; index < 2U * LEG_COUNT && !lab_interrupt(); ++index) {
            Joint *joint = index % 2U ? &legs[index / 2U].knee : &legs[index / 2U].hip;
            word position, torque;
            int valid = lab_position(joint->id, &position);
            u32 measured = lab_now();
            int torque_ok = dxl_read_register_once(joint->id, P_TORQUE_ENABLE, 1U, &torque) == 1 && torque <= 1U;
            lab_row(measured, 'M', 6U, snapshot, joint->id, valid ? position : -1,
                    torque_ok ? torque : -1, valid, !valid ? 1 : !torque_ok ? 2 : 0);
        }
        lab_wait_period(start, period);
    }
    lab_end(LAB_DONE);
}

static void lab_teach(byte id, int enable)
{
    Joint *joint = lab_joint(id);
    word position, low, high, torque, goal, confirmed;
    lab_start(LAB_TEACH, 2000U);
    stance_ready = 0;
    gait_speed = 0;
    if (!joint || (enable ? lab_released_id != id : lab_released_id != 0U) ||
        !lab_joint_limits(id, &low, &high) || !lab_position(id, &position) || position < low || position > high ||
        !dxl_read_register(id, P_TORQUE_ENABLE, 1U, &torque) || torque != (enable ? 0U : 1U) || lab_interrupt()) {
        lab_end(LAB_FAULT);
        return;
    }
    if (enable) {
        if (abs((int)position - lab_release_position) > 30 || !set_joint_speed(joint, TURN_SPEED)) {
            lab_end(LAB_FAULT);
            return;
        }
        dxl_write_word(id, P_GOAL_POSITION_L, position);
        if (!dxl_read_register(id, P_GOAL_POSITION_L, 2U, &goal) || goal != position ||
            !lab_position(id, &confirmed) || abs((int)confirmed - position) > 2 || lab_interrupt()) {
            lab_end(LAB_FAULT);
            return;
        }
    } else {
        /* Lock out gait even if the torque write succeeds but confirmation fails. */
        lab_released_id = id;
        lab_release_position = position;
    }
    dxl_write_byte(id, P_TORQUE_ENABLE, (byte)enable);
    if (!dxl_read_register(id, P_TORQUE_ENABLE, 1U, &torque) || torque != (word)enable) {
        lab_end(LAB_FAULT);
        return;
    }
    if (enable) lab_released_id = 0U;
    lab_row(lab_now(), 'T', 3U, id, enable, position, 0, 0, 0);
    lab_end(LAB_DONE);
}

static void lab_servo(byte id, int delta, word speed)
{
    Joint *joint = lab_joint(id);
    word position, lower, upper, torque, previous_speed;
    int initial, target, goal, sample;
    u32 begin;
    byte result = LAB_DONE;
    lab_start(LAB_SERVO, 5000U);
    if (!joint || !stance_ready || !lab_position(id, &position) ||
        !dxl_read_register(id, P_CW_ANGLE_LIMIT_L, 2U, &lower) ||
        !dxl_read_register(id, P_CCW_ANGLE_LIMIT_L, 2U, &upper) ||
        !dxl_read_register(id, P_TORQUE_ENABLE, 1U, &torque) || torque != 1U ||
        !dxl_read_register(id, P_MOVING_SPEED_L, 2U, &previous_speed) || previous_speed == 0U || previous_speed > 1023U) {
        lab_end(LAB_FAULT);
        return;
    }
    initial = position;
    target = initial + delta;
    if (upper > 1023U || lower >= upper || initial < lower || initial > upper || target < lower || target > upper ||
        abs(initial - joint->neutral) > 10 || abs(target - joint->neutral) > 35 ||
        lab_interrupt() || !set_joint_speed(joint, speed)) {
        lab_end(LAB_FAULT);
        return;
    }
    gait_speed = 0U;
    goal = initial;
    for (sample = 0; sample < 76 && !lab_interrupt(); ++sample) {
        int valid;
        begin = lab_now();
        if (sample == 20 || sample == 48) {
            goal = sample == 20 ? target : initial;
            dxl_write_word(id, P_GOAL_POSITION_L, (word)goal);
#ifdef CM530_LAB02
            begin = lab_now();
#endif
            lab_row(begin, 'C', 5U, 0, 3, id, goal, speed, 0);
        }
        valid = lab_position(id, &position);
        lab_row(lab_now(), 'S', 5U, id, goal, valid ? position : -1, speed, valid, 0);
        if (!valid) {
            result = LAB_FAULT;
            break;
        }
        lab_wait_period(begin, 20U);
    }
    if (lab_aborted || lab_timeout || result == LAB_FAULT) {
        /* Hold the last verified position if the bus still responds. */
        if (lab_position(id, &position))
            dxl_write_word(id, P_GOAL_POSITION_L, position);
        else
            dxl_write_word(id, P_GOAL_POSITION_L, (word)initial);
        stance_ready = 0;
    }
    if (!set_joint_speed(joint, previous_speed)) {
        result = LAB_FAULT;
        stance_ready = 0;
    }
    lab_end(result);
}

static void lab_track_sample(word left, word right)
{
    if (lab_job == LAB_TRACK)
        lab_row(lab_now(), 'I', 2U, left, right, 0, 0, 0, 0);
}

static void lab_track_event(byte stage, byte edge, int left, int right)
{
#ifdef CM530_LAB02
    if (!lab02_motion()) return;
    lab02_phase = stage;
    if (lab02_fixed && stage == 0U && edge) IR_Read();
#else
    if (lab_job != LAB_TRACK) return;
#endif
    lab_row(lab_now(), 'P', 4U, lab_halfstep, stage, edge, track_search_steps ? 2 : track_corner_steps ? 3 : 1, 0, 0);
    if (stage == 0U && edge)
        lab_row(lab_now(), 'A', 3U, lab_halfstep, left, right, 0, 0, 0);
    if (stage == 2U && !edge) ++lab_halfstep;
}

#ifdef CM530_LAB02
static void lab02_motion_fault(int reason)
{
    if (!lab02_motion() || lab02_reason) return;
    lab02_reason = (byte)reason;
    lab_row(lab_now(), 'E', 3U, lab_halfstep, lab02_phase, reason, 0, 0, 0);
}

static int lab02_room(void)
{
    if (!lab02_motion()) return 1;
    if (lab_halfstep >= lab02_halfstep_limit) return 0;
    /* Reserve a full halfstep including gate retries and the landing command. */
    if (lab_count <= LAB_CAPACITY - 200U) return 1;
    lab02_motion_fault(4);
    return 0;
}

static void lab02_sent(int tripod, int lift)
{
    byte i;
    u32 sent;
    if (!lab02_motion()) return;
    sent = lab_now();
    for (i = 0U; i < LEG_COUNT; ++i) {
        lab_row(sent, 'C', 5U, lab_halfstep, lab02_phase, legs[i].hip.id, hip_target(i), gait_speed, 0);
        lab_row(sent, 'C', 5U, lab_halfstep, lab02_phase, legs[i].knee.id, knee_target(i, tripod, lift), gait_speed, 0);
    }
}

static int lab02_gate_read(byte id, word goal, byte attempt, word *actual)
{
    int valid;
    if (!lab02_motion()) return dxl_read_register(id, P_PRESENT_POSITION_L, 2U, actual);
    if (lab_interrupt()) return 0;
    if (lab02_detail) {
        byte state[7];
        u32 start = lab_now();
        int status = dxl_read_bytes_once(id, P_PRESENT_POSITION_L, 7U, state);
        u32 finish = lab_now();
        valid = status > 0;
        if (valid) *actual = (word)(state[0] | ((word)state[1] << 8));
        lab_row(finish, 'D', 6U, id, valid ? *actual : -1, valid ? state[2] | ((word)state[3] << 8) : -1,
                valid ? state[4] | ((word)state[5] << 8) : -1, valid ? state[6] : -1, finish - start);
        if (!valid && status == 0 && !lab_interrupt())
            valid = dxl_read_register(id, P_PRESENT_POSITION_L, 2U, actual);
    } else {
        valid = dxl_read_register(id, P_PRESENT_POSITION_L, 2U, actual);
    }
    {
        u32 finish = lab_now();
        int error = valid ? (int)*actual - goal : 0;
        lab_row(finish, 'J', 5U, lab_halfstep, lab02_phase, id, valid ? *actual : -1, valid, 0);
        lab_row(finish, 'Q', 6U, lab_halfstep, lab02_phase, attempt + 1U, id, error,
                valid ? (abs(error) <= WALK_JOINT_TOLERANCE ? 1 : 0) : -1);
    }
    return valid && !lab_interrupt();
}

static void lab02_raw_ir(word left, word right)
{
    if (!lab02_motion()) return;
    if (left > 4095U || right > 4095U) lab02_motion_fault(5);
    lab_row(lab_now(), 'U', 2U, left <= 4095U ? left : -1, right <= 4095U ? right : -1, 0, 0, 0, 0);
}

static int lab02_validate_limits(int left, int right, int follow)
{
    byte i;
    if (!stance_ready) return 0;
    for (i = 0U; i < LEG_COUNT; ++i) {
        word low, high;
        int travel = follow ? TRACK_CORNER_TRAVEL : abs(i < 3U ? left : right);
        int hip = legs[i].hip.neutral;
        int knee = legs[i].knee.neutral;
        int lifted = knee + legs[i].knee.direction * WALK_KNEE_LIFT;
        if (lab_interrupt() || !lab_joint_limits(legs[i].hip.id, &low, &high) ||
            hip - travel < low || hip + travel > high ||
            !lab_joint_limits(legs[i].knee.id, &low, &high) ||
            knee < low || knee > high || lifted < low || lifted > high)
            return 0;
    }
    return 1;
}

static void lab02_run(int left, int right, word cycles, int detail, int follow)
{
    word cycle;
    lab_start(follow ? LAB_TRACK : LAB_GAIT, 12000U);
    lab02_fixed = !follow;
    lab02_detail = (byte)detail;
    lab02_halfstep_limit = (byte)(2U * cycles);
    track_stop = 0;
    if (!lab02_validate_limits(left, right, follow)) {
        lab02_motion_fault(6);
        lab02_fixed = 0;
        lab_end(LAB_FAULT);
        return;
    }
    if (follow) run_track();
    else {
        for (cycle = 0U; cycle < cycles && stance_ready && !track_stop && !lab_interrupt(); ++cycle)
            step_once(left, right);
    }
    lab02_fixed = 0;
    lab_end(stance_ready && !lab02_reason ? LAB_DONE : LAB_FAULT);
}
#else

static int lab_phase(byte phase, int lifted, int lift_amount, u32 wait, int detail)
{
    byte i;
    u32 time = lab_now();
    lab_row(time, 'P', 4U, lab_halfstep, phase, 1, 0, 0, 0);
    for (i = 0U; i < LEG_COUNT; ++i) {
        lab_row(time, 'C', 5U, lab_halfstep, phase, legs[i].hip.id, hip_target(i), WALK_SPEED, 0);
        lab_row(time, 'C', 5U, lab_halfstep, phase, legs[i].knee.id, knee_target(i, lifted, lift_amount), WALK_SPEED, 0);
    }
    send_foot_targets(lifted, lift_amount);
    if (!lab_wait(wait)) return 0;
    for (i = 0U; i < LEG_COUNT && !lab_interrupt(); ++i) {
        byte id;
        word value;
        int valid;
        if (!detail && i != 0U && i != 5U) continue;
        id = phase == 1U ? legs[i].hip.id : legs[i].knee.id;
        valid = lab_position(id, &value);
        lab_row(lab_now(), 'J', 5U, lab_halfstep, phase, id, valid ? value : -1, valid, 0);
        if (!valid || abs((int)value - (phase == 1U ? hip_target(i) : knee_target(i, lifted, lift_amount))) > 35)
            return 0;
        if (detail) {
            id = phase == 1U ? legs[i].knee.id : legs[i].hip.id;
            valid = lab_position(id, &value);
            lab_row(lab_now(), 'J', 5U, lab_halfstep, phase, id, valid ? value : -1, valid, 0);
            if (!valid) return 0;
        }
    }
    lab_row(lab_now(), 'P', 4U, lab_halfstep, phase, 0, 0, 0, 0);
    return !lab_interrupt();
}

static void lab_gait(int left, int right, word cycles, int detail)
{
    byte i;
    byte result = LAB_DONE;
    lab_start(LAB_GAIT, 12000U);
    if (!stance_ready) {
        lab_end(LAB_FAULT);
        return;
    }
    for (i = 0U; i < LEG_COUNT; ++i) {
        word torque_hip, torque_knee;
        if (lab_interrupt() || !dxl_read_register(legs[i].hip.id, P_TORQUE_ENABLE, 1U, &torque_hip) ||
            !dxl_read_register(legs[i].knee.id, P_TORQUE_ENABLE, 1U, &torque_knee) || torque_hip != 1U || torque_knee != 1U ||
            (gait_speed != WALK_SPEED && (!set_joint_speed(&legs[i].hip, WALK_SPEED) ||
                                          !set_joint_speed(&legs[i].knee, WALK_SPEED)))) {
            stance_ready = 0;
            lab_end(LAB_FAULT);
            return;
        }
    }
    gait_speed = WALK_SPEED;
    for (; lab_halfstep < 2U * cycles && !lab_interrupt(); ++lab_halfstep) {
        byte tripod = (byte)(lab_halfstep % 2U);
        int max_travel = 0;
        lab_row(lab_now(), 'A', 3U, lab_halfstep, left, right, 0, 0, 0);
        IR_Read();
        lab_row(lab_now(), 'I', 2U, IR_4, IR_1, 0, 0, 0, 0);
        if (!lab_phase(0U, tripod, WALK_KNEE_LIFT, WALK_LIFT_WAIT_MS, detail)) {
            result = LAB_FAULT;
            break;
        }
        for (i = 0U; i < LEG_COUNT; ++i) {
            int offset = (legs[i].tripod == tripod ? 1 : -1) * (i < 3U ? left : right);
            int travel = abs(offset - current_hip_offsets[i]);
            if (travel > max_travel) max_travel = travel;
            current_hip_offsets[i] = offset;
        }
        if (!lab_phase(1U, tripod, WALK_KNEE_LIFT,
                       WALK_SWEEP_SETTLE_MS + (WALK_SWEEP_US_PER_TICK * (u32)max_travel + 999U) / 1000U, detail) ||
            !lab_phase(2U, -1, 0, WALK_LAND_WAIT_MS, detail)) {
            result = LAB_FAULT;
            break;
        }
    }
    if (lab_aborted || lab_timeout || result == LAB_FAULT) {
        send_foot_targets(-1, 0);
        stance_ready = 0;
    }
    lab_end(result);
}

#endif /* CM530_LAB02 */

static void lab_sync(word identifier)
{
    byte pulse;
    lab_start(LAB_SYNC, 3000U);
    for (pulse = 0U; pulse < 3U && !lab_interrupt(); ++pulse) {
        GPIO_SetBits(GPIOB, LAB_SYNC_PIN);
        lab_row(lab_now(), 'Y', 2U, identifier, 1, 0, 0, 0, 0);
        (void)lab_wait(160U);
        GPIO_ResetBits(GPIOB, LAB_SYNC_PIN);
        lab_row(lab_now(), 'Y', 2U, identifier, 0, 0, 0, 0, 0);
        (void)lab_wait(140U);
    }
    lab_end(LAB_DONE);
}

#ifndef CM530_LAB_READONLY
static void lab_video_step(void)
{
    if (!stance_ready || lab_released_id) {
        lab_start(LAB_VIDEO_WAIT, 0U);
        lab_end(LAB_FAULT);
        return;
    }
    lab_start(LAB_VIDEO_WAIT, 0U);
    (void)lab_wait(10000U);
    lab_end(LAB_DONE);
    if (lab_aborted) return;
    lab_sync(1U);
    if (lab_aborted || lab_timeout) return;
    lab_servo(16U, 15, 300U);
    if (!lab_aborted && !lab_timeout) lab_sync(2U);
}
#endif

static void lab_hold_home(void)
{
    byte i;
    for (i = 0U; i < LEG_COUNT; ++i) {
        word position;
        if (lab_position(legs[i].hip.id, &position)) dxl_write_word(legs[i].hip.id, P_GOAL_POSITION_L, position);
        if (lab_position(legs[i].knee.id, &position)) dxl_write_word(legs[i].knee.id, P_GOAL_POSITION_L, position);
    }
    stance_ready = 0;
}

static int lab_number(char **cursor, int *out)
{
    char *at = *cursor;
    int negative;
    int value = 0;
    while (*at == ' ') ++at;
    negative = *at == '-';
    if (negative || *at == '+') ++at;
    if (*at < '0' || *at > '9') return 0;
    do {
        value = value * 10 + (*at++ - '0');
        if (value > 10000) return 0;
    } while (*at >= '0' && *at <= '9');
    if (*at && *at != ' ') return 0;
    *cursor = at;
    *out = negative ? -value : value;
    return 1;
}

static void lab_command(void)
{
    char line[48];
    char *cursor;
    byte used = 0U;
    int values[4];
    int count = 0;
    u32 start = lab_now();
    while (lab_now() - start < 2000U) {
        byte key;
        if (USART_GetFlagStatus(USART3, USART_FLAG_RXNE) == RESET) continue;
        key = (byte)USART_ReceiveData(USART3);
        if (key == 'q' || key == 27U) return;
        if (key == '\n' || key == '\r') break;
        if (used + 1U >= sizeof(line)) return;
        line[used++] = (char)key;
    }
    if (lab_now() - start >= 2000U) return;
    line[used] = '\0';
    cursor = strchr(line, ' ');
    if (cursor) {
        *cursor++ = '\0';
        while (*cursor && count < 4 && lab_number(&cursor, &values[count])) ++count;
        if (*cursor) goto invalid;
    }
    if (strcmp(line, "ir") == 0 && count == 2 && values[0] >= 20 && values[0] <= 200 && values[1] >= 10 && values[1] <= 200)
        lab_ir((word)values[0], (word)values[1]);
    else if (strcmp(line, "sync") == 0 && count == 1 && values[0] >= 0)
        lab_sync((word)values[0]);
    else if (strcmp(line, "monitor") == 0 && count == 2 && values[0] >= 1 && values[0] <= 200 &&
             values[1] >= 100 && values[1] <= 500)
        lab_monitor((word)values[0], (word)values[1]);
#ifndef CM530_LAB_READONLY
    else if (!lab_released_id && strcmp(line, "servo") == 0 && count == 3 && values[0] > 0 && values[0] <= 16 &&
             values[1] && abs(values[1]) <= 30 && values[2] >= 100 && values[2] <= 420)
        lab_servo((byte)values[0], values[1], (word)values[2]);
#ifdef CM530_LAB02
    else if (!lab_released_id && strcmp(line, "fixed") == 0 && count == 4 &&
             abs(values[0]) <= 45 && abs(values[1]) <= 45 && (values[0] || values[1]) &&
             values[2] >= 1 && values[2] <= 5 && (values[3] == 0 || values[3] == 1))
        lab02_run(values[0], values[1], (word)values[2], values[3], 0);
    else if (!lab_released_id && strcmp(line, "follow") == 0 && count == 2 &&
             values[0] >= 1 && values[0] <= 5 && (values[1] == 0 || values[1] == 1))
        lab02_run(0, 0, (word)values[0], values[1], 1);
#else
    else if (!lab_released_id && strcmp(line, "gait") == 0 && count == 4 && abs(values[0]) <= 45 && abs(values[1]) <= 45 &&
             (values[0] || values[1]) && values[2] >= 1 && values[2] <= 5 && (values[3] == 0 || values[3] == 1))
        lab_gait(values[0], values[1], (word)values[2], values[3]);
#endif
    else if (count == 2 && values[0] > 0 && values[0] <= 16 && values[1] == 5300 &&
             (strcmp(line, "release") == 0 || strcmp(line, "lock") == 0))
        lab_teach((byte)values[0], strcmp(line, "lock") == 0);
#ifndef CM530_LAB02
    else if (!lab_released_id && strcmp(line, "track") == 0 && count == 1 && values[0] >= 1 && values[0] <= 25) {
        lab_start(LAB_TRACK, (u32)values[0] * 1000U);
        if (stance_ready) {
            run_track();
            lab_end(stance_ready ? LAB_DONE : LAB_FAULT);
        } else lab_end(LAB_FAULT);
    }
#endif
#endif
    else goto invalid;
    return;
invalid:
    lab_row(lab_now(), 'R', 2U, LAB_IDLE, LAB_BAD_COMMAND, 0, 0, 0, 0);
}

static int lab_key(byte key)
{
    if (key == '!') lab_command();
    else if (key == 'm') lab_monitor(1U, 100U);
    else if (key == 'I') lab_ir(100U, 20U);
#ifdef CM530_LAB_READONLY
    else if (key == '?') print_menu();
    else if (key == 'i' || key == 'p') return 0;
#else
    else if (key == 'v') lab_video_step();
    else if (key == 'R' && !lab_released_id) lab_servo(2U, 15, 300U);
    else if (key == 'K' && !lab_released_id) lab_servo(6U, 15, 300U);
    else if (key == 'o') {
        int ready;
        if (lab_released_id) {
            TX("Home blocked while a joint is released.\r\n");
            return 1;
        }
        lab_start(LAB_HOME, 20000U);
        lab_home_busy = 1;
        ready = home_saved && initialize_stance(home_positions);
        lab_home_busy = 0;
        if (lab_aborted || lab_timeout) lab_hold_home();
        lab_end(ready ? LAB_DONE : LAB_FAULT);
    } else if (key == '?') {
        print_menu();
#ifdef CM530_LAB02
        TX("Lab-02 | !fixed L R cycles detail | !follow cycles detail | !servo ID delta speed | !monitor N ms | !sync ID; q aborts\r\n");
#else
        TX("!ir N ms | !servo ID delta speed | !gait L R cycles detail | !track sec | !sync ID; q aborts\r\n");
#endif
        TX("!monitor snapshots ms reads pose. Support the robot before using manual teach.\r\n");
        TX("v: wait 10 s, flash, supported LF hip step, flash; q aborts\r\n");
        TX("R: supported RF hip step | K: supported LF knee step\r\n");
        TX("I: record 100 IR samples\r\n");
    } else if (key == 'q' || key == 27U) {
        lab_row(lab_now(), 'R', 2U, LAB_IDLE, LAB_ABORT, 0, 0, 0, 0);
    } else if (strchr("12hkwtrgsxy", key) != 0) {
        TX("Use bounded lab commands via ! or ? for help.\r\n");
    } else return 0;
#endif
    return 1;
}
