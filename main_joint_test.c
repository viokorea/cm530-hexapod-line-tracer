/* CM-530 front-left joint and IR check, based on the Week 12 sample. */
#include "stm32f10x_lib.h"
#ifndef CM530_LAP_CANDIDATE
#define CM530_LAP_HOME_OFFSET 0
#define CM530_LAP_STRIDE 32
#define CM530_LAP_LIFT_WAIT_MS 70
#define CM530_LAP_LAND_WAIT_MS 70
#endif
#ifdef CM530_V16_RESIDUAL
#include "v16_residual_43.inc"
#if CM530_LAP_STRIDE > 34
#define CM530_LAP_STRIDE_MAX CM530_LAP_STRIDE
#else
#define CM530_LAP_STRIDE_MAX 34
#endif
static int track_residual_ready;
static int track_residual_previous[2];
static int track_residual_enabled = 1;
static int track_trial_stride = CM530_LAP_STRIDE;
static int track_trial_lift_ms = CM530_LAP_LIFT_WAIT_MS;
static int track_trial_land_ms = CM530_LAP_LAND_WAIT_MS;
#endif
#define word u16
#define byte u8
#define TX TxDString_PC
#define TXD TxDDecimal
#define TXS TxDSigned
/* AX-12A control table addresses */
#define P_TORQUE_ENABLE 24U
#define P_GOAL_POSITION_L 30U
#define P_MOVING_SPEED_L 32U
#define P_CW_ANGLE_LIMIT_L 6U
#define P_CCW_ANGLE_LIMIT_L 8U
#define P_PRESENT_POSITION_L 36U

#define FRONT_LEFT_HIP_ID 16U
#define FRONT_LEFT_KNEE_ID 6U
#define JOG_STEPS 12U
#define JOG_SPEED 35U
#define HIP_TRAVEL 80
#define WALK_HIP_TRAVEL 36
#define KNEE_LIFT 72
#define TURN_SPEED 35U
#define LEG_COUNT 6U
#define LIFT_WAIT_MS 1300U
#define SWEEP_WAIT_MS 2500U
#define LAND_WAIT_MS 1300U
#ifdef CM530_E2_CMA
/* Rounded E2 settings from the MuJoCo study, selected for hardware A/B testing. */
#define WALK_KNEE_LIFT 45
#define WALK_SPEED 368U
#define WALK_LIFT_WAIT_MS 92U
#define WALK_SWEEP_SETTLE_MS 12U
#define WALK_SWEEP_US_PER_TICK 1449U
#define WALK_LAND_WAIT_MS 78U
#define TRACK_TRAVEL 35
#else
#define WALK_KNEE_LIFT 42
#define WALK_SPEED 420U
#define WALK_LIFT_WAIT_MS 70U
#define WALK_SWEEP_SETTLE_MS 25U
#define WALK_SWEEP_US_PER_TICK 1600U
#define WALK_LAND_WAIT_MS 70U
#define TRACK_TRAVEL 30
#endif
#define WALK_JOINT_TOLERANCE 10
#define WALK_POSITION_RECHECK_MS 20U
#define IR_SAMPLE_PERIOD_MS 50U
#define TRACK_SAMPLES 7U
#define TRACK_SAMPLE_GAP_MS 8U
#define TRACK_MIN_ADC_BAND 12U
#define DEFAULT_TRACK_WHITE_I 466
#define DEFAULT_TRACK_WHITE_IV 454
#define DEFAULT_TRACK_DARK_I 247
#define DEFAULT_TRACK_DARK_IV 267
#ifdef CM530_V16_RESIDUAL
#if defined(CM530_IR_SWEEP_CALIBRATION)
/* Average the two directional medians from one-black/one-white plateau samples. */
static word track_white_I = 306U;
static word track_white_IV = 290U;
static word track_dark_I = 167U;
static word track_dark_IV = 144U;
#elif defined(CM530_LAP_FINAL_IR)
/* Calibration measured on the lowered B HOME. */
static word track_white_I = 323U;
static word track_white_IV = 309U;
static word track_dark_I = 217U;
static word track_dark_IV = 180U;
#elif defined(CM530_LAP_CANDIDATE)
/* Calibration after widening and tilting the IR mount. */
static word track_white_I = 329U;
static word track_white_IV = 308U;
static word track_dark_I = 219U;
static word track_dark_IV = 167U;
#else
/* Stationary calibration with the fixed sensor mount, 2026-12-03. */
static word track_white_I = 298U;
static word track_white_IV = 264U;
static word track_dark_I = 158U;
static word track_dark_IV = 179U;
#endif
static word pending_white_I;
static word pending_white_IV;
static int pending_white_ready;
#define TRACK_WHITE_I track_white_I
#define TRACK_WHITE_IV track_white_IV
#define TRACK_DARK_I track_dark_I
#define TRACK_DARK_IV track_dark_IV
#else
#define TRACK_WHITE_I DEFAULT_TRACK_WHITE_I
#define TRACK_WHITE_IV DEFAULT_TRACK_WHITE_IV
#define TRACK_DARK_I DEFAULT_TRACK_DARK_I
#define TRACK_DARK_IV DEFAULT_TRACK_DARK_IV
#endif
#define TRACK_LINE_MIN 13
#define TRACK_REACQUIRE_MIN 23
#ifdef CM530_TRACK_TUNABLE_DEADBAND
static int track_deadband = 18;
#define TRACK_DEADBAND track_deadband
#else
#define TRACK_DEADBAND 14
#endif
#define TRACK_RELIABLE_DIRECTION 18
#ifdef CM530_TRACK_ADAPTIVE_FOLLOW
#define TRACK_MAX_CORRECTION 12
#define TRACK_CORRECTION_SLEW 6
#else
#ifndef TRACK_MAX_CORRECTION
#define TRACK_MAX_CORRECTION 18
#endif
#define TRACK_CORRECTION_SLEW 12
#endif
#define TRACK_SEARCH_TRAVEL 48
#define TRACK_SEARCH_BACK_STEPS 2U
#define TRACK_SEARCH_PIVOT_END 5U
#define TRACK_SEARCH_LIMIT 9U
#define TRACK_SEARCH_OUTER_TRAVEL 42
#define TRACK_SEARCH_INNER_TRAVEL 6
#ifndef TRACK_CORNER_TRAVEL
#define TRACK_CORNER_TRAVEL 56
#endif
#define TRACK_CORNER_LIMIT 8U
#define TRACK_CORNER_DARK 68
#define TRACK_CORNER_LIGHT 28
#define TRACK_EDGE_DARK 32
#define TRACK_EDGE_LIGHT 16
#define TRACK_WEAK_LINE 32
#define HOME_POSITION_TOLERANCE 15
/* CM-530 Dynamixel half-duplex transceiver */
#define DXL_TX_ENABLE_PIN GPIO_Pin_4 /* PB4: HIGH enables TX */
#define DXL_RX_ENABLE_PIN GPIO_Pin_5 /* PB5: HIGH enables RX */
#define DXL_UART_TX_PIN GPIO_Pin_6 /* PB6: USART1 remapped TX */
#define DXL_UART_RX_PIN GPIO_Pin_7 /* PB7: USART1 remapped RX */
/* IR ports */
#define PIN_SIG_MOT1P GPIO_Pin_0
#define PIN_SIG_MOT1M GPIO_Pin_1
#define PIN_SIG_MOT4P GPIO_Pin_8
#define PIN_SIG_MOT4M GPIO_Pin_9
#define PIN_ADC_SELECT0 GPIO_Pin_1
#define PIN_ADC_SELECT1 GPIO_Pin_2
#define SEL_MASK (PIN_ADC_SELECT0 | PIN_ADC_SELECT1)
#define PIN_ADC0 GPIO_Pin_0
#define PIN_VDD_VOLT GPIO_Pin_3
#define PIN_LED_POWER GPIO_Pin_13
#define PIN_PC_TXD GPIO_Pin_10
#define PIN_PC_RXD GPIO_Pin_11
/* IR calibration */
#define CAL_MIN1 240U
#define CAL_MAX1 410U
#define CAL_MIN4 170U
#define CAL_MAX4 350U
#define CAL_CEN1 300U
#define CAL_CEN4 230U
/* IR print / state display (display only) */
#define STEER_SIGN (+1)
#define STEER_RIGHT_ENTER 600
#define STEER_RIGHT_EXIT 350
#define STEER_LEFT_ENTER 500
#define STEER_LEFT_EXIT 300
#define STEER_RATIO_ENTER 40
#define STEER_RATIO_HOLD 20
#define STEER_FILTER_DIV 4
#define IR_PRINT_MS 200U
#define STEER_STRAIGHT 0U
#define STEER_LEFT 1U
#define STEER_RIGHT 2U
#define STEER_LOST 3U
/* "white" = MIN + 80 % of the black-white span */
#define LOST_WHITE_PCT 80
#define WHITE1 (CAL_MIN1 + ((CAL_MAX1 - CAL_MIN1) * LOST_WHITE_PCT) / 100)
#define WHITE4 (CAL_MIN4 + ((CAL_MAX4 - CAL_MIN4) * LOST_WHITE_PCT) / 100)
#define LAST_SIDE_MIN 300
vu32 gwTimingDelay;
/* IR */
word IR_1, IR_4;
static int gDiff, gFDiff, gWinAvg;
static byte gSteer = STEER_STRAIGHT, gIrLostNow, gLastSide = STEER_STRAIGHT;
static byte gRightPct, gLeftPct;
static long gWinSum;
static word gWinCnt, gWinLost, gWinRight, gWinLeft;
void RCC_Configuration(void);
void NVIC_Configuration(void);
void GPIO_Configuration(void);
void ADC_Configuration(void);
void USART_Configuration(u32 baudrate);
void SysTick_Configuration(void);
void __ISR_DELAY(void);
void mDelay(u32);
void uDelay(u32);
void mDelayIR(u32 ms);
int dxl_initialize(int devIndex, int baudnum);
void dxl_write_byte(byte id, byte address, byte value);
void dxl_write_word(byte id, byte address, word value);
void TxDString_PC(const char *p);
void TxDDecimal(u32 value);
void TxDSigned(int value);
void IR_Read(void);
int IR_Diff(void);

static int dxl_read_register(byte id, byte address, byte count, word *value);
static int jog_joint(byte id);
static void calibrate_joint(byte leg);
static void record_direction(int direction);
static void capture_stance(void);
static int initialize_stance(const word positions[]);
static void step_once(int left_travel, int right_travel);
static void run_track(void);
static void track_read_motion_hint(void);
#ifdef CM530_FIELD_PROBE
static void run_cup_probe(void);
#endif
#ifdef CM530_LAP_IR_SPIN
static void run_ir_spin(int direction);
#endif
#ifdef CM530_V16_RESIDUAL
static void track_calibrate_ir(int white);
#endif

typedef struct {
    byte id;
    int direction;
    word neutral;
} Joint;

typedef struct {
    const char *name;
    Joint hip;
    Joint knee;
    byte tripod;
} Leg;

/* Counterclockwise from the front left. Tripod A is group 0. */
static Leg legs[LEG_COUNT] = {
    {"LF", {16U, -1, 0U}, { 6U, -1, 0U}, 0U},
    {"LM", {12U, -1, 0U}, { 1U, -1, 0U}, 1U},
    {"LR", { 5U, -1, 0U}, { 9U, -1, 0U}, 0U},
    {"RR", { 4U,  1, 0U}, {14U, -1, 0U}, 1U},
    {"RM", {11U,  1, 0U}, {10U, -1, 0U}, 0U},
    {"RF", { 2U,  1, 0U}, { 3U, -1, 0U}, 1U}
};

static Joint *pending_direction;
static int calibration_axis;
static int stance_ready;
static word gait_speed;
static int current_hip_offsets[LEG_COUNT];
static int importing_calibration;
static byte imported_count;
static int imported_directions[2U * LEG_COUNT];
static int home_saved = 1;
/* Standing pose averaged with its mirror. Hip ticks reflect about 512;
 * knee ticks use the same direction on both sides. Hip, then knee per leg. */
static word home_positions[2U * LEG_COUNT] = {
    661U, 470 + CM530_LAP_HOME_OFFSET, 515U, 464 + CM530_LAP_HOME_OFFSET,
    379U, 470 + CM530_LAP_HOME_OFFSET, 645U, 470 + CM530_LAP_HOME_OFFSET,
    509U, 464 + CM530_LAP_HOME_OFFSET, 363U, 470 + CM530_LAP_HOME_OFFSET
};
static int importing_home;
static byte imported_home_count;
static word imported_home_value;
static int imported_home_has_value;
static word imported_home_positions[2U * LEG_COUNT];
static int ir_logging;
static u32 ir_samples;
static u32 ir_until_sample;
static const char *ir_position = "unmarked";
static const char *ir_motion = "idle";
static int track_active;
static int track_stop;
/* The physical left sensor (IR1) is connected to CM-530 port IV. */
static int track_sensor_order = -1;
#ifdef CM530_FIELD_PROBE
#define CUP_EDGE_DARK 45
#define CUP_HALF_STEP_LIMIT 60U
static byte cup_calibrated, cup_active, cup_steps, cup_reverse, cup_turn;
static byte cup_hits, cup_edge, cup_edges_without_advance, cup_started;
static int cup_direction;
#endif
static int track_previous_correction;
#ifdef CM530_TRACK_QUICK_RELOSS
#define TRACK_REACQUIRE_VERIFY_STEPS 4U
#define TRACK_REACQUIRE_STRIDE_MAX 20
#define TRACK_QUICK_RELOSS_LIMIT 4U
static byte track_verify_steps;
static byte track_quick_losses;
#endif
#ifdef CM530_TRACK_CORNER_SCAN
#define TRACK_SCAN_FIRST_STEPS 3U
#define TRACK_SCAN_TOTAL_STEPS 9U
static byte track_scan_steps;
static int track_scan_direction;
static int track_recovery_direction;
static int track_error_history[3];
static byte track_error_count, track_error_next;
#endif
static int track_last_direction;
static byte track_search_steps;
static byte track_corner_steps;
static int track_last_left_travel;
static int track_last_right_travel;
static int track_previous_edge_side;
static int track_motion_hint;
static int track_watch_motion;
#ifdef CM530_LAP_IR_SPIN
#define IR_SPIN_CYCLES 13U
static int ir_spin_active;
#ifndef CM530_TRACK_ADAPTIVE_FOLLOW
static int recent_pivot_direction;
static byte recent_pivot_steps;
static int confirm_reverse_pivot;
#endif
#endif
#ifdef CM530_V16_AUTOSTART
#define AUTO_START_BUTTON GPIO_Pin_3
#define AUTO_START_DELAY_MS 10000U
static int auto_home_active;
static int auto_cancelled;

static int auto_stop_requested(void)
{
    if (GPIO_ReadInputDataBit(GPIOB, AUTO_START_BUTTON) == Bit_RESET)
        auto_cancelled = 1;
    if (!track_active && USART_GetFlagStatus(USART3, USART_FLAG_RXNE) != RESET &&
        (byte)USART_ReceiveData(USART3) == 'q')
        auto_cancelled = 1;
    return auto_cancelled;
}
#endif
#ifdef CM530_LAB_CAL
static void lab_init(void);
static int lab_key(byte key);
static int lab_interrupt(void);
static void lab_track_event(byte stage, byte edge, int left, int right);
static void lab_track_sample(word left, word right);
static int lab_home_busy;
#ifdef CM530_LAB02
void TxDByte_PC(byte);
static int lab02_fixed;
static int lab02_motion(void);
static void lab02_sent(int tripod, int lift);
static int lab02_gate_read(byte id, word goal, byte attempt, word *actual);
static int lab02_room(void);
static void lab02_motion_fault(int reason);
static void lab02_raw_ir(word left, word right);
#endif
#endif
static word track_motion_I[TRACK_SAMPLES];
static word track_motion_IV[TRACK_SAMPLES];
static byte track_motion_slot;
static byte track_motion_count;
static int track_motion_candidate;
static byte track_motion_agreement;

static void print_calibration(void)
{
    byte index;
    TX("Calibration h=");
    for (index = 0U; index < LEG_COUNT; ++index)
        TX(legs[index].hip.direction > 0 ? "+" :
           legs[index].hip.direction < 0 ? "-" : "?");
    TX(" k=");
    for (index = 0U; index < LEG_COUNT; ++index)
        TX(legs[index].knee.direction > 0 ? "+" :
           legs[index].knee.direction < 0 ? "-" : "?");
    TX("\r\n");
}

static void import_calibration_key(byte key)
{
    byte index;

    if (key == 0x1BU) {
        importing_calibration = 0;
        TX("Calibration import canceled.\r\n");
        return;
    }
    if (key != '+' && key != '-')
        return;

    imported_directions[imported_count++] = key == '+' ? 1 : -1;
    if (imported_count != 2U * LEG_COUNT)
        return;

    for (index = 0U; index < LEG_COUNT; ++index) {
        legs[index].hip.direction = imported_directions[index];
        legs[index].knee.direction = imported_directions[index + LEG_COUNT];
    }
    importing_calibration = 0;
    stance_ready = 0;
    print_calibration();
}

static void print_home(void)
{
    byte index;
    if (!home_saved) {
        TX("No home pose saved.\r\n");
        return;
    }

    TX("HOME ");
    for (index = 0U; index < 2U * LEG_COUNT; ++index) {
        if (index > 0U)
            TX(",");
        TXD(home_positions[index]);
    }
    TX("\r\n");
}

static void save_home(const word positions[])
{
    byte index;
    for (index = 0U; index < 2U * LEG_COUNT; ++index)
        home_positions[index] = positions[index];
    home_saved = 1;
    print_home();
}

static void import_home_key(byte key)
{
    if (key == 0x1BU) {
        importing_home = 0;
        TX("Home import canceled.\r\n");
        return;
    }

    if (key >= '0' && key <= '9') {
        imported_home_value = (word)(10U * imported_home_value + key - '0');
        imported_home_has_value = imported_home_value <= 1023U;
        if (imported_home_has_value)
            return;
    } else if (key == ' ') {
        return;
    } else if ((key == ',' || key == '\r' || key == '\n') && imported_home_has_value &&
               imported_home_count < 2U * LEG_COUNT) {
        imported_home_positions[imported_home_count++] = imported_home_value;
        imported_home_value = 0U;
        imported_home_has_value = 0;
        if (key == ',' && imported_home_count < 2U * LEG_COUNT)
            return;
        if (key != ',' && imported_home_count == 2U * LEG_COUNT) {
            importing_home = 0;
            stance_ready = 0;
            save_home(imported_home_positions);
            TX("Home loaded. Use o to move to it.\r\n");
            return;
        }
    }

    importing_home = 0;
    TX("Invalid home. Enter exactly 12 comma-separated positions (0-1023).\r\n");
}

#ifdef CM530_TRACK_TUNABLE_DEADBAND
static byte deadband_edit, deadband_digits;
static unsigned int deadband_value;

static void deadband_key(byte key)
{
    if (key == '\r' || key == '\n') {
        if (deadband_digits > 0U && deadband_digits <= 2U && deadband_value <= 30U) {
            track_deadband = (int)deadband_value;
            TX("\r\nStraight deadband set to ");
            TXD((word)track_deadband);
            TX(" percentage points\r\n");
        } else {
            TX("\r\nEnter a number from 0 to 30; setting unchanged.\r\n");
        }
        deadband_edit = 0U;
    } else if (key == 0x1BU) {
        deadband_edit = 0U;
        TX("\r\nDeadband edit canceled.\r\n");
    } else if (key >= '0' && key <= '9' && deadband_digits < 2U) {
        ++deadband_digits;
        deadband_value = deadband_value * 10U + (unsigned int)(key - '0');
        TXD(key - '0');
    } else if ((key == 8U || key == 127U) && deadband_digits > 0U && deadband_digits <= 2U) {
        --deadband_digits;
        deadband_value /= 10U;
        TX("\b \b");
    } else {
        /* Consume the rest of invalid input so digits cannot become jog commands. */
        deadband_digits = 3U;
    }
}
#endif

static void print_menu(void)
{
#if defined(CM530_LAB_READONLY)
    TX("\r\nCM530 lab-readonly protocol 1\r\n");
    TX("m snapshot | !monitor snapshots ms | !ir N ms | !sync ID; q stops capture\r\n");
    return;
#elif defined(CM530_LAB02)
    TX("CM530 lab02 protocol 1+\r\n");
#elif defined(CM530_LAB_CAL)
    TX("\r\nCM530 lab-cal protocol 1\r\n");
#elif defined(CM530_E2_CMA)
    TX("\r\nCM530 tripod track demo E2 CMA-ES\r\n");
#elif defined(CM530_V16_RESIDUAL)
    TX("CM530 v16 sweep/land retry + residual PPO seed 43\r\n");
#ifdef CM530_LAP_CANDIDATE
    TX("Lap candidate " CM530_LAP_CANDIDATE "\r\n");
#endif
#ifdef CM530_LAP_IR_SPACING_MM
    TX("Mount IR center spacing mm ");
    TXD(CM530_LAP_IR_SPACING_MM);
    TX("\r\n");
#endif
#ifdef CM530_V16_AUTOSTART
    TX("Autostart: wait 10 s, move to home, then follow line. START stops.\r\n");
#endif
    TX("z toggles PPO; [ or ] changes follow stride (26-");
    TXD(CM530_LAP_STRIDE_MAX);
    TX(" ticks)\r\n");
    TX("u or v changes lift/land wait (60-70 ms)\r\n");
    TX("j captures white IR; m captures black IR and applies calibration until reset\r\n");
#ifdef CM530_LAP_IR_SPIN
    TX("d/D: record IR during one approximate turn CW/CCW; q stops\r\n");
#ifndef CM530_TRACK_ADAPTIVE_FOLLOW
    TX("f toggles reverse-pivot confirmation (default OFF)\r\n");
#endif
#endif
#ifdef CM530_FIELD_PROBE
    TX("a: cup boundary probe (start inside after j/m, q stops); g: line with straight guard\r\n");
#endif
#ifdef CM530_STRAIGHT_GUARD
    TX("Straight guard: equal strides in follow at IR difference <= ");
    TXD(TRACK_DEADBAND);
    TX(" percentage points\r\n");
#endif
#ifdef CM530_TRACK_TUNABLE_DEADBAND
    TX("e then 0-30 and Enter sets straight deadband until reset; ESC cancels\r\n");
#endif
#ifdef CM530_TRACK_ADAPTIVE_FOLLOW
    TX("Adaptive follow: smooth correction, two landed edge readings for corner pivot\r\n");
#endif
#ifdef CM530_TRACK_QUICK_RELOSS
    TX("Corner retry: shorter reacquire steps; repeated loss skips backtrack\r\n");
#endif
#ifdef CM530_TRACK_CORNER_SCAN
    TX("Corner scan: on quick reloss sweep toward last side, then across opposite side\r\n");
    TX("IR history: 3 landed readings for follow; choose recovery side before backtrack\r\n");
#endif
    TX("IR active WHITE I/IV=");
    TXD(track_white_I);
    TX("/");
    TXD(track_white_IV);
    TX(" BLACK I/IV=");
    TXD(track_dark_I);
    TX("/");
    TXD(track_dark_IV);
    TX("\r\n");
#elif defined(CM530_V16_AUTOSTART)
    TX("\r\nCM530 v16 video autostart: 10 s, START stops\r\n");
#elif defined(CM530_V16_LAND_RETRY)
    TX("CM530 v16 sweep/land retry\r\n");
#elif defined(CM530_V16_SWEEP)
    TX("\r\nCM530 tripod track demo v16 sweep retry\r\n");
#else
    TX("\r\nCM530 tripod track demo v16\r\n");
#endif
    TX("h = hip calibration, k = knee calibration, then leg 1-6\r\n");
    TX("Legs: 1 LF, 2 LM, 3 LR, 4 RR, 5 RM, 6 RF\r\n");
    TX("+/- record direction, n teach home, o move to saved home, i IR\r\n");
    TX("w walk forward, t clockwise, r counterclockwise (one cycle each)\r\n");
    TX("p print directions and home, c import 6 hip signs then 6 knee signs, b import home\r\n");
    TX("s start IR CSV, x stop IR CSV. Labels: C centered, L left, R right, F white, B black, U clear\r\n");
    TX("g follow line, q stop line demo, y swap left/right IR assignment\r\n");
    TX(track_sensor_order > 0 ? "Left IR = I; right IR = IV.\r\n" :
                                 "Left IR = IV; right IR = I.\r\n");
}

static void print_ir_raw(void)
{
    IR_Read();
#ifdef CM530_LAB_CAL
    if (IR_1 > 4095U || IR_4 > 4095U) {
        TX("IR conversion timeout\r\n");
        return;
    }
#endif
    TX("IR I=");
    TXD(IR_1);
    TX(" IV=");
    TXD(IR_4);
    TX("\r\n");
}

static int ir_capture_key(byte key)
{
    switch (key) {
    case 's':
        if (!ir_logging) {
            TX("sample,position,motion,phase,ir_I,ir_IV\r\n");
            ir_until_sample = 0U;
            ir_logging = 1;
        }
        return 1;
    case 'x':
        if (ir_logging) {
            ir_logging = 0;
            TX("IR capture stopped.\r\n");
        }
        return 1;
    case 'C':
        ir_position = "center";
        return 1;
    case 'L':
        ir_position = "left_of_line";
        return 1;
    case 'R':
        ir_position = "right_of_line";
        return 1;
    case 'F':
        ir_position = "white";
        return 1;
    case 'B':
        ir_position = "black";
        return 1;
    case 'U':
        ir_position = "unmarked";
        return 1;
    default:
        return 0;
    }
}

static void print_ir_row(const char *phase)
{
    IR_Read();
    TXD(++ir_samples);
    TX(",");
    TX(ir_position);
    TX(",");
    TX(ir_motion);
    TX(",");
    TX(phase);
    TX(",");
    TXD(IR_1);
    TX(",");
    TXD(IR_4);
    TX("\r\n");
}

static void delay_with_ir(u32 milliseconds, const char *phase, int in_motion)
{
    while (milliseconds > 0U) {
        u32 slice = milliseconds;
#ifdef CM530_V16_AUTOSTART
        if (track_active && auto_stop_requested()) {
            track_stop = 1;
            return;
        }
#endif
#ifdef CM530_LAB_CAL
        if ((track_active
#ifdef CM530_LAB02
             || lab02_fixed
#endif
            ) && lab_interrupt()) {
            track_stop = 1;
            return;
        }
#endif
        if (in_motion && (ir_logging || track_active) &&
#ifdef CM530_LAB_CAL
            !track_active &&
#ifdef CM530_LAB02
            !lab02_fixed &&
#endif
#endif
            USART_GetFlagStatus(USART3, USART_FLAG_RXNE) != RESET) {
            byte key = (byte)USART_ReceiveData(USART3);
            if (track_active && key == 'q')
                track_stop = 1;
            else
                (void)ir_capture_key(key);
        }
        if ((track_active
#ifdef CM530_LAB02
             || lab02_fixed
#endif
            ) && slice > TRACK_SAMPLE_GAP_MS)
            slice = TRACK_SAMPLE_GAP_MS;
        if (ir_logging) {
            if (ir_until_sample == 0U) {
                print_ir_row(phase);
                ir_until_sample = IR_SAMPLE_PERIOD_MS;
            }
            if (slice > ir_until_sample)
                slice = ir_until_sample;
            ir_until_sample -= slice;
        }
        mDelay(slice);
        if (track_watch_motion && !track_stop)
            track_read_motion_hint();
        milliseconds -= slice;
    }
}

int main(void)
{
    RCC_Configuration();
    NVIC_Configuration();
    GPIO_Configuration();
    SysTick_Configuration();
    USART_Configuration(57600);
    ADC_Configuration();
    dxl_initialize(0, 1);
    mDelay(200);
#ifdef CM530_LAB_CAL
    lab_init();
#endif

    print_menu();
#ifdef CM530_V16_AUTOSTART
    {
        u32 waiting;
        for (waiting = 0U; waiting < AUTO_START_DELAY_MS && !auto_stop_requested(); ++waiting)
            mDelay(1U);
        if (!auto_stop_requested()) {
            auto_home_active = 1;
            (void)initialize_stance(home_positions);
            auto_home_active = 0;
            if (stance_ready && !auto_stop_requested())
                run_track();
        }
        auto_cancelled = 0;
    }
#endif
#ifndef CM530_LAB_READONLY
    TX("Default home and joint directions are loaded. Press o when ready.\r\n");
#endif
    while (1) {
        byte key;
        if (USART_GetFlagStatus(USART3, USART_FLAG_RXNE) == RESET) {
#ifdef CM530_LAB_CAL
            (void)lab_interrupt();
#endif
            if (ir_logging)
                delay_with_ir(1U, "idle", 0);
            continue;
        }

        key = (byte)USART_ReceiveData(USART3);
#ifdef CM530_TRACK_TUNABLE_DEADBAND
        if (deadband_edit) {
            deadband_key(key);
            continue;
        }
#endif
#ifdef CM530_LAB_CAL
        if (lab_key(key))
            continue;
#endif
        if (importing_home) {
            import_home_key(key);
            continue;
        }
        if (importing_calibration) {
            import_calibration_key(key);
            continue;
        }
        if (ir_capture_key(key))
            continue;
        if (calibration_axis != 0 && key >= '1' && key <= '6') {
            calibrate_joint((byte)(key - '1'));
            continue;
        }
        switch (key) {
        case '1':
            stance_ready = 0;
            jog_joint(FRONT_LEFT_HIP_ID);
            break;
        case '2':
            stance_ready = 0;
            jog_joint(FRONT_LEFT_KNEE_ID);
            break;
        case 'h':
        case 'k':
            calibration_axis = key;
            pending_direction = 0;
            TX("Choose leg 1-6, then observe the positive movement.\r\n");
            break;
        case '+':
        case '-':
            record_direction(key == '+' ? 1 : -1);
            break;
        case 'n':
            calibration_axis = 0;
            pending_direction = 0;
            capture_stance();
            break;
        case 'o':
            calibration_axis = 0;
            pending_direction = 0;
            if (home_saved)
                (void)initialize_stance(home_positions);
            else
                TX("Teach home with n or import it with b first.\r\n");
            break;
        case 'w':
            step_once(WALK_HIP_TRAVEL, WALK_HIP_TRAVEL);
            break;
        case 't':
            step_once(HIP_TRAVEL, -HIP_TRAVEL);
            break;
        case 'r':
            step_once(-HIP_TRAVEL, HIP_TRAVEL);
            break;
#ifdef CM530_LAP_IR_SPIN
        case 'd':
        case 'D':
            run_ir_spin(key == 'd' ? 1 : -1);
            break;
#ifndef CM530_TRACK_ADAPTIVE_FOLLOW
        case 'f':
            confirm_reverse_pivot = !confirm_reverse_pivot;
            TX(confirm_reverse_pivot ? "Reverse pivot confirmation ON\r\n" :
                                       "Reverse pivot confirmation OFF\r\n");
            break;
#endif
#endif
        case 'g':
            run_track();
            break;
#ifdef CM530_TRACK_TUNABLE_DEADBAND
        case 'e':
            deadband_value = deadband_digits = 0U;
            deadband_edit = 1U;
            TX("Straight deadband (0-30): ");
            break;
#endif
#ifdef CM530_FIELD_PROBE
        case 'a':
            run_cup_probe();
            break;
#endif
#ifdef CM530_V16_RESIDUAL
        case 'j':
        case 'm':
            track_calibrate_ir(key == 'j');
            break;
        case 'z':
            track_residual_enabled = !track_residual_enabled;
            TX(track_residual_enabled ? "PPO ON\r\n" : "PPO OFF\r\n");
            break;
        case '[':
        case ']':
            if (key == '[' && track_trial_stride > 26)
                track_trial_stride -= 2;
            if (key == ']' && track_trial_stride < CM530_LAP_STRIDE_MAX)
                track_trial_stride += 2;
            TX("Follow stride ");
            TXD((word)track_trial_stride);
            TX("\r\n");
            break;
        case 'u':
        case 'v':
            if (key == 'u' && track_trial_lift_ms > 60 && track_trial_land_ms > 60) {
                track_trial_lift_ms -= 5;
                track_trial_land_ms -= 5;
            }
            if (key == 'v' && track_trial_lift_ms < 70 && track_trial_land_ms < 70) {
                track_trial_lift_ms += 5;
                track_trial_land_ms += 5;
            }
            TX("Lift/land wait ms ");
            TXD((word)track_trial_lift_ms);
            TX("/");
            TXD((word)track_trial_land_ms);
            TX("\r\n");
            break;
#endif
        case 'y':
            track_sensor_order = -track_sensor_order;
            TX(track_sensor_order > 0 ? "Left IR = I; right IR = IV.\r\n" :
                                         "Left IR = IV; right IR = I.\r\n");
            break;
        case 'p':
            print_calibration();
            print_home();
            break;
        case 'c':
            calibration_axis = 0;
            pending_direction = 0;
            imported_count = 0;
            importing_calibration = 1;
            TX("Enter 6 hip signs then 6 knee signs, or ESC to cancel.\r\n");
            break;
        case 'b':
            calibration_axis = 0;
            pending_direction = 0;
            imported_home_count = 0U;
            imported_home_value = 0U;
            imported_home_has_value = 0;
            importing_home = 1;
            TX("Enter 12 comma-separated home positions, then Enter. ESC cancels.\r\n");
            break;
        case '?':
            print_menu();
            break;
        case 'i':
            print_ir_raw();
            break;
        }
    }
}

/* Dynamixel Protocol 1.0 and CM-530 bus direction control. */
int dxl_initialize(int devIndex, int baudnum)
{
GPIO_InitTypeDef io;
USART_InitTypeDef uart;
(void)devIndex; (void)baudnum; /* fixed: USART1, 1 Mbps */
GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);
GPIO_PinRemapConfig(GPIO_Remap_USART1, ENABLE);
GPIO_StructInit(&io);
io.GPIO_Speed = GPIO_Speed_50MHz;
io.GPIO_Pin = DXL_TX_ENABLE_PIN | DXL_RX_ENABLE_PIN;
io.GPIO_Mode = GPIO_Mode_Out_PP;
GPIO_Init(GPIOB, &io);
io.GPIO_Pin = DXL_UART_TX_PIN;
io.GPIO_Mode = GPIO_Mode_AF_PP;
GPIO_Init(GPIOB, &io);
io.GPIO_Pin = DXL_UART_RX_PIN;
io.GPIO_Mode = GPIO_Mode_IN_FLOATING;
GPIO_Init(GPIOB, &io);
GPIO_ResetBits(GPIOB, DXL_TX_ENABLE_PIN);
GPIO_SetBits(GPIOB, DXL_RX_ENABLE_PIN);
USART_StructInit(&uart);
uart.USART_BaudRate = 1000000;
uart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
USART_DeInit(USART1);
USART_Init(USART1, &uart);
USART_Cmd(USART1, ENABLE);
return 1;
}
static void dxl_tx(byte b)
{
while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET) { }
USART_SendData(USART1, b);
}

static void dxl_begin_packet(byte id, byte length, byte instruction)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_RXNE) != RESET)
        (void)USART_ReceiveData(USART1);

    GPIO_ResetBits(GPIOB, DXL_RX_ENABLE_PIN);
    GPIO_SetBits(GPIOB, DXL_TX_ENABLE_PIN);
    dxl_tx(0xFFU);
    dxl_tx(0xFFU);
    dxl_tx(id);
    dxl_tx(length);
    dxl_tx(instruction);
}

static void dxl_end_packet(byte sum)
{
    dxl_tx((byte)~sum);
    while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET) { }

    GPIO_ResetBits(GPIOB, DXL_TX_ENABLE_PIN);
    GPIO_SetBits(GPIOB, DXL_RX_ENABLE_PIN);
}

static void dxl_send(byte id, byte address, byte count, word value)
{
    byte length = (byte)(count + 3U);
    byte low = (byte)value;
    byte high = (byte)(value >> 8);
    byte sum = (byte)(id + length + 0x03U + address + low);

    dxl_begin_packet(id, length, 0x03U);
    dxl_tx(address);
    dxl_tx(low);
    if (count == 2U) {
        dxl_tx(high);
        sum = (byte)(sum + high);
    }
    dxl_end_packet(sum);
    mDelay(1);
}

void dxl_write_byte(byte id, byte address, byte value)
{
    dxl_send(id, address, 1U, value);
}

void dxl_write_word(byte id, byte address, word value)
{
    dxl_send(id, address, 2U, value);
}

#ifdef CM530_LAB02
static int dxl_read_bytes_once(byte id, byte address, byte count, byte *data)
#else
static int dxl_read_register_once(byte id, byte address, byte count, word *value)
#endif
{
#ifdef CM530_LAB02
    byte packet[13];
#else
    byte packet[8];
#endif
    byte size = (byte)(count + 6U);
    byte received = 0U;
    byte sum = 0U;
    byte i;
    u16 polls;

#ifdef CM530_LAB02
    if (count == 0U || count > 7U || (lab02_motion() && lab_interrupt())) return 0;
#endif
    dxl_begin_packet(id, 4U, 0x02U);
    dxl_tx(address);
    dxl_tx(count);
    dxl_end_packet((byte)(id + 4U + 0x02U + address + count));

    for (polls = 0U; polls < 5000U && received < size; ++polls) {
#ifdef CM530_LAB02
        /* Latch q but drain this packet before recovery to keep the bus aligned. */
        if ((polls & 31U) == 0U) (void)lab_interrupt();
#endif
        if (USART_GetFlagStatus(USART1, USART_FLAG_RXNE) != RESET)
            packet[received++] = (byte)USART_ReceiveData(USART1);
        else
            uDelay(1U);
    }

    if (received != size || packet[0] != 0xFFU || packet[1] != 0xFFU ||
        packet[2] != id || packet[3] != count + 2U)
        return 0;

    for (i = 2U; i < size; ++i)
        sum = (byte)(sum + packet[i]);
    if (sum != 0xFFU)
        return 0;
    if (packet[4] != 0U)
        return -(int)packet[4];

#ifdef CM530_LAB02
    for (i = 0U; i < count; ++i) data[i] = packet[5U + i];
    return 1;
}

static int dxl_read_register_once(byte id, byte address, byte count, word *value)
{
    byte data[2];
    int result;
    if (count == 0U || count > 2U) return 0;
    result = dxl_read_bytes_once(id, address, count, data);
    if (result <= 0) return result;
    *value = data[0];
    if (count == 2U) *value |= (word)((word)data[1] << 8);
#else
    *value = packet[5];
    if (count == 2U)
        *value |= (word)((word)packet[6] << 8);
#endif
    return 1;
}

static int dxl_read_register(byte id, byte address, byte count, word *value)
{
    byte attempt;
    int result = 0;

    for (attempt = 0U; attempt < 3U; ++attempt) {
        result = dxl_read_register_once(id, address, count, value);
        if (result > 0)
            return 1;
        if (result < 0
#ifdef CM530_LAB02
            || (lab02_motion() && lab_interrupt())
#endif
        )
            break;
        if (attempt < 2U)
            mDelay(2U);
    }

    TX("\r\nDXL read ID ");
    TXD(id);
    TX(" reg ");
    TXD(address);
    if (result < 0) {
        TX(" servo error flags=");
        TXD((word)-result);
    } else {
        TX(" no valid status after 3 attempts");
    }
    TX("\r\n");
    return 0;
}

static int jog_joint(byte id)
{
    word start;
    word lower;
    word upper;
    word torque;
    word speed;
    word speed_readback;
    word measured;
    int moved = 0;
    word goal;

    TX("ID ");
    TXD(id);
    if (!dxl_read_register(id, P_PRESENT_POSITION_L, 2U, &start) ||
        !dxl_read_register(id, P_CW_ANGLE_LIMIT_L, 2U, &lower) ||
        !dxl_read_register(id, P_CCW_ANGLE_LIMIT_L, 2U, &upper) ||
        !dxl_read_register(id, P_TORQUE_ENABLE, 1U, &torque) ||
        !dxl_read_register(id, P_MOVING_SPEED_L, 2U, &speed)) {
        TX(": cannot read servo status\r\n");
        return 0;
    }

    goal = (word)(start + JOG_STEPS);
    if (upper > 1023U || start < lower || start > upper || goal > upper) {
        TX(": outside joint limits\r\n");
        return 0;
    }

    dxl_write_word(id, P_MOVING_SPEED_L, JOG_SPEED);
    if (!dxl_read_register(id, P_MOVING_SPEED_L, 2U, &speed_readback) ||
        speed_readback != JOG_SPEED) {
        dxl_write_word(id, P_MOVING_SPEED_L, speed);
        TX(": could not set jog speed\r\n");
        return 0;
    }

    TX(": start=");
    TXD(start);
    TX(" target=");
    TXD(goal);
    TX("\r\n");
    dxl_write_word(id, P_GOAL_POSITION_L, goal);
    if (torque == 0U)
        dxl_write_byte(id, P_TORQUE_ENABLE, 1U);

    mDelay(850);
    if (dxl_read_register(id, P_PRESENT_POSITION_L, 2U, &measured)) {
        moved = measured >= start + 4U;
        TX("Measured=");
        TXD(measured);
        TX("\r\n");
    }

    dxl_write_word(id, P_GOAL_POSITION_L, start);
    mDelay(550);
    if (torque == 0U)
        dxl_write_byte(id, P_TORQUE_ENABLE, 0U);
    dxl_write_word(id, P_MOVING_SPEED_L, speed);
    TX("Returned to start target\r\n");
    return moved;
}

static void calibrate_joint(byte index)
{
    Leg *leg = &legs[index];
    Joint *joint = calibration_axis == 'h' ? &leg->hip : &leg->knee;

    stance_ready = 0;
    pending_direction = 0;
    TX(leg->name);
    TX(" ");
    if (!jog_joint(joint->id)) {
        TX("Calibration not recorded; check motion and retry the leg.\r\n");
        return;
    }

    pending_direction = joint;
    if (calibration_axis == 'h')
        TX("Press + if foot moved forward, - if backward.\r\n");
    else
        TX("Press + if foot rose, - if it lowered.\r\n");
}

static void record_direction(int direction)
{
    if (pending_direction) {
        pending_direction->direction = direction;
        pending_direction = 0;
        TX("Direction saved. ");
        print_calibration();
    }
}

static int plan_joint(Joint *joint, word target, int travel_min, int travel_max, int *max_travel)
{
    word lower;
    word upper;
    word position;
    int target_min;
    int target_max;
    int travel;

    if (!dxl_read_register(joint->id, P_CW_ANGLE_LIMIT_L, 2U, &lower) ||
        !dxl_read_register(joint->id, P_CCW_ANGLE_LIMIT_L, 2U, &upper) ||
        !dxl_read_register(joint->id, P_PRESENT_POSITION_L, 2U, &position))
        return 0;

    target_min = (int)target + travel_min;
    target_max = (int)target + travel_max;
    if (upper > 1023U || target_min < (int)lower || target_max > (int)upper)
        return 0;

    travel = target > position ? (int)target - position : (int)position - target;
    if (travel > *max_travel)
        *max_travel = travel;
    joint->neutral = target;
    return 1;
}

static word hip_target(byte index)
{
    const Joint *hip = &legs[index].hip;
    return (word)((int)hip->neutral + hip->direction * current_hip_offsets[index]);
}

static word knee_target(byte index, int lifted_tripod, int lift_amount)
{
    const Leg *leg = &legs[index];
    int lift = leg->tripod == lifted_tripod ? leg->knee.direction * lift_amount : 0;
    return (word)((int)leg->knee.neutral + lift);
}

static void send_foot_targets(int lifted_tripod, int lift_amount)
{
    byte index;
    byte instruction = 0x83U;
    byte address = P_GOAL_POSITION_L;
    byte length = (byte)(4U + 2U * LEG_COUNT * 3U);
    byte sum = (byte)(0xFEU + length + instruction + address + 2U);

    dxl_begin_packet(0xFEU, length, instruction);
    dxl_tx(address);
    dxl_tx(2U);
    for (index = 0U; index < LEG_COUNT; ++index) {
        const Leg *leg = &legs[index];
        word hip = hip_target(index);
        word knee = knee_target(index, lifted_tripod, lift_amount);
        byte data[6] = {
            leg->hip.id, (byte)hip, (byte)(hip >> 8),
            leg->knee.id, (byte)knee, (byte)(knee >> 8)
        };
        byte entry;
        for (entry = 0U; entry < sizeof(data); ++entry) {
            dxl_tx(data[entry]);
            sum = (byte)(sum + data[entry]);
        }
    }
    dxl_end_packet(sum);
#ifdef CM530_LAB02
    lab02_sent(lifted_tripod, lift_amount);
#endif
    mDelay(3U);
}

static int set_joint_speed(const Joint *joint, word target_speed)
{
    word speed;

    dxl_write_word(joint->id, P_MOVING_SPEED_L, target_speed);
    return dxl_read_register(joint->id, P_MOVING_SPEED_L, 2U, &speed) &&
           speed == target_speed;
}

static int verify_home_goal(const Joint *joint)
{
    word goal;
    return dxl_read_register(joint->id, P_GOAL_POSITION_L, 2U, &goal) &&
           goal == joint->neutral;
}

static int verify_home_position(const Joint *joint)
{
    word position;
    int error;
    if (!dxl_read_register(joint->id, P_PRESENT_POSITION_L, 2U, &position))
        return 0;

    error = (int)position - joint->neutral;
    if (error >= -HOME_POSITION_TOLERANCE && error <= HOME_POSITION_TOLERANCE)
        return 1;

    TX("Home position mismatch ID ");
    TXD(joint->id);
    TX(" actual/goal=");
    TXD(position);
    TX("/");
    TXD(joint->neutral);
    TX("\r\n");
    return 0;
}

static int initialize_stance(const word positions[])
{
    byte index;
    int max_travel = 0;
    stance_ready = 0;
    gait_speed = 0U;
    for (index = 0U; index < LEG_COUNT; ++index) {
        Leg *leg = &legs[index];
        int lift = leg->knee.direction * KNEE_LIFT;
#ifdef CM530_LAB_CAL
        if (lab_interrupt()) return 0;
#endif

        if (leg->hip.direction == 0 || leg->knee.direction == 0) {
            TX("Missing direction calibration for ");
            TX(leg->name);
            TX("\r\n");
            return 0;
        }
        if (!plan_joint(&leg->hip, positions[2U * index], -HIP_TRAVEL, HIP_TRAVEL, &max_travel) ||
            !plan_joint(&leg->knee, positions[2U * index + 1U],
                        lift < 0 ? lift : 0, lift > 0 ? lift : 0, &max_travel)) {
            TX("Cannot read joint or home motion outside limits: ");
            TX(leg->name);
            TX("\r\n");
            return 0;
        }
        current_hip_offsets[index] = 0;
    }

    for (index = 0U; index < LEG_COUNT; ++index) {
#ifdef CM530_LAB_CAL
        if (lab_interrupt()) return 0;
#endif
        if (!set_joint_speed(&legs[index].hip, TURN_SPEED) ||
            !set_joint_speed(&legs[index].knee, TURN_SPEED)) {
            TX("Home speed write failed for ");
            TX(legs[index].name);
            TX("\r\n");
            return 0;
        }
    }

    TX("Moving to home.\r\n");
#ifdef CM530_V16_AUTOSTART
    if (auto_home_active && auto_stop_requested())
        return 0;
#endif
#ifdef CM530_LAB_CAL
    if (lab_interrupt())
        return 0;
#endif
    send_foot_targets(-1, 0);
    for (index = 0U; index < LEG_COUNT; ++index) {
        if (!verify_home_goal(&legs[index].hip) || !verify_home_goal(&legs[index].knee)) {
            TX("Standing pose write failed for ");
            TX(legs[index].name);
            TX("\r\n");
            return 0;
        }
    }
    for (index = 0U; index < LEG_COUNT; ++index) {
        word hip_torque;
        word knee_torque;
#ifdef CM530_V16_AUTOSTART
        if (auto_home_active && auto_stop_requested())
            return 0;
#endif
#ifdef CM530_LAB_CAL
        if (lab_interrupt()) return 0;
#endif
        dxl_write_byte(legs[index].hip.id, P_TORQUE_ENABLE, 1U);
        dxl_write_byte(legs[index].knee.id, P_TORQUE_ENABLE, 1U);
        if (!dxl_read_register(legs[index].hip.id, P_TORQUE_ENABLE, 1U, &hip_torque) ||
            !dxl_read_register(legs[index].knee.id, P_TORQUE_ENABLE, 1U, &knee_torque) ||
            hip_torque != 1U || knee_torque != 1U) {
            TX("Torque check failed for ");
            TX(legs[index].name);
            TX("\r\n");
            return 0;
        }
    }

    /* At speed 35, an AX-12A needs roughly 13 ms per position unit unloaded. */
    mDelay(300U + 16U * (u32)max_travel);
#ifdef CM530_V16_AUTOSTART
    if (auto_home_active && auto_stop_requested())
        return 0;
#endif
#ifdef CM530_LAB_CAL
    if (lab_interrupt())
        return 0;
#endif
    for (index = 0U; index < LEG_COUNT; ++index) {
        if (!verify_home_position(&legs[index].hip) || !verify_home_position(&legs[index].knee))
            return 0;
    }

    stance_ready = 1;
    gait_speed = TURN_SPEED;
    TX("HOME READY. Use w, t or r for one cycle.\r\n");
    return 1;
}

static void capture_stance(void)
{
    byte index;
    word positions[2U * LEG_COUNT];

    stance_ready = 0;
    for (index = 0U; index < LEG_COUNT; ++index) {
        if (!dxl_read_register(legs[index].hip.id, P_PRESENT_POSITION_L, 2U, &positions[2U * index]) ||
            !dxl_read_register(legs[index].knee.id, P_PRESENT_POSITION_L, 2U, &positions[2U * index + 1U])) {
            TX("Could not teach home from current pose.\r\n");
            return;
        }
    }
    if (initialize_stance(positions))
        save_home(positions);
}

static word track_median(word values[])
{
    byte i;
    for (i = 1U; i < TRACK_SAMPLES; ++i) {
        word value = values[i];
        byte j = i;
        while (j > 0U && values[j - 1U] > value) {
            values[j] = values[j - 1U];
            --j;
        }
        values[j] = value;
    }
    return values[TRACK_SAMPLES / 2U];
}

static word track_filtered_raw(word values[])
{
    word deviations[TRACK_SAMPLES];
    word center = track_median(values);
    word band;
    word accepted = 0U;
    u32 total = 0U;
    byte i;

    for (i = 0U; i < TRACK_SAMPLES; ++i)
        deviations[i] = values[i] > center ? values[i] - center : center - values[i];
    band = (word)(3U * track_median(deviations));
    if (band < TRACK_MIN_ADC_BAND)
        band = TRACK_MIN_ADC_BAND;

    for (i = 0U; i < TRACK_SAMPLES; ++i) {
        word distance = values[i] > center ? values[i] - center : center - values[i];
        if (distance <= band) {
            total += values[i];
            ++accepted;
        }
    }
    return (word)((total + accepted / 2U) / accepted);
}

static int track_darkness(word value, int white, int dark)
{
    int darkness = 100 * (white - value) / (white - dark);
    if (darkness < 0)
        return 0;
    if (darkness > 100)
        return 100;
    return darkness;
}

#ifdef CM530_V16_RESIDUAL
static void track_calibrate_ir(int white)
{
    word samples_I[TRACK_SAMPLES];
    word samples_IV[TRACK_SAMPLES];
    word sample_I;
    word sample_IV;
    byte i;

    if (!stance_ready) {
        TX("Move to saved home with o first.\r\n");
        return;
    }
    if (!white && !pending_white_ready) {
        TX("Put both IR on white and press j first.\r\n");
        return;
    }
    for (i = 0U; i < TRACK_SAMPLES; ++i) {
        mDelay(TRACK_SAMPLE_GAP_MS);
        IR_Read();
        samples_I[i] = IR_1;
        samples_IV[i] = IR_4;
    }
    sample_I = track_filtered_raw(samples_I);
    sample_IV = track_filtered_raw(samples_IV);
    TX(white ? "WHITE I/IV=" : "BLACK I/IV=");
    TXD(sample_I);
    TX("/");
    TXD(sample_IV);
    TX("\r\n");
    if (white) {
        pending_white_I = sample_I;
        pending_white_IV = sample_IV;
        pending_white_ready = 1;
#ifdef CM530_FIELD_PROBE
        cup_calibrated = 0U;
#endif
        TX("Put both IR on black and press m.\r\n");
    } else if (pending_white_I >= sample_I + 2U * TRACK_MIN_ADC_BAND &&
               pending_white_IV >= sample_IV + 2U * TRACK_MIN_ADC_BAND) {
        track_white_I = pending_white_I;
        track_white_IV = pending_white_IV;
        track_dark_I = sample_I;
        track_dark_IV = sample_IV;
        pending_white_ready = 0;
#ifdef CM530_FIELD_PROBE
        cup_calibrated = 1U;
#endif
        TX("IR calibration applied until reset.\r\n");
    } else {
        TX("IR calibration rejected. Need at least 24 ADC counts from black to white on each port.\r\n");
    }
}
#endif

static int track_side(int darkness_I, int darkness_IV, int dark_floor, int light_ceiling)
{
    if (darkness_I >= dark_floor && darkness_IV <= light_ceiling)
        return -track_sensor_order;
    if (darkness_IV >= dark_floor && darkness_I <= light_ceiling)
        return track_sensor_order;
    return 0;
}

static void track_read_motion_hint(void)
{
    word samples_I[TRACK_SAMPLES];
    word samples_IV[TRACK_SAMPLES];
    byte i;
    int side;

    IR_Read();
#ifdef CM530_FIELD_PROBE
    if (cup_active) {
        byte dark = (track_darkness(IR_1, TRACK_WHITE_I, TRACK_DARK_I) >= CUP_EDGE_DARK ? 1U : 0U) |
                    (track_darkness(IR_4, TRACK_WHITE_IV, TRACK_DARK_IV) >= CUP_EDGE_DARK ? 2U : 0U);
        cup_hits = dark ? (byte)(cup_hits + 1U) : 0U;
        if (cup_hits >= 2U)
            cup_edge |= dark;
        return;
    }
#endif
    track_motion_I[track_motion_slot] = IR_1;
    track_motion_IV[track_motion_slot] = IR_4;
    track_motion_slot = (byte)((track_motion_slot + 1U) % TRACK_SAMPLES);
    if (track_motion_count < TRACK_SAMPLES)
        ++track_motion_count;
    if (track_motion_count < TRACK_SAMPLES)
        return;

    for (i = 0U; i < TRACK_SAMPLES; ++i) {
        samples_I[i] = track_motion_I[i];
        samples_IV[i] = track_motion_IV[i];
    }
    side = track_side(
        track_darkness(track_filtered_raw(samples_I), TRACK_WHITE_I, TRACK_DARK_I),
        track_darkness(track_filtered_raw(samples_IV), TRACK_WHITE_IV, TRACK_DARK_IV),
        TRACK_CORNER_DARK, TRACK_CORNER_LIGHT);
    if (side != track_motion_candidate) {
        track_motion_candidate = side;
        track_motion_agreement = 1U;
    } else if (side != 0 && track_motion_agreement < 2U) {
        ++track_motion_agreement;
        if (track_motion_agreement == 2U)
            track_motion_hint = side;
    }
}

static int track_pivot(int direction, int *left_travel, int *right_travel)
{
    if (track_corner_steps >= TRACK_CORNER_LIMIT) {
        TX(" CORNER: pivot limit reached; stopping.\r\n");
        track_stop = 1;
        return 0;
    }

    ++track_corner_steps;
#if defined(CM530_LAP_IR_SPIN) && !defined(CM530_TRACK_ADAPTIVE_FOLLOW)
    recent_pivot_direction = direction;
    recent_pivot_steps = 3U;
#endif
    track_last_direction = direction;
    track_previous_correction = 0;
    *left_travel = direction * TRACK_CORNER_TRAVEL;
    *right_travel = -*left_travel;
    ir_motion = direction > 0 ? "corner_right" : "corner_left";
    TX(direction > 0 ? " CORNER: pivot RIGHT " : " CORNER: pivot LEFT ");
    TXD(track_corner_steps);
    TX("/");
    TXD(TRACK_CORNER_LIMIT);
    TX("\r\n");
    return 1;
}

static int track_recover(int direction, int *left_travel, int *right_travel)
{
#ifdef CM530_TRACK_CORNER_SCAN
    if (track_scan_direction) {
        int turn;
        if (track_scan_steps >= TRACK_SCAN_TOTAL_STEPS) {
            TX(" LOST: corner scan exhausted; stopping.\r\n");
            track_stop = 1;
            return 0;
        }
        turn = track_scan_steps < TRACK_SCAN_FIRST_STEPS ? track_scan_direction : -track_scan_direction;
        *left_travel = turn * TRACK_SEARCH_TRAVEL;
        *right_travel = -*left_travel;
        ir_motion = turn > 0 ? "search_right" : "search_left";
        TX(turn > 0 ? " LOST: SCAN RIGHT " : " LOST: SCAN LEFT ");
        TXD(++track_scan_steps);
        TX("/");
        TXD(TRACK_SCAN_TOTAL_STEPS);
        TX("\r\n");
        return 1;
    }
#endif
    if (direction == 0 || track_search_steps >= TRACK_SEARCH_LIMIT) {
        TX(direction == 0 ? " LOST: no previous line direction; stopping.\r\n" :
                            " LOST: recovery exhausted; stopping.\r\n");
        track_stop = 1;
        return 0;
    }

    track_last_direction = direction;
    track_previous_correction = 0;
    track_corner_steps = 0U;
    if (track_search_steps < TRACK_SEARCH_BACK_STEPS) {
        *left_travel = -track_last_left_travel;
        *right_travel = -track_last_right_travel;
        ir_motion = "search_back";
        TX(" LOST: backtrack ");
    } else if (track_search_steps < TRACK_SEARCH_PIVOT_END) {
        *left_travel = direction * TRACK_SEARCH_TRAVEL;
        *right_travel = -*left_travel;
        ir_motion = direction > 0 ? "search_right" : "search_left";
        TX(direction > 0 ? " LOST: pivot RIGHT " : " LOST: pivot LEFT ");
    } else {
        *left_travel = direction > 0 ? TRACK_SEARCH_OUTER_TRAVEL : TRACK_SEARCH_INNER_TRAVEL;
        *right_travel = direction > 0 ? TRACK_SEARCH_INNER_TRAVEL : TRACK_SEARCH_OUTER_TRAVEL;
        ir_motion = direction > 0 ? "search_arc_right" : "search_arc_left";
        TX(direction > 0 ? " LOST: arc RIGHT " : " LOST: arc LEFT ");
    }
    ++track_search_steps;
    TXD(track_search_steps);
    TX("/");
    TXD(TRACK_SEARCH_LIMIT);
    TX("\r\n");
    return 1;
}

#ifdef CM530_TRACK_CORNER_SCAN
static int track_filtered_error(int error)
{
    int a, b, c;
    track_error_history[track_error_next] = error;
    track_error_next = (byte)((track_error_next + 1U) % 3U);
    if (track_error_count < 3U)
        ++track_error_count;
    if (track_error_count < 3U)
        return error;
    a = track_error_history[0];
    b = track_error_history[1];
    c = track_error_history[2];
    if ((a >= b && a <= c) || (a >= c && a <= b)) return a;
    if ((b >= a && b <= c) || (b >= c && b <= a)) return b;
    return c;
}

static int track_pick_recovery_direction(void)
{
    byte i, right = 0U, left = 0U;
    for (i = 0U; i < track_error_count; ++i) {
        if (track_error_history[i] >= TRACK_RELIABLE_DIRECTION) ++right;
        if (track_error_history[i] <= -TRACK_RELIABLE_DIRECTION) ++left;
    }
    if (right >= 2U) return 1;
    if (left >= 2U) return -1;
    if (track_verify_steps && track_recovery_direction) return track_recovery_direction;
    return track_last_direction ? track_last_direction : track_motion_hint;
}
#endif

static int track_pick_stride(int *left_travel, int *right_travel)
{
    word raw_I[TRACK_SAMPLES];
    word raw_IV[TRACK_SAMPLES];
    word filtered_I;
    word filtered_IV;
    int darkness_I;
    int darkness_IV;
    int error;
    int correction;
    int edge_side;
    int confirmed_corner;
    int stride;
#ifndef CM530_TRACK_ADAPTIVE_FOLLOW
    int corner_hint = track_motion_hint;
#endif
    int line_min = track_search_steps > 0U ? TRACK_REACQUIRE_MIN : TRACK_LINE_MIN;
    byte attempt;
    byte i;
#ifdef CM530_V16_RESIDUAL
    int observation[4];
    int residual_allowed;
    int corrected;
#endif
#if defined(CM530_LAP_IR_SPIN) && !defined(CM530_TRACK_ADAPTIVE_FOLLOW)
    if (confirm_reverse_pivot && recent_pivot_steps) {
        if (corner_hint == -recent_pivot_direction)
            corner_hint = 0;
        --recent_pivot_steps;
    }
#endif

    /* Sample with all feet down. Retry once before declaring the line lost. */
    for (attempt = 0U; attempt < 2U; ++attempt) {
        for (i = 0U; i < TRACK_SAMPLES; ++i) {
            delay_with_ir(TRACK_SAMPLE_GAP_MS, "track_sample", 1);
            if (track_stop)
                return 0;
            IR_Read();
            raw_I[i] = IR_1;
            raw_IV[i] = IR_4;
        }
        filtered_I = track_filtered_raw(raw_I);
        filtered_IV = track_filtered_raw(raw_IV);
        darkness_I = track_darkness(filtered_I, TRACK_WHITE_I, TRACK_DARK_I);
        darkness_IV = track_darkness(filtered_IV, TRACK_WHITE_IV, TRACK_DARK_IV);
        if (darkness_I >= line_min || darkness_IV >= line_min)
            break;
    }

#ifdef CM530_LAB_CAL
    lab_track_sample(filtered_IV, filtered_I);
#endif
    TX("TRACK ADC I/IV=");
    TXD(filtered_I);
    TX("/");
    TXD(filtered_IV);
    TX(" dark% I/IV=");
    TXD((word)darkness_I);
    TX("/");
    TXD((word)darkness_IV);
#ifdef CM530_V16_RESIDUAL
    residual_allowed = track_residual_enabled && !track_search_steps && !track_corner_steps && !track_motion_hint
                       && (darkness_I >= 25 || darkness_IV >= 25)
                       && darkness_IV - darkness_I >= -22 && darkness_IV - darkness_I <= 22;
    if (track_residual_enabled) {
        observation[2] = track_sensor_order < 0 ? darkness_IV : darkness_I;
        observation[3] = track_sensor_order < 0 ? darkness_I : darkness_IV;
        observation[0] = track_residual_ready ? track_residual_previous[0] : observation[2];
        observation[1] = track_residual_ready ? track_residual_previous[1] : observation[3];
        track_residual_previous[0] = observation[2];
        track_residual_previous[1] = observation[3];
        track_residual_ready = 1;
    }
#endif
    if (attempt == 2U) {
#ifdef CM530_TRACK_CORNER_SCAN
        int direction;
        if (!track_search_steps) {
            track_recovery_direction = track_pick_recovery_direction();
            track_error_count = track_error_next = 0U;
            TX(track_recovery_direction > 0 ? " RECOVER_SIDE=RIGHT" :
               track_recovery_direction < 0 ? " RECOVER_SIDE=LEFT" : " RECOVER_SIDE=UNKNOWN");
        }
        direction = track_recovery_direction;
#else
        int direction = track_motion_hint != 0 ? track_motion_hint : track_last_direction;
#endif
        track_previous_edge_side = 0;
#ifdef CM530_TRACK_QUICK_RELOSS
        if (!track_search_steps && track_verify_steps && direction) {
            track_verify_steps = 0U;
            if (++track_quick_losses > TRACK_QUICK_RELOSS_LIMIT) {
                TX(" LOST: repeated reacquire limit; stopping.\r\n");
                track_stop = 1;
                return 0;
            }
            TX(" QUICK_RELOSS");
            track_search_steps = TRACK_SEARCH_BACK_STEPS;
#ifdef CM530_TRACK_CORNER_SCAN
            track_scan_steps = 0U;
            track_scan_direction = direction;
            track_corner_steps = 0U;
            track_previous_correction = 0;
#endif
        }
#endif
        return track_recover(direction, left_travel, right_travel);
    }

    if (track_search_steps > 0U) {
        TX(" REACQUIRED");
#ifdef CM530_TRACK_QUICK_RELOSS
        track_verify_steps = TRACK_REACQUIRE_VERIFY_STEPS;
#endif
#ifdef CM530_TRACK_CORNER_SCAN
        track_scan_steps = 0U;
        track_scan_direction = 0;
#endif
    }
    track_search_steps = 0U;
    ir_motion = "line_follow";
    edge_side = track_side(darkness_I, darkness_IV, TRACK_EDGE_DARK, TRACK_EDGE_LIGHT);
    confirmed_corner = edge_side != 0 && (edge_side == track_previous_edge_side
#ifndef CM530_TRACK_ADAPTIVE_FOLLOW
                       || edge_side == corner_hint
#endif
                       );
    track_previous_edge_side = edge_side;
    if (confirmed_corner) {
#ifdef CM530_TRACK_CORNER_SCAN
        track_error_count = track_error_next = 0U;
        track_recovery_direction = edge_side;
#endif
        return track_pivot(edge_side, left_travel, right_travel);
    }

#ifndef CM530_TRACK_ADAPTIVE_FOLLOW
    if (corner_hint != 0 && darkness_I < TRACK_WEAK_LINE && darkness_IV < TRACK_WEAK_LINE)
        return track_pivot(corner_hint, left_travel, right_travel);
#endif

    if (track_corner_steps > 0U)
        TX(" REACQUIRED");
    track_corner_steps = 0U;
    error = (darkness_IV - darkness_I) * track_sensor_order;
    if (error >= TRACK_RELIABLE_DIRECTION || error <= -TRACK_RELIABLE_DIRECTION) {
        track_last_direction = error > 0 ? 1 : -1;
        if (track_previous_correction * track_last_direction < 0)
            track_previous_correction = 0;
    }
#ifdef CM530_TRACK_CORNER_SCAN
    {
        int recent_error = track_filtered_error(error);
        TX(" steer raw/recent="); TXS(error); TX("/"); TXS(recent_error);
        error = recent_error;
    }
#endif
    if (error >= -TRACK_DEADBAND && error <= TRACK_DEADBAND) {
        track_previous_correction = 0;
        correction = 0;
    } else {
#ifdef CM530_TRACK_ADAPTIVE_FOLLOW
        correction = (error - (error > 0 ? TRACK_DEADBAND : -TRACK_DEADBAND)) * 2 / 3;
#else
        correction = error * 2 / 3;
#endif
    }
    if (correction > TRACK_MAX_CORRECTION)
        correction = TRACK_MAX_CORRECTION;
    if (correction < -TRACK_MAX_CORRECTION)
        correction = -TRACK_MAX_CORRECTION;
    if (correction > track_previous_correction + TRACK_CORRECTION_SLEW)
        correction = track_previous_correction + TRACK_CORRECTION_SLEW;
    if (correction < track_previous_correction - TRACK_CORRECTION_SLEW)
        correction = track_previous_correction - TRACK_CORRECTION_SLEW;
    track_previous_correction = correction;
#ifdef CM530_V16_RESIDUAL
    stride = (error >= 24 || error <= -24) ? track_trial_stride - 6 : track_trial_stride;
#else
    stride = (error >= 24 || error <= -24) ? TRACK_TRAVEL - 6 : TRACK_TRAVEL;
#endif
#ifdef CM530_TRACK_QUICK_RELOSS
    if (track_verify_steps) {
        if (stride > TRACK_REACQUIRE_STRIDE_MAX)
            stride = TRACK_REACQUIRE_STRIDE_MAX;
        TX(" VERIFY");
        if (!--track_verify_steps)
            track_quick_losses = 0U;
    }
#endif
    *left_travel = stride + correction;
    *right_travel = stride - correction;
    track_last_left_travel = *left_travel;
    track_last_right_travel = *right_travel;
#ifdef CM530_V16_RESIDUAL
    /* Keep the classical stride in recovery memory and apply the residual to follow only. */
    if (residual_allowed
#ifdef CM530_STRAIGHT_GUARD
        && (error < -TRACK_DEADBAND || error > TRACK_DEADBAND)
#endif
#ifdef CM530_TRACK_ADAPTIVE_FOLLOW
        && correction != 0
#endif
    ) {
        corrected = correction + track_residual_ticks(observation);
#ifdef CM530_TRACK_ADAPTIVE_FOLLOW
        if (corrected > correction + 1)
            corrected = correction + 1;
        if (corrected < correction - 1)
            corrected = correction - 1;
#endif
        if (corrected > TRACK_MAX_CORRECTION)
            corrected = TRACK_MAX_CORRECTION;
        if (corrected < -TRACK_MAX_CORRECTION)
            corrected = -TRACK_MAX_CORRECTION;
        *left_travel = stride + corrected;
        *right_travel = stride - corrected;
    }
#endif

    TX(" stride L/R=");
    TXD((word)*left_travel);
    TX("/");
    TXD((word)*right_travel);
    TX("\r\n");
    return 1;
}

#ifdef CM530_FIELD_PROBE
static int cup_pick_stride(int *left, int *right)
{
    word i_samples[TRACK_SAMPLES], iv_samples[TRACK_SAMPLES];
    int dark_i, dark_iv;
    byte i, edge;
    const char *move;
    if (cup_steps >= CUP_HALF_STEP_LIMIT)
        return 0;
    for (i = 0U; i < TRACK_SAMPLES; ++i) {
        delay_with_ir(TRACK_SAMPLE_GAP_MS, "cup_sample", 1);
        if (track_stop) return 0;
        IR_Read();
        i_samples[i] = IR_1;
        iv_samples[i] = IR_4;
    }
    dark_i = track_darkness(track_filtered_raw(i_samples), TRACK_WHITE_I, TRACK_DARK_I);
    dark_iv = track_darkness(track_filtered_raw(iv_samples), TRACK_WHITE_IV, TRACK_DARK_IV);
    edge = cup_edge | (dark_i >= CUP_EDGE_DARK ? 1U : 0U) | (dark_iv >= CUP_EDGE_DARK ? 2U : 0U);
    cup_edge = cup_hits = 0U;
    if (!cup_started && edge) {
        TX("CUP stopped: start with both IR over white inside the boundary.\r\n");
        return 0;
    }
    cup_started = 1U;
    if (edge && !cup_reverse && !cup_turn) {
        if (++cup_edges_without_advance > 3U) {
            TX("CUP stopped: boundary still present after retreat and turn.\r\n");
            return 0;
        }
        cup_direction = edge == 1U ? track_sensor_order : edge == 2U ? -track_sensor_order : -cup_direction;
        cup_reverse = 2U;
        cup_turn = (byte)(5U + cup_steps % 4U);
    }
    if (cup_reverse) {
        --cup_reverse;
        *left = *right = -18;
        move = "RETREAT";
    } else if (cup_turn) {
        --cup_turn;
        *left = TRACK_CORNER_TRAVEL * cup_direction;
        *right = -*left;
        move = "TURN";
    } else {
        cup_edges_without_advance = 0U;
        *left = *right = 20;
        move = "FORWARD";
    }
    TX("CUP step "); TXD(++cup_steps);
    TX(" filtered ADC I/IV="); TXD(track_filtered_raw(i_samples)); TX("/"); TXD(track_filtered_raw(iv_samples));
    TX(" dark% I/IV="); TXD(dark_i); TX("/"); TXD(dark_iv);
    TX(" edge="); TXD(edge); TX(" "); TX(move);
    TX(" L/R="); TXS(*left); TX("/"); TXS(*right); TX("\r\n");
    return 1;
}
#endif

static int check_fast_pair(const Joint *left_joint, word left_goal, word *left_actual,
                           const Joint *right_joint, word right_goal, word *right_actual,
                           const char *phase)
{
    byte attempt;
#ifdef CM530_V16_SWEEP
    const byte attempts = phase[0] == 's' ? 5U :
#ifdef CM530_V16_LAND_RETRY
                          (track_active && phase[0] == 'l' && phase[1] == 'a' ? 6U : 3U);
#else
                          3U;
#endif
#else
    const byte attempts = 3U;
#endif
    for (attempt = 0U; attempt < attempts; ++attempt) {
        int left_error;
        int right_error;
        if (track_active && track_stop)
            return 0;
#ifdef CM530_LAB02
        if (!lab02_gate_read(left_joint->id, left_goal, attempt, left_actual) ||
            !lab02_gate_read(right_joint->id, right_goal, attempt, right_actual)) {
            lab02_motion_fault(2);
            return 0;
        }
#else
        if (!dxl_read_register(left_joint->id, P_PRESENT_POSITION_L, 2U, left_actual) ||
            !dxl_read_register(right_joint->id, P_PRESENT_POSITION_L, 2U, right_actual))
            return 0;
#endif
        left_error = (int)*left_actual - left_goal;
        right_error = (int)*right_actual - right_goal;
        if (left_error >= -WALK_JOINT_TOLERANCE && left_error <= WALK_JOINT_TOLERANCE &&
            right_error >= -WALK_JOINT_TOLERANCE && right_error <= WALK_JOINT_TOLERANCE) {
#ifdef CM530_V16_SWEEP
#ifdef CM530_V16_LAND_RETRY
            if (attempt >= 3U && attempts == 6U)
                TX("FAST land resend passed\r\n");
            else
#endif
            if (attempt >= 3U)
                TX("FAST sweep extra retry passed\r\n");
#endif
            return 1;
        }
#ifdef CM530_V16_LAND_RETRY
        if (attempt == 2U && attempts == 6U) {
            delay_with_ir(1U, phase, 1);
            if (track_stop)
                return 0;
            TX("FAST land resend ");
            TX(phase);
            TX("\r\n");
            send_foot_targets(-1, 0);
            delay_with_ir(WALK_LAND_WAIT_MS, phase, 1);
            continue;
        }
#endif
        if (attempt + 1U < attempts)
            delay_with_ir(WALK_POSITION_RECHECK_MS, phase, 1);
    }

#ifdef CM530_LAB02
    lab02_motion_fault(1);
#endif
    TX("FAST gait lag ");
    TX(phase);
    TX(" L actual/goal=");
    TXD(*left_actual);
    TX("/");
    TXD(left_goal);
    TX(" R actual/goal=");
    TXD(*right_actual);
    TX("/");
    TXD(right_goal);
    TX("\r\n");
    return 0;
}

static int check_fast_knees(byte tripod, int lifted, int lift_amount, const char *phase)
{
    byte left = tripod == 0U ? 0U : 1U;
    byte right = tripod == 0U ? 4U : 5U;
    word left_actual;
    word right_actual;
    return check_fast_pair(&legs[left].knee, knee_target(left, lifted, lift_amount), &left_actual,
                           &legs[right].knee, knee_target(right, lifted, lift_amount), &right_actual,
                           phase);
}

static void step_once(int left_travel, int right_travel)
{
    static const char *const phases[2][3] = {
        {"lift_a", "sweep_a", "land_a"},
        {"lift_b", "sweep_b", "land_b"}
    };
    byte tripod;
    byte index;
    int walking = track_active || left_travel == right_travel
#ifdef CM530_LAB02
                  || lab02_fixed
#endif
                  ;
    word speed = walking ? WALK_SPEED : TURN_SPEED;
    int lift_amount = walking ? WALK_KNEE_LIFT : KNEE_LIFT;
    u32 lift_wait = walking ? WALK_LIFT_WAIT_MS : LIFT_WAIT_MS;
    u32 land_wait = walking ? WALK_LAND_WAIT_MS : LAND_WAIT_MS;
#if defined(CM530_V16_RESIDUAL) && !defined(CM530_LAP_FOLLOW_SETTLE_MS)
    if (track_active) {
        lift_wait = (u32)track_trial_lift_ms;
        land_wait = (u32)track_trial_land_ms;
    }
#endif
    if (!stance_ready) {
        TX("Move to saved home with o or teach a standing pose with n first.\r\n");
        return;
    }

    for (index = 0U; index < LEG_COUNT; ++index) {
        word hip_torque;
        word knee_torque;
#ifdef CM530_LAB_CAL
        if (lab_interrupt()) {
            track_stop = 1;
            return;
        }
#endif
        if (!dxl_read_register(legs[index].hip.id, P_TORQUE_ENABLE, 1U, &hip_torque) ||
            !dxl_read_register(legs[index].knee.id, P_TORQUE_ENABLE, 1U, &knee_torque) ||
            hip_torque != 1U || knee_torque != 1U) {
            stance_ready = 0;
            TX("Motion canceled; check servo torque and move to home again with o.\r\n");
            return;
        }
        if (gait_speed != speed &&
            (!set_joint_speed(&legs[index].hip, speed) ||
             !set_joint_speed(&legs[index].knee, speed))) {
            stance_ready = 0;
            TX("Motion canceled; could not set joint speed.\r\n");
            return;
        }
    }
    gait_speed = speed;

    ir_position = "unmarked";
    ir_motion = track_active ? "line_follow" :
                walking ? "walk" : (left_travel > 0 ? "turn_cw" : "turn_ccw");
#ifdef CM530_LAP_IR_SPIN
    if (ir_spin_active)
        ir_motion = left_travel > 0 ? "turn_cw" : "turn_ccw";
#endif
    for (tripod = 0U; tripod < 2U; ++tripod) {
        /* Monitor LF for tripod A and RF (including ID 2) for tripod B. */
        byte monitor = tripod == 0U ? 0U : 5U;
        word hip_position = 0U;
        word knee_position = 0U;
        word left_hip = 0U;
        word right_hip = 0U;
        u32 sweep_settle = WALK_SWEEP_SETTLE_MS;
        int lift_ok = 1;
        int feedback_ok = 0;

#ifdef CM530_LAB02
        if (!lab02_room()) {
            track_stop = 1;
            break;
        }
#endif
#ifdef CM530_FIELD_PROBE
        if (cup_active && !cup_pick_stride(&left_travel, &right_travel)) {
            track_stop = 1;
            break;
        }
#endif
        if (track_active
#ifdef CM530_FIELD_PROBE
            && !cup_active
#endif
#ifdef CM530_LAP_IR_SPIN
            && !ir_spin_active
#endif
            && !track_pick_stride(&left_travel, &right_travel)) {
#ifdef CM530_LAB02
            lab02_motion_fault(3);
#endif
            break;
        }
#ifdef CM530_LAP_FOLLOW_SETTLE_MS
        /* An ordinary follow decision clears both counters, including on reacquisition. */
        if (track_active && !track_search_steps && !track_corner_steps
#ifdef CM530_FIELD_PROBE
            && !cup_active && !ir_spin_active
#endif
        ) {
            lift_wait = (u32)track_trial_lift_ms;
            land_wait = (u32)track_trial_land_ms;
            sweep_settle = CM530_LAP_FOLLOW_SETTLE_MS;
        } else {
            lift_wait = walking ? WALK_LIFT_WAIT_MS : LIFT_WAIT_MS;
            land_wait = walking ? WALK_LAND_WAIT_MS : LAND_WAIT_MS;
        }
#endif
#ifdef CM530_LAB_CAL
        if (lab_interrupt()) {
            track_stop = 1;
            break;
        }
#endif
        track_motion_hint = 0;
#ifdef CM530_LAB_CAL
        lab_track_event(0U, 1U, left_travel, right_travel);
#endif
        send_foot_targets(tripod, lift_amount);
        delay_with_ir(lift_wait, phases[tripod][0], 1);
        if (walking && (!track_active || !track_stop)
#ifdef CM530_LAB02
            && !(lab02_fixed && lab_interrupt())
#endif
        )
            lift_ok = check_fast_knees(tripod, tripod, lift_amount, phases[tripod][0]);
#ifdef CM530_LAB_CAL
        lab_track_event(0U, 0U, left_travel, right_travel);
#endif

        if (lift_ok && (!track_active || !track_stop)
#ifdef CM530_LAB02
            && !(lab02_fixed && lab_interrupt())
#endif
        ) {
            u32 max_travel = 0U;
            u32 sweep_wait = SWEEP_WAIT_MS;
            for (index = 0U; index < LEG_COUNT; ++index) {
                int travel = index < 3U ? left_travel : right_travel;
                int phase = legs[index].tripod == tripod ? 1 : -1;
                int goal = phase * travel;
                int delta = goal - current_hip_offsets[index];
                u32 distance = (u32)(delta < 0 ? -delta : delta);
                if (distance > max_travel)
                    max_travel = distance;
                current_hip_offsets[index] = goal;
            }
            if (walking)
                sweep_wait = sweep_settle + (WALK_SWEEP_US_PER_TICK * max_travel + 999U) / 1000U;
#ifdef CM530_LAB_CAL
            lab_track_event(1U, 1U, left_travel, right_travel);
#endif
            send_foot_targets(tripod, lift_amount);
            if (track_active && left_travel > 0 && right_travel > 0) {
                track_motion_slot = 0U;
                track_motion_count = 0U;
                track_motion_candidate = 0;
                track_motion_agreement = 0U;
                track_watch_motion = 1;
            }
            delay_with_ir(sweep_wait, phases[tripod][1], 1);
            track_watch_motion = 0;
        }
        if (lift_ok && (!track_active || !track_stop)
#ifdef CM530_LAB02
            && !(lab02_fixed && lab_interrupt())
#endif
        ) {
            if (walking)
                feedback_ok = check_fast_pair(&legs[0].hip, hip_target(0U), &left_hip,
                                              &legs[5].hip, hip_target(5U), &right_hip,
                                              phases[tripod][1]);
            else
                feedback_ok = dxl_read_register(legs[monitor].hip.id, P_PRESENT_POSITION_L, 2U, &hip_position) &&
                              dxl_read_register(legs[monitor].knee.id, P_PRESENT_POSITION_L, 2U, &knee_position);
        }
#ifdef CM530_LAB_CAL
        if (lift_ok) lab_track_event(1U, 0U, left_travel, right_travel);
        lab_track_event(2U, 1U, left_travel, right_travel);
#endif
        send_foot_targets(-1, 0);
        delay_with_ir(land_wait, phases[tripod][2], 1);
        if (walking && feedback_ok && (!track_active || !track_stop)
#ifdef CM530_LAB02
            && !(lab02_fixed && lab_interrupt())
#endif
        )
            feedback_ok = check_fast_knees(tripod, -1, lift_amount, phases[tripod][2]);
#ifdef CM530_LAB_CAL
        lab_track_event(2U, 0U, left_travel, right_travel);
#endif
        if (track_active && track_stop)
            break;

        if (!feedback_ok) {
            stance_ready = 0;
            ir_motion = "idle";
            TX("Motion stopped after commanding all feet down; joint position unconfirmed.\r\n");
            return;
        }

#ifdef CM530_LAB02
        if (lab02_motion()) continue;
#endif
        if (walking) {
            TX("FAST hip actual/goal LF=");
            TXD(left_hip);
            TX("/");
            TXD(hip_target(0U));
            TX(" RF=");
            TXD(right_hip);
            TX("/");
            TXD(hip_target(5U));
        } else {
            TX(legs[monitor].name);
            TX(" hip actual/goal=");
            TXD(hip_position);
            TX("/");
            TXD(hip_target(monitor));
            TX(" knee actual/goal=");
            TXD(knee_position);
            TX("/");
            TXD(knee_target(monitor, tripod, lift_amount));
        }
        TX("\r\n");
        if (walking && !ir_logging)
            print_ir_raw();
    }
    ir_motion = "idle";
    while (USART_GetFlagStatus(USART3, USART_FLAG_RXNE) != RESET) {
        byte key = (byte)USART_ReceiveData(USART3);
        if (track_active && key == 'q')
            track_stop = 1;
        else
            (void)ir_capture_key(key);
    }
    if (!track_active) {
        TX(walking ? "Walk cycle complete. " : "Turn cycle complete. ");
        TX("All six feet commanded down.\r\n");
    }
}

#ifdef CM530_LAP_IR_SPIN
static void run_ir_spin(int direction)
{
    byte completed = 0U;
    if (!stance_ready) {
        TX("Move to saved home with o first.\r\n");
        return;
    }

    ir_spin_active = 1;
    track_active = 1;
    track_stop = 0;
    TX(direction > 0 ? "IR SPIN start CW; planned cycles " :
                       "IR SPIN start CCW; planned cycles ");
    TXD(IR_SPIN_CYCLES);
    TX("\r\n");
    ir_logging = 0;
    (void)ir_capture_key('s');
    while (completed < IR_SPIN_CYCLES && !track_stop && stance_ready) {
        step_once(direction * TRACK_CORNER_TRAVEL, -direction * TRACK_CORNER_TRAVEL);
        if (!track_stop && stance_ready)
            ++completed;
    }
    (void)ir_capture_key('x');
    ir_spin_active = 0;
    track_active = 0;
    TX("IR SPIN cycles completed ");
    TXD(completed);
    TX("\r\n");
}
#endif

#ifdef CM530_FIELD_PROBE
static void run_cup_probe(void)
{
    if (!stance_ready || !cup_calibrated) {
        TX("CUP requires home o and fresh j/m calibration.\r\n");
        return;
    }
    cup_steps = cup_reverse = cup_turn = cup_hits = cup_edge = cup_edges_without_advance = cup_started = 0U;
    cup_direction = 1;
    cup_active = track_active = 1;
    track_stop = 0;
    TX("CUP probe started; q stops.\r\n");
    while (!track_stop && stance_ready)
        step_once(0, 0);
    cup_active = track_active = 0;
    TX("CUP probe ended.\r\n");
}
#endif

static void run_track(void)
{
    if (!stance_ready) {
        TX("Move to saved home with o first.\r\n");
        return;
    }

    track_previous_correction = 0;
    track_last_direction = 0;
    track_search_steps = 0U;
    track_corner_steps = 0U;
    track_last_left_travel = TRACK_TRAVEL;
    track_last_right_travel = TRACK_TRAVEL;
    track_previous_edge_side = 0;
    track_motion_hint = 0;
#ifdef CM530_TRACK_QUICK_RELOSS
    track_verify_steps = track_quick_losses = 0U;
#endif
#ifdef CM530_TRACK_CORNER_SCAN
    track_scan_steps = 0U;
    track_scan_direction = 0;
    track_recovery_direction = 0;
    track_error_count = track_error_next = 0U;
#endif
#if defined(CM530_LAP_IR_SPIN) && !defined(CM530_TRACK_ADAPTIVE_FOLLOW)
    recent_pivot_steps = 0U;
#endif
#ifdef CM530_V16_RESIDUAL
    track_residual_ready = 0;
    track_last_left_travel = track_trial_stride;
    track_last_right_travel = track_trial_stride;
    TX(track_residual_enabled ? "PPO ON" : "PPO OFF");
#if defined(CM530_LAP_IR_SPIN) && !defined(CM530_TRACK_ADAPTIVE_FOLLOW)
    TX(confirm_reverse_pivot ? " reverse confirm ON" : " reverse confirm OFF");
#endif
    TX(" follow stride ");
    TXD((word)track_trial_stride);
    TX(" lift/land ms ");
    TXD((word)track_trial_lift_ms);
    TX("/");
    TXD((word)track_trial_land_ms);
#ifdef CM530_TRACK_TUNABLE_DEADBAND
    TX(" straight deadband pp ");
    TXD((word)track_deadband);
#endif
#ifdef CM530_LAP_FOLLOW_SETTLE_MS
    TX(" follow settle ms ");
    TXD(CM530_LAP_FOLLOW_SETTLE_MS);
    TX(" correction/pivot ticks ");
    TXD(TRACK_MAX_CORRECTION);
    TX("/");
    TXD(TRACK_CORNER_TRAVEL);
#endif
    TX("\r\n");
#endif
    track_stop = 0;
    track_active = 1;
    TX("Line demo started. Press q to stop.\r\n");
    while (!track_stop && stance_ready)
        step_once(0, 0);
    track_active = 0;
    TX("Line demo stopped.\r\n");
}

#ifdef CM530_LAB_CAL
#include "lab_calibration.inc"
#endif

/* ---------------- PC serial print ---------------- */
void TxDByte_PC(byte b)
{
USART_SendData(USART3, b);
while (USART_GetFlagStatus(USART3, USART_FLAG_TC) == RESET);
}
void TxDString_PC(const char *p)
{
while (*p != '\0') TxDByte_PC((byte)*p++);
}
void TxDDecimal(u32 value)
{
byte digits[10], length = 0;
do {
digits[length++] = (byte)('0' + (value % 10));
value /= 10;
} while (value != 0);
while (length > 0) TxDByte_PC(digits[--length]);
}
void TxDSigned(int value)
{
if (value < 0) {
TxDByte_PC('-');
value = -value;
} else TxDByte_PC('+');
TxDDecimal((word)value);
}
/* ---------------- IR sensors (read and print only) ---------------- */
static word IR_Sample(ADC_TypeDef *adc, GPIO_TypeDef *port, u16 pinP, u16 pinM)
{
word v;
#ifdef CM530_LAB_CAL
word polls = 200U;
#endif
GPIO_SetBits(port, pinP);
GPIO_ResetBits(port, pinM);
GPIO_ResetBits(GPIOC, SEL_MASK);
uDelay(30);
ADC_ClearFlag(adc, ADC_FLAG_EOC);
ADC_SoftwareStartConvCmd(adc, ENABLE);
#ifdef CM530_LAB_CAL
while (ADC_GetFlagStatus(adc, ADC_FLAG_EOC) == RESET && polls > 0U) {
    --polls;
    uDelay(1U);
}
v = ADC_GetFlagStatus(adc, ADC_FLAG_EOC) == RESET ? 65535U : ADC_GetConversionValue(adc);
#else
while (ADC_GetFlagStatus(adc, ADC_FLAG_EOC) == RESET) { }
v = ADC_GetConversionValue(adc);
#endif
GPIO_ResetBits(port, pinP | pinM);
return v;
}
void IR_Read(void)
{
IR_1 = IR_Sample(ADC1, GPIOA, PIN_SIG_MOT1P, PIN_SIG_MOT1M);
IR_4 = IR_Sample(ADC2, GPIOC, PIN_SIG_MOT4P, PIN_SIG_MOT4M);
#ifdef CM530_LAB_CAL
if (track_active && (IR_1 > 4095U || IR_4 > 4095U)) track_stop = 1;
#ifdef CM530_LAB02
lab02_raw_ir(IR_4, IR_1);
#endif
#endif
}
/* 0 at center, about +/-1000 for a full black-white swing. */
int IR_CenterError(word raw, word center, word blackMin, word whiteMax)
{
int span = (int)whiteMax - (int)blackMin, e;
if (span <= 0) return 0;
e = (((int)raw - (int)center) * 1000) / span;
if (e < -1000) e = -1000;
if (e > 1000) e = 1000;
return e;
}
int IR_Diff(void)
{
return IR_CenterError(IR_1, CAL_CEN1, CAL_MIN1, CAL_MAX1) -
IR_CenterError(IR_4, CAL_CEN4, CAL_MIN4, CAL_MAX4);
}
const char *Steer_Name(byte s)
{
if (s == STEER_LEFT) return "LEFT";
if (s == STEER_RIGHT) return "RIGHT";
if (s == STEER_LOST) return "LOST";
return "STRAIGHT";
}
/* Every ~10 ms: filter DIFF, detect "both white", remember the last side, fill the window. */
void Steer_Update(void)
{
int s;
gDiff = IR_Diff();
gFDiff += (gDiff - gFDiff) / STEER_FILTER_DIV;
gIrLostNow = (IR_1 > WHITE1 && IR_4 > WHITE4) ? 1U : 0U;
s = STEER_SIGN * gFDiff;
if (!gIrLostNow) {
if (s < -LAST_SIDE_MIN) gLastSide = STEER_RIGHT;
else if (s > LAST_SIDE_MIN) gLastSide = STEER_LEFT;
}
if (gWinCnt < 60000U) {
gWinSum += gFDiff;
++gWinCnt;
if (gIrLostNow) ++gWinLost;
else if (s < -STEER_RIGHT_ENTER) ++gWinRight;
else if (s > STEER_LEFT_ENTER) ++gWinLeft;
}
}
/* Decide the displayed state from the window since the previous print (display only). */
void Steer_Decide(void)
{
int s;
byte lost, wantRight, wantLeft;
if (gWinCnt == 0U) {
gWinAvg = gFDiff;
lost = gIrLostNow;
gRightPct = 0U;
gLeftPct = 0U;
} else {
gWinAvg = (int)(gWinSum / (long)gWinCnt);
lost = (byte)(((u32)gWinLost * 2U >= (u32)gWinCnt) || gIrLostNow);
gRightPct = (byte)(((u32)gWinRight * 100U) / (u32)gWinCnt);
gLeftPct = (byte)(((u32)gWinLeft * 100U) / (u32)gWinCnt);
}
gWinSum = 0;
gWinCnt = 0U;
gWinLost = 0U;
gWinRight = 0U;
gWinLeft = 0U;
if (lost) {
gSteer = STEER_LOST;
return;
}
if (gSteer == STEER_LOST) gSteer = STEER_STRAIGHT; /* found again */
s = STEER_SIGN * gWinAvg;
wantRight = (byte)(gRightPct >= STEER_RATIO_ENTER || s < -STEER_RIGHT_ENTER);
wantLeft = (byte)(gLeftPct >= STEER_RATIO_ENTER || s > STEER_LEFT_ENTER);
if (wantRight && wantLeft) {
if (gRightPct > gLeftPct) wantLeft = 0U;
else if (gLeftPct > gRightPct) wantRight = 0U;
else {
wantRight = 0U;
wantLeft = 0U;
}
}
if (gSteer == STEER_STRAIGHT) {
if (wantRight) gSteer = STEER_RIGHT;
else if (wantLeft) gSteer = STEER_LEFT;
} else if (gSteer == STEER_RIGHT) {
if (wantLeft) gSteer = STEER_LEFT;
else if (gRightPct < STEER_RATIO_HOLD && s > -STEER_RIGHT_EXIT) gSteer = STEER_STRAIGHT;
} else {
if (wantRight) gSteer = STEER_RIGHT;
else if (gLeftPct < STEER_RATIO_HOLD && s < STEER_LEFT_EXIT) gSteer = STEER_STRAIGHT;
}
}
void IR_Print(void)
{
TX("IR1=");
TXD(IR_1);
TX(" IR4=");
TXD(IR_4);
TX(" DIFF=");
TXS(gDiff);
TX(" FDIFF=");
TXS(gFDiff);
if (gIrLostNow) TX(" [BOTH WHITE]");
TX(" last=");
TX(Steer_Name(gLastSide));
TX(" -> ");
TX(Steer_Name(gSteer));
TX("\r\n");
}
/* mDelay() that keeps reading the IR sensors every 10 ms and prints every IR_PRINT_MS. */
void mDelayIR(u32 ms)
{
static word printTimer = 0U;
while (ms >= 10U)
{
mDelay(10);
ms -= 10U;
IR_Read();
Steer_Update();
printTimer = (word)(printTimer + 10U);
if (printTimer >= IR_PRINT_MS)
{
printTimer = 0U;
Steer_Decide();
IR_Print();
}
}
if (ms > 0U) mDelay(ms);
}
/* ---------------- System setup ---------------- */
void RCC_Configuration(void)
{
RCC_DeInit();
RCC_HSEConfig(RCC_HSE_ON);
if (RCC_WaitForHSEStartUp() == SUCCESS)
{
FLASH_PrefetchBufferCmd(FLASH_PrefetchBuffer_Enable);
FLASH_SetLatency(FLASH_Latency_2);
RCC_HCLKConfig(RCC_SYSCLK_Div1);
RCC_PCLK2Config(RCC_HCLK_Div1);
RCC_ADCCLKConfig(RCC_PCLK2_Div6);
RCC_PCLK1Config(RCC_HCLK_Div2);
RCC_PLLConfig(RCC_PLLSource_HSE_Div1, RCC_PLLMul_9); /* 72 MHz */
RCC_PLLCmd(ENABLE);
while (RCC_GetFlagStatus(RCC_FLAG_PLLRDY) == RESET) { }
RCC_SYSCLKConfig(RCC_SYSCLKSource_PLLCLK);
while (RCC_GetSYSCLKSource() != 0x08) { }
}
RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
RCC_APB2Periph_GPIOC | RCC_APB2Periph_AFIO | RCC_APB2Periph_ADC1 |
RCC_APB2Periph_ADC2 | RCC_APB2Periph_USART1, ENABLE);
RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);
}
void NVIC_Configuration(void)
{
#ifdef VECT_TAB_RAM
NVIC_SetVectorTable(NVIC_VectTab_RAM, 0x0);
#else
NVIC_SetVectorTable(NVIC_VectTab_FLASH, 0x3000);
#endif
}
static void GpioInit(GPIO_TypeDef *port, u16 pins, GPIOMode_TypeDef mode)
{
GPIO_InitTypeDef g;
GPIO_StructInit(&g);
g.GPIO_Pin = pins;
g.GPIO_Speed = GPIO_Speed_50MHz;
g.GPIO_Mode = mode;
GPIO_Init(port, &g);
}
void GPIO_Configuration(void)
{
GpioInit(GPIOB, PIN_PC_TXD, GPIO_Mode_AF_PP); /* USART3 TX */
GpioInit(GPIOB, PIN_PC_RXD, GPIO_Mode_IN_FLOATING); /* USART3 RX */
#ifdef CM530_V16_AUTOSTART
GpioInit(GPIOB, AUTO_START_BUTTON, GPIO_Mode_IPU);
#endif
#ifdef CM530_LAB_CAL
GpioInit(GPIOB, LAB_SYNC_PIN, GPIO_Mode_Out_PP); /* AUX video sync */
#endif
GpioInit(GPIOA, PIN_SIG_MOT1P | PIN_SIG_MOT1M, GPIO_Mode_Out_PP);
GpioInit(GPIOC, SEL_MASK | PIN_LED_POWER | PIN_SIG_MOT4P | PIN_SIG_MOT4M, GPIO_Mode_Out_PP);
GpioInit(GPIOC, PIN_ADC0 | PIN_VDD_VOLT, GPIO_Mode_AIN);
GpioInit(GPIOA, GPIO_Pin_5, GPIO_Mode_AIN); /* Port 4 ADC: ADC2 ch5 */
}
static void AdcInit(ADC_TypeDef *adc, u8 channel)
{
ADC_InitTypeDef a;
ADC_StructInit(&a);
a.ADC_Mode = ADC_Mode_Independent;
a.ADC_ScanConvMode = DISABLE;
a.ADC_ContinuousConvMode = DISABLE;
a.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
a.ADC_DataAlign = ADC_DataAlign_Right;
a.ADC_NbrOfChannel = 1;
ADC_Init(adc, &a);
ADC_RegularChannelConfig(adc, channel, 1, ADC_SampleTime_71Cycles5);
ADC_Cmd(adc, ENABLE);
ADC_ResetCalibration(adc);
while (ADC_GetResetCalibrationStatus(adc));
ADC_StartCalibration(adc);
while (ADC_GetCalibrationStatus(adc));
}
void ADC_Configuration(void)
{
AdcInit(ADC1, ADC_Channel_10);
AdcInit(ADC2, ADC_Channel_5);
}
void USART_Configuration(u32 baudrate)
{
USART_InitTypeDef u;
USART_StructInit(&u);
u.USART_BaudRate = baudrate;
u.USART_WordLength = USART_WordLength_8b;
u.USART_StopBits = USART_StopBits_1;
u.USART_Parity = USART_Parity_No;
u.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
u.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
USART_DeInit(USART3);
mDelay(10);
USART_Init(USART3, &u);
USART_Cmd(USART3, ENABLE);
}
void SysTick_Configuration(void)
{
SysTick_SetReload(9);
SysTick_ITConfig(ENABLE);
}
void __ISR_DELAY(void)
{
if (gwTimingDelay != 0x00) gwTimingDelay--;
}
void mDelay(u32 nTime)
{
#ifdef CM530_V16_AUTOSTART
if (auto_home_active && nTime > 2U) {
    while (nTime-- && !auto_stop_requested()) uDelay(1000U);
    return;
}
#endif
#ifdef CM530_LAB_CAL
if (lab_home_busy && nTime > 2U) {
    while (nTime-- && !lab_interrupt()) uDelay(1000U);
    return;
}
#endif
uDelay(nTime * 1000);
}
void uDelay(u32 nTime)
{
SysTick_CounterCmd(SysTick_Counter_Enable);
gwTimingDelay = nTime;
while (gwTimingDelay != 0);
SysTick_CounterCmd(SysTick_Counter_Disable);
SysTick_CounterCmd(SysTick_Counter_Clear);
}
