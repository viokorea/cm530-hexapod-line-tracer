/* Host smoke test for the actual lab command routines, with synthetic IO. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>

typedef uint8_t byte;
typedef uint16_t word;
typedef uint32_t u32;
typedef struct { byte id; int direction; word neutral; } Joint;
typedef struct { const char *name; Joint hip, knee; byte tripod; } Leg;
typedef struct { u32 PCLK1_Frequency, HCLK_Frequency; } RCC_ClocksTypeDef;
typedef struct { word TIM_Prescaler, TIM_Period; } TIM_TimeBaseInitTypeDef;

enum { TIM2, USART3, USART_FLAG_RXNE, RCC_APB1Periph_TIM2, GPIOB, GPIO_Pin_12, ENABLE,
       P_PRESENT_POSITION_L, P_CW_ANGLE_LIMIT_L, P_CCW_ANGLE_LIMIT_L, P_TORQUE_ENABLE,
       P_MOVING_SPEED_L, P_GOAL_POSITION_L };
#define RESET 0
#define LEG_COUNT 6U
#define WALK_SPEED 420U
#ifdef CM530_LAB02
#define TRACK_CORNER_TRAVEL 56
#define WALK_JOINT_TOLERANCE 10
static int lab02_fixed, track_stop;
static void step_once(int left, int right);
static int dxl_read_bytes_once(byte id, byte reg, byte count, byte *data) {
    byte sample[] = {0, 2, 10, 0, 20, 4, 118};
    unsigned i;
    assert(id == 16 && reg == P_PRESENT_POSITION_L && count == 7);
    for (i=0; i<count; ++i) data[i]=sample[i];
    return 1;
}
#endif
#define TURN_SPEED 35U
#define WALK_KNEE_LIFT 42U
#define WALK_LIFT_WAIT_MS 70U
#define WALK_SWEEP_SETTLE_MS 25U
#define WALK_SWEEP_US_PER_TICK 1600U
#define WALK_LAND_WAIT_MS 70U
#define TX(value) ((void)(value))
#define TXD(value) ((void)(value))
#define TXS(value) ((void)(value))

static Leg legs[6] = {{"LF", {16,-1,512},{6,-1,512},0}, {"LM",{12,-1,512},{1,-1,512},1},
    {"LR",{5,-1,512},{9,-1,512},0}, {"RR",{4,1,512},{14,-1,512},1},
    {"RM",{11,1,512},{10,-1,512},0}, {"RF",{2,1,512},{3,-1,512},1}};
static u32 ticks, abort_at, clock_running;
static int abort_seen, stance_ready, lab_home_busy, home_saved, track_search_steps, track_corner_steps;
static word IR_4, IR_1, gait_speed, home_positions[12];
static int current_hip_offsets[6];
static int writes, pose_count, last_pose, torque_writes;
static byte last_goal_id;
static unsigned monitor_rows, sync_rows, ir_rows;
static int ir_fault;
static word servo_position, angle_high, torque_state, goal_position;
static const char *received;

static word TIM_GetCounter(int timer) { (void)timer; return (word)(ticks += clock_running); }
static void RCC_GetClocksFreq(RCC_ClocksTypeDef *c) { c->PCLK1_Frequency=36000000; c->HCLK_Frequency=72000000; }
static void RCC_APB1PeriphClockCmd(int a,int b) { (void)a; (void)b; }
static void TIM_TimeBaseStructInit(TIM_TimeBaseInitTypeDef *c) { c->TIM_Prescaler=0; }
static void TIM_TimeBaseInit(int timer,TIM_TimeBaseInitTypeDef *c) { (void)timer; assert(c->TIM_Prescaler==35999); }
static void TIM_Cmd(int a,int b) { (void)a; (void)b; }
static void GPIO_SetBits(int a,int b) { (void)a; (void)b; }
static void GPIO_ResetBits(int a,int b) { (void)a; (void)b; }
static int USART_GetFlagStatus(int a,int b) { (void)a; (void)b; return *received || (!abort_seen && ticks>=abort_at); }
static byte USART_ReceiveData(int port) { (void)port; if (*received) return (byte)*received++; abort_seen=1; return 'q'; }
static void uDelay(u32 us) { ticks += us/500; }
static void TxDByte_PC(byte type) { if (type == 'M') ++monitor_rows; if (type == 'Y') ++sync_rows; if (type == 'I') ++ir_rows; }
static void IR_Read(void) { IR_4=400; IR_1=ir_fault ? 65535 : 401; }
static int dxl_read_register_once(byte id,byte reg,byte count,word *value) {
    (void)id; (void)count;
    if (reg==P_PRESENT_POSITION_L) *value=servo_position;
    else if (reg==P_CW_ANGLE_LIMIT_L) *value=200;
    else if (reg==P_CCW_ANGLE_LIMIT_L) *value=angle_high;
    else if (reg==P_TORQUE_ENABLE) *value=torque_state;
    else if (reg==P_GOAL_POSITION_L) *value=goal_position;
    else *value=300;
    return 1;
}
static int dxl_read_register(byte id,byte reg,byte n,word *dest) { return dxl_read_register_once(id,reg,n,dest); }
static void dxl_write_word(byte id,byte reg,word value) {
    assert(reg==P_GOAL_POSITION_L); ++writes; goal_position=value; last_goal_id=id;
    if (torque_state) servo_position=value;
}
static void dxl_write_byte(byte id,byte reg,byte value) { (void)id; assert(reg==P_TORQUE_ENABLE); ++torque_writes; torque_state=value; }
static int set_joint_speed(const Joint *joint,word speed) { (void)joint; (void)speed; return 1; }
static word hip_target(byte index) { return (word)(512+current_hip_offsets[index]); }
static word knee_target(byte i,int t,int l) { return (word)(512-(legs[i].tripod==t?l:0)); }
static void send_foot_targets(int lift,int height) { (void)height; ++pose_count; last_pose=lift; }
static void run_track(void) {}
static void print_menu(void) {}
static int initialize_stance(const word *goals) { (void)goals; return 1; }

#include "../lab_calibration.inc"

#ifdef CM530_LAB02
static void step_once(int left, int right) {
    word actual;
    if (!lab02_room()) { track_stop=1; return; }
    lab_track_event(0, 1, left, right);
    lab02_sent(0, WALK_KNEE_LIFT);
    assert(!lab02_detail || lab02_gate_read(16, 512, 0, &actual));
    if (!lab_wait(70)) stance_ready=0;
    send_foot_targets(-1, 0);
    lab_track_event(2, 0, left, right);
}
#endif

static void reset_fixture(void) {
    ticks=0; abort_at=UINT32_MAX; abort_seen=0; received=""; clock_running=0;
    lab_ms=0; lab_clock_previous=0; lab_submillisecond=0; lab_job=LAB_IDLE;
    writes=0; torque_writes=0; pose_count=0; last_pose=-2; servo_position=512; angle_high=800;
    last_goal_id=0;
    monitor_rows=sync_rows=ir_rows=0; ir_fault=0;
    lab_released_id=0; torque_state=1; goal_position=512;
    stance_ready=1; gait_speed=WALK_SPEED;
}

int main(void) {
    reset_fixture(); lab_init();
    ticks=65000; assert(lab_now()==32500);
    ticks+=1000; assert(lab_now()==33000);

#ifdef CM530_LAB_READONLY
    static const char *const commands[] = {"servo 16 15 300\n", "gait 30 30 1 0\n", "track 15\n",
                                            "release 16 5300\n", "lock 16 5300\n", "monitor 1 100\n"};
    unsigned index;
    for (index=0; index<sizeof(commands)/sizeof(commands[0]); ++index) {
        reset_fixture(); received=commands[index];
        lab_command();
        assert(writes==0 && torque_writes==0 && pose_count==0);
        assert(monitor_rows==(index==5 ? 12U : 0U));
    }
    for (unsigned key=0; key<256; ++key)
        if (key!='!' && key!='i' && key!='p') assert(lab_key((byte)key));
#else
#ifdef CM530_LAB02
    reset_fixture(); received="fixed 30 30 1 1\n";
    lab_command();
    assert(pose_count==1 && last_pose==-1 && lab_job==LAB_IDLE && !lab_dropped);
    reset_fixture(); angle_high=520; received="fixed 30 30 1 0\n";
    lab_command();
    assert(pose_count==0 && lab02_reason==6);
    reset_fixture(); abort_at=30;
    lab02_run(30,30,1,0,0);
    assert(abort_seen && lab_aborted && pose_count==1 && last_pose==-1);
    reset_fixture();
    lab_start(LAB_GAIT, 0);
    lab02_fixed=1; lab02_halfstep_limit=10;
    while (lab_count<LAB_CAPACITY) lab_row(lab_now(),'P',4,0,0,0,0,0,0);
    assert(!lab02_room() && lab02_reason==4 && lab_dropped==1);
    lab02_fixed=0; lab_end(LAB_FAULT);
#else
    reset_fixture(); abort_at=30;
    lab_gait(30,30,1,0);
    assert(abort_seen && lab_aborted && pose_count==2 && last_pose==-1 && !stance_ready);
    assert(ticks<=34);
#endif

    reset_fixture(); abort_at=900;
    lab_servo(16,15,300);
    assert(abort_seen && lab_aborted && writes==2 && servo_position==527 && !stance_ready);

    reset_fixture(); angle_high=520;
    lab_servo(16,15,300);
    assert(writes==0);

    reset_fixture(); clock_running=1; received="gait 30 30 1 0";
    lab_command();
    assert(pose_count==0);

    reset_fixture();
    lab_monitor(2,100);
    assert(writes==0 && torque_writes==0 && pose_count==0);
    assert(monitor_rows==24U);
    lab_teach(16,0);
    assert(lab_released_id==16 && torque_state==0 && writes==0 && torque_writes==1);
    lab_teach(12,0);
    assert(lab_released_id==16 && torque_writes==1);
    assert(lab_key('o') && !stance_ready);
    servo_position=543;
    lab_teach(16,1);
    assert(torque_state==0 && writes==0);
    servo_position=525;
    lab_teach(16,1);
    assert(lab_released_id==0 && torque_state==1 && goal_position==525 && writes==1 && !stance_ready);

    reset_fixture();
    assert(lab_key('v') && sync_rows==12U && writes==2 && servo_position==512);
    assert(ticks>=20000U);

    reset_fixture(); abort_at=100;
    assert(lab_key('v') && abort_seen && sync_rows==0 && writes==0);

    reset_fixture();
    assert(lab_key('R') && writes==2 && last_goal_id==2 && servo_position==512);
    reset_fixture();
    assert(lab_key('K') && writes==2 && last_goal_id==6 && servo_position==512);
#endif
    reset_fixture();
    assert(lab_key('m') && monitor_rows==12U && writes==0 && torque_writes==0);
    reset_fixture();
    assert(lab_key('I') && ir_rows==100U && writes==0 && torque_writes==0);
    reset_fixture(); ir_fault=1;
    assert(lab_key('I') && ir_rows==0U && lab_job==LAB_IDLE && writes==0);

    puts("lab firmware mock-IO smoke passed");
    return 0;
}
