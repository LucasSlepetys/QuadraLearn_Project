/*
 * AI VALIDATION ONLY: run the real normal application against fake pins/UART/ADC.
 * Reuse the PWM edge simulator to catch pending-enable and shutdown regressions.
 * IMU acquisition is stubbed here; its service has its own isolated tests.
 */
#define main previous_output_test_main
#define installed bench_installed
#define output bench_output
#include "ai_servo_output_test.cpp"
#undef output
#undef installed
#undef main

#include "locomotion.h"
#include "forward_kinematics.h"
#include "internal/standing_posture.h"

int imu_initialize(const ImuSettings *,const ImuMountGeometry *) { return 1; }
void imu_update(uint64_t) {}
void imu_get_snapshot(ImuSnapshot *out) { memset(out,0,sizeof(*out)); }

#include "../../src/robot/main.cpp"

static int normal_id=1000;
static uint64_t heartbeat_at;
static LocomotionStatus normal_state(void) { LocomotionStatus s;locomotion_get_status(&s);return s; }
static void enqueue(const char *module,const char *command,const char *params="{}")
{
    char text[512];
    snprintf(text,sizeof(text),"{\"version\":1,\"type\":\"request\",\"id\":%d,\"module\":\"%s\",\"command\":\"%s\",\"params\":%s}\n",normal_id++,module,command,params);
    Serial.input+=text;
}
static void run_robot(uint64_t duration,int heartbeat=1)
{
    uint64_t end=ai_now_us+duration;
    while(ai_now_us<end) {
        if(heartbeat && ai_now_us-heartbeat_at>=250000 && Serial.input.empty()) {
            enqueue("system","heartbeat");heartbeat_at=ai_now_us;
        }
        loop();advance(100);
    }
}
static void normal_disable(void)
{
    enqueue("locomotion","disable_pwm");run_robot(100000);
    CHECK(normal_state().state==STATE_DISABLED);
    CHECK(bench_output().progress==OUTPUT_COMPLETED);
    for(int n=0;n<12;n++) CHECK(!attached[n]);
}
int main(void)
{
    configure();Serial.capacity=64;
    setup();run_robot(150000);
    CHECK(writes==0 && rises==0);
    CHECK(normal_state().pwm_state==PWM_DISABLED);
    enqueue("system","heartbeat");run_robot(10000);heartbeat_at=ai_now_us;
    enqueue("locomotion","prepare");run_robot(35000);
    CHECK(normal_state().state==STATE_PREPARING);
    CHECK(bench_output().progress==OUTPUT_COMPLETED);
    for(int n=0;n<12;n++) CHECK(attached[n]);
    //An ADC failure after capture cannot cancel the trajectory or turn PWM off.
    double original_voltage=voltage[1];voltage[1]=NAN;
    for(int n=0;n<300 && normal_state().state==STATE_PREPARING;n++) run_robot(100000);
    CHECK(normal_state().state==STATE_WAITING_FOR_FLOOR);
    CHECK(normal_state().problem[LOCO_FEEDBACK_INVALID].active);
    JointAngles destination;
    CHECK(standing_calculate_targets(&settings,&settings.initial_posture,&destination).accepted);
    for(int n=0;n<12;n++) {
        CHECK(fabs(bench_output().commanded[n/3][n%3].q_rad-destination.q_rad[n/3][n%3])<1e-10);
        CHECK(attached[n]);
    }
    enqueue("locomotion","confirm_on_floor");run_robot(20000);
    CHECK(normal_state().state==STATE_STANDING && !normal_state().ready_for_start);
    //Exercise the same production JSON route used by the PC, with failed feedback.
    enqueue("locomotion","set_posture","{\"height_m\":0.1658,\"roll_rad\":0,\"pitch_rad\":0}");
    run_robot(100000);CHECK(normal_state().command[CMD_SET_POSTURE].latest.result==OP_IN_PROGRESS);
    for(int n=0;n<100 && normal_state().command[CMD_SET_POSTURE].latest.result==OP_IN_PROGRESS;n++) run_robot(100000);
    CHECK(normal_state().command[CMD_SET_POSTURE].latest.result==OP_COMPLETED);
    CHECK(normal_state().planned_posture.height_m==0.1658);
    PostureCommand goal={0.1658,0,0};
    CHECK(standing_calculate_targets(&settings,&goal,&destination).accepted);
    for(int n=0;n<12;n++) CHECK(fabs(bench_output().commanded[n/3][n%3].q_rad-destination.q_rad[n/3][n%3])<1e-10);
    //Grounded link loss holds, reconnect alone holds, a fresh request resumes.
    enqueue("locomotion","set_posture","{\"height_m\":0.1608,\"roll_rad\":0.06,\"pitch_rad\":0}");
    run_robot(100000);run_robot(1700000,0);
    CHECK(normal_state().state==STATE_FAULT_HOLD && normal_state().floor_confirmed);
    CHECK(normal_state().last_fault.code==LOCO_CONTROL_LINK_LOST);
    int grounded_writes=writes;
    enqueue("system","heartbeat");run_robot(100000);
    CHECK(writes==grounded_writes && normal_state().state==STATE_FAULT_HOLD);
    enqueue("locomotion","set_posture","{\"height_m\":0.1608,\"roll_rad\":0,\"pitch_rad\":0}");
    run_robot(100000);
    CHECK(normal_state().state==STATE_STANDING && normal_state().command[CMD_SET_POSTURE].latest.result==OP_IN_PROGRESS);
    for(int n=0;n<100 && normal_state().command[CMD_SET_POSTURE].latest.result==OP_IN_PROGRESS;n++) run_robot(100000);
    CHECK(normal_state().command[CMD_SET_POSTURE].latest.result==OP_COMPLETED);
    for(int n=0;n<12;n++) CHECK(attached[n]);
    normal_disable();CHECK(clipped==0);
    voltage[1]=original_voltage;run_robot(120000);
    //A stalled application must cancel a LOW pending enable before servicing it.
    enqueue("locomotion","prepare");run_robot(3000);
    CHECK(bench_output().progress==OUTPUT_IN_PROGRESS);
    int old_rises=rises;advance(101000);loop();
    CHECK(normal_state().state==STATE_FAULT_HOLD);
    CHECK(normal_state().last_fault.code==LOCO_TIMING_ERROR);
    run_robot(100000);CHECK(rises==old_rises);
    for(int n=0;n<12;n++) CHECK(bench_output().channel[n/3][n%3]==CHANNEL_DISABLED);
    normal_disable();
    //Loss after outputs enabled holds pulses, with no automatic resume.
    enqueue("locomotion","prepare");run_robot(100000);
    CHECK(normal_state().state==STATE_PREPARING);
    run_robot(1700000,0);
    CHECK(normal_state().state==STATE_FAULT_HOLD);
    CHECK(normal_state().last_fault.code==LOCO_CONTROL_LINK_LOST);
    int old_writes=writes;run_robot(200000,0);CHECK(writes==old_writes);
    for(int n=0;n<12;n++) CHECK(attached[n]);
    enqueue("system","heartbeat");run_robot(100000);
    CHECK(normal_state().state==STATE_FAULT_HOLD && writes==old_writes);
    normal_disable();
    //A real output-service hardware failure is returned through the normal app.
    enqueue("locomotion","prepare");run_robot(35000);fail_write=0;run_robot(100000);
    CHECK(normal_state().state==STATE_FAULT_HOLD);
    CHECK(normal_state().last_fault.code==LOCO_OUTPUT_ERROR);
    normal_disable();CHECK(clipped==0);
    printf("Normal application + simulated PWM: %d checks passed; no physical robot.\n",checks);
    return 0;
}
