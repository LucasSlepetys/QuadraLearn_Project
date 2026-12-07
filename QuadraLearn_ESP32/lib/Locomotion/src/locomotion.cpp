/*
 * Normal posture coordinator: prepare, confirm floor and adjust planted-foot posture.
 * Receives sensor/output snapshots; publishes instructions, never writes hardware.
 * Feedback after capture warns only. Faults hold; only explicit Disable turns PWM off.
 * Grounded IMU correction follows the clean posture reference; walking is deferred.
 */
#include "locomotion.h"
#include "locomotion_settings.h"
#include "internal/standing_posture.h"
#include "internal/posture_controller.h"
#include "internal/attitude_correction.h"
#include <math.h>
#include <string.h>

enum PrepareStep { PREP_IDLE, PREP_ENABLE, PREP_WAIT_ENABLE, PREP_RAMP, PREP_WAIT_FINAL };
static const LocomotionConfig *config;
static LocomotionStatus status;
static JointFeedbackSnapshot feedback_cache;
static ServoOutputReport output_cache;
static ImuSnapshot imu_cache;
static AttitudeCorrection attitude, attitude_candidate;
static PostureCommand corrected_candidate;
static JointAngles captured, destination;
static StandingTransition transition;
static PostureController posture, posture_candidate;
static int posture_goal_pending, posture_output_pending, control_loss_pending;
static PrepareStep step;
static int initialized, configured, primed, captured_valid, waiting_output, disable_requested;
static uint32_t sequence, awaited_sequence;
static uint64_t last_update_us, last_target_us, sent_at_us;

static RequestResult reply(const RequestContext *request, LocoCode code, int accepted=0)
{
    RequestResult r = {};
    r.request_id = request ? request->request_id : 0;
    r.accepted = accepted!=0; r.code = code;
    r.leg = LEG_NONE; r.joint = JOINT_NONE;
    return r;
}

static void finish(LocoCommand command, OperationResult result, LocoCode code)
{
    CommandProgress *p = &status.command[command];
    p->latest.result = result; p->latest.code = code;
    if (result==OP_COMPLETED) p->latest.stage = STAGE_FINISHED;
    p->last_finished = p->latest;
}

static void begin(LocoCommand command, const RequestContext *request, OperationStage stage)
{
    CommandProgress *p = &status.command[command];
    p->latest = {request->request_id,OP_IN_PROGRESS,stage,LOCO_OK};
}

static int all_channels(PwmChannelState state)
{
    for (int l=0; l<LEG_COUNT; l++) for (int j=0; j<JOINT_COUNT; j++)
        if (output_cache.channel[l][j]!=state) return 0;
    return 1;
}

static void refresh_attitude(void)
{
    AttitudeCorrectionStatus *a=&status.attitude;
    a->enabled=configured && config->attitude.enabled;
    a->active=a->enabled && status.floor_confirmed && status.state==STATE_STANDING;
    a->recovery_required=a->enabled && status.floor_confirmed && status.state==STATE_FAULT_HOLD;
    a->reference_posture=posture.valid ? posture.current : status.requested_posture;
    a->measured_roll=imu_cache.roll; a->measured_pitch=imu_cache.pitch;
    a->gyro_quality=imu_cache.gyro.quality; a->gyro_sampled_at_us=imu_cache.gyro.sampled_at_us;
    a->reference_epoch=imu_cache.reference_epoch; a->limited=false;
    for (int k=0; k<2; k++) {
        a->correction_rad[k]=attitude.correction[k]; a->p_rad[k]=attitude.p[k];
        a->d_rad[k]=attitude.d[k]; a->i_rad[k]=attitude.integral[k];
        a->limit_flags[k]=attitude.limit_flags[k];
        a->limited=a->limited || attitude.limit_flags[k]!=0;
    }
}

static void refresh_flags(void)
{
    if (!primed) status.pwm_state = PWM_UNKNOWN;
    else if (status.state==STATE_DISABLING_PWM) status.pwm_state = PWM_DISABLING;
    else if (step==PREP_WAIT_ENABLE) status.pwm_state = PWM_ENABLING;
    else if (all_channels(CHANNEL_DISABLED)) status.pwm_state = PWM_DISABLED;
    else if (all_channels(CHANNEL_ENABLED)) status.pwm_state = PWM_ENABLED;
    else status.pwm_state = PWM_PARTIAL;
    refresh_attitude();
    status.start_active = false;
    status.ready_for_start = false;
    memset(status.readiness_reason,0,sizeof(status.readiness_reason));
    status.readiness_reason[LOCO_STAGE_UNAVAILABLE] = true;
    status.readiness_reason[LOCO_INVALID_CONFIGURATION] = !configured;
    status.readiness_reason[LOCO_NOT_PREPARED] = !status.prepared;
    status.readiness_reason[LOCO_NOT_ON_FLOOR] = !status.floor_confirmed;
    status.readiness_reason[LOCO_PWM_NOT_READY] = status.pwm_state!=PWM_ENABLED;
    status.readiness_reason[LOCO_BLOCKING_FAULT] = status.state==STATE_FAULT_HOLD;
    status.readiness_reason[LOCO_POSTURE_BUSY] = status.floor_confirmed
        && status.command[CMD_SET_POSTURE].latest.result==OP_IN_PROGRESS;
    for (int l=0; l<LEG_COUNT; l++) {
        status.leg[l].valid = status.floor_confirmed;
        status.leg[l].phase = PHASE_STANCE;
        status.leg[l].lift_off = status.leg[l].touchdown = false;
    }
}

static void fault(LocoCode code, uint64_t now_us, int leg=-1, int joint=-1)
{
    ProblemStatus *p = &status.problem[code];
    memset(p,0,sizeof(*p));
    p->active = true; p->severity = SEVERITY_FAULT;
    p->response = RESPONSE_HOLDING_TARGETS; p->operator_required = true;
    if (leg>=0 && leg<LEG_COUNT) {
        p->affected_leg[leg] = true;
        if (joint>=0 && joint<JOINT_COUNT) p->affected_joint[leg][joint] = true;
    }
    status.last_fault = {true,code,now_us,*p};
    if (status.command[CMD_PREPARE].latest.result==OP_IN_PROGRESS)
        finish(CMD_PREPARE,OP_FAILED,code);
    if (status.command[CMD_DISABLE_PWM].latest.result==OP_IN_PROGRESS)
        finish(CMD_DISABLE_PWM,OP_FAILED,code);
    if (status.command[CMD_SET_POSTURE].latest.result==OP_IN_PROGRESS)
        finish(CMD_SET_POSTURE,OP_FAILED,code);
    posture_controller_hold(&posture);
    attitude_correction_hold(&attitude,now_us);
    posture_goal_pending = posture_output_pending = control_loss_pending = 0;
    if (code==LOCO_OUTPUT_ERROR) status.planned_posture_valid = false;
    status.state = STATE_FAULT_HOLD;
    step = PREP_IDLE; waiting_output = disable_requested = 0;
    refresh_flags();
}

static void imu_fault(LocoCode code, const ImuProblemDetails *details, uint64_t now_us)
{
    fault(code,now_us);
    status.problem[code].imu=*details;
    status.last_fault.details=status.problem[code];
}

static void update_feedback_warnings(uint64_t now_us)
{
    memset(&status.problem[LOCO_FEEDBACK_INVALID],0,sizeof(ProblemStatus));
    memset(&status.problem[LOCO_FEEDBACK_STALE],0,sizeof(ProblemStatus));
    if (!captured_valid || !configured) return;
    for (int l=0; l<LEG_COUNT; l++) for (int j=0; j<JOINT_COUNT; j++) {
        const AngleMeasurement *m = &feedback_cache.joint[l][j];
        LocoCode code = LOCO_OK;
        if (m->quality!=MEASUREMENT_VALID || !isfinite(m->value_rad)) code = LOCO_FEEDBACK_INVALID;
        else if (m->sampled_at_us>now_us || now_us-m->sampled_at_us>config->initial_feedback_max_age_us)
            code = LOCO_FEEDBACK_STALE;
        if (code==LOCO_OK) continue;
        ProblemStatus *p = &status.problem[code];
        p->active = true; p->severity = SEVERITY_WARNING;
        p->response = status.state==STATE_PREPARING
            || (status.state==STATE_STANDING && status.command[CMD_SET_POSTURE].latest.result==OP_IN_PROGRESS)
            ? RESPONSE_CONTINUING : RESPONSE_HOLDING_TARGETS;
        p->affected_leg[l] = p->affected_joint[l][j] = true;
    }
}

static LocoCode request_check(const RequestContext *request)
{
    if (!request) return LOCO_INVALID_ARGUMENT;
    if (!initialized) return LOCO_NOT_INITIALIZED;
    if (primed && request->now_us<last_update_us) return LOCO_TIMING_ERROR;
    return configured ? LOCO_OK : LOCO_INVALID_CONFIGURATION;
}

//Initialize records only; sensor acquisition and output initialization belong to the app.
LocoCode locomotion_initialize(const LocomotionConfig *settings, uint32_t boot_id)
{
    if (initialized) return LOCO_NOT_ALLOWED;
    initialized = 1; config = settings;
    memset(&status,0,sizeof(status));
    status.boot_id = boot_id; status.gait = GAIT_CRAWL; status.state = STATE_DISABLED;
    configured = config && config->geometry && config->geometry->body_frame_verified && config->servos
        && config->servos->pwm_calibration_frequency_hz==50
        && config->control_period_us>0 && config->max_update_gap_us>=config->control_period_us
        && config->initial_feedback_max_age_us>0
        && isfinite(config->max_joint_speed_rad_s) && config->max_joint_speed_rad_s>0
        && isfinite(config->preparation_min_duration_s) && config->preparation_min_duration_s>0
        && isfinite(config->posture_height_speed_m_s) && config->posture_height_speed_m_s>0
        && isfinite(config->posture_angle_speed_rad_s) && config->posture_angle_speed_rad_s>0
        && isfinite(config->posture_min_duration_s) && config->posture_min_duration_s>0
        && attitude_correction_settings_valid(&config->attitude);
    if (configured) {
        status.requested_posture = config->initial_posture;
        for (int l=0; l<LEG_COUNT; l++) {
            if (!config->geometry->leg[l].verified) configured = 0;
            for (int k=0; k<2; k++) if (!isfinite(config->nominal_foot_xy_m[l][k])) configured = 0;
        }
    }
    refresh_flags();
    return configured ? LOCO_OK : LOCO_INVALID_CONFIGURATION;
}

//A fresh posture may recover link/IMU holds, never another active fault.
static int can_recover_posture(void)
{
    if (status.state!=STATE_FAULT_HOLD || !status.floor_confirmed || !status.prepared
        || !status.planned_posture_valid) return 0;
    if (!status.problem[LOCO_CONTROL_LINK_LOST].active && !status.problem[LOCO_IMU_INVALID].active
        && !status.problem[LOCO_IMU_STALE].active) return 0;
    for (int c=0; c<LOCO_CODE_COUNT; c++)
        if (c!=LOCO_CONTROL_LINK_LOST && c!=LOCO_IMU_INVALID && c!=LOCO_IMU_STALE && status.problem[c].active && status.problem[c].severity==SEVERITY_FAULT) return 0;
    return all_channels(CHANNEL_ENABLED) && output_cache.progress!=OUTPUT_FAILED
        && output_cache.progress!=OUTPUT_CANCELLED;
}

RequestResult locomotion_set_posture(const RequestContext *request, const PostureCommand *goal)
{
    LocoCode code = request_check(request);
    if (code!=LOCO_OK) return reply(request,code);
    int recover = can_recover_posture();
    RequestResult r;
    if (status.state==STATE_DISABLED) {
        JointAngles q;
        r = standing_calculate_targets(config,goal,&q);
    } else {
        if ((!recover && status.state!=STATE_STANDING) || status.start_active
            || !status.floor_confirmed || !status.prepared) return reply(request,LOCO_NOT_ALLOWED);
        if (!status.planned_posture_valid || !all_channels(CHANNEL_ENABLED)
            || output_cache.progress==OUTPUT_FAILED || output_cache.progress==OUTPUT_CANCELLED)
            return reply(request,LOCO_PWM_NOT_READY);
        if (config->attitude.enabled) {
            ImuProblemDetails details;
            const uint32_t *epoch=(!recover && attitude.epoch_known) ? &attitude.reference_epoch : NULL;
            code=attitude_correction_check(&config->attitude,&imu_cache,request->now_us,epoch,&details);
            if (code!=LOCO_OK) return reply(request,code);
        }
        PostureController checked = posture;
        r = posture_controller_set_target(&checked,config,goal,request->now_us);
    }
    r.request_id = request->request_id;
    if (!r.accepted) return r;
    if (status.command[CMD_SET_POSTURE].latest.result==OP_IN_PROGRESS)
        finish(CMD_SET_POSTURE,OP_SUPERSEDED,LOCO_OK);
    status.requested_posture = *goal;
    if (status.state==STATE_DISABLED) {
        begin(CMD_SET_POSTURE,request,STAGE_STORED);
        finish(CMD_SET_POSTURE,OP_COMPLETED,LOCO_OK);
    } else {
        if (recover) {
            memset(&status.problem[LOCO_CONTROL_LINK_LOST],0,sizeof(ProblemStatus));
            memset(&status.problem[LOCO_IMU_INVALID],0,sizeof(ProblemStatus));
            memset(&status.problem[LOCO_IMU_STALE],0,sizeof(ProblemStatus));
            attitude_correction_hold(&attitude,request->now_us);
            attitude.reference_epoch=imu_cache.reference_epoch; attitude.epoch_known=1;
        }
        status.state = STATE_STANDING;
        begin(CMD_SET_POSTURE,request,STAGE_ADJUSTING_POSTURE);
        //Replan after any earlier batch is acknowledged, from its actual planned reference.
        posture_goal_pending = 1;
    }
    refresh_flags();
    return r;
}

//Capture each initial mathematical angle once; do not assume common leg height.
RequestResult locomotion_prepare(const RequestContext *request)
{
    LocoCode code = request_check(request);
    if (code!=LOCO_OK) return reply(request,code);
    if (status.state!=STATE_DISABLED) return reply(request,LOCO_NOT_ALLOWED);
    if (!primed || status.pwm_state!=PWM_DISABLED || output_cache.progress==OUTPUT_IN_PROGRESS)
        return reply(request,LOCO_PWM_NOT_READY);
    JointAngles q_s, q_g;
    for (int l=0; l<LEG_COUNT; l++) for (int j=0; j<JOINT_COUNT; j++) {
        const AngleMeasurement *m = &feedback_cache.joint[l][j];
        if (m->quality!=MEASUREMENT_VALID || !isfinite(m->value_rad)) code = LOCO_FEEDBACK_INVALID;
        else if (m->sampled_at_us>request->now_us || request->now_us-m->sampled_at_us>config->initial_feedback_max_age_us)
            code = LOCO_FEEDBACK_STALE;
        if (code!=LOCO_OK) {
            RequestResult r = reply(request,code); r.leg = (LegId)l; r.joint = (JointId)j; return r;
        }
        q_s.q_rad[l][j] = m->value_rad;
    }
    RequestResult r = standing_check_targets(config,&q_s);
    if (r.accepted) r = standing_calculate_targets(config,&status.requested_posture,&q_g);
    r.request_id = request->request_id;
    if (!r.accepted) return r;
    captured = q_s; destination = q_g; captured_valid = 1;
    memset(&posture,0,sizeof(posture));
    attitude_correction_initialize(&attitude,request->now_us);
    step = PREP_ENABLE; waiting_output = 0;
    status.prepared = status.floor_confirmed = false; status.state = STATE_PREPARING;
    status.planned_posture_valid = false;
    begin(CMD_PREPARE,request,STAGE_INITIAL_HOLD);
    refresh_flags();
    return r;
}

RequestResult locomotion_confirm_on_floor(const RequestContext *request)
{
    LocoCode code = request_check(request);
    if (code!=LOCO_OK) return reply(request,code);
    if (status.state!=STATE_WAITING_FOR_FLOOR || !status.prepared || status.pwm_state!=PWM_ENABLED)
        return reply(request,LOCO_NOT_ALLOWED);
    RequestResult r = posture_controller_initialize(&posture,config,&status.requested_posture,request->now_us);
    r.request_id = request->request_id;
    if (!r.accepted) return r;
    status.floor_confirmed = true; status.state = STATE_STANDING;
    begin(CMD_CONFIRM_ON_FLOOR,request,STAGE_FINISHED);
    finish(CMD_CONFIRM_ON_FLOOR,OP_COMPLETED,LOCO_OK);
    attitude_correction_initialize(&attitude,request->now_us); last_target_us=request->now_us;
    if (config->attitude.enabled) {
        ImuProblemDetails details;
        code=attitude_correction_check(&config->attitude,&imu_cache,request->now_us,NULL,&details);
        if (code!=LOCO_OK) imu_fault(code,&details,request->now_us);
        else { attitude.reference_epoch=imu_cache.reference_epoch; attitude.epoch_known=1; }
    }
    refresh_flags();
    return reply(request,LOCO_OK,1);
}

//Explicit shutdown remains available even if configuration or preparation failed.
RequestResult locomotion_disable_pwm(const RequestContext *request)
{
    if (!request) return reply(request,LOCO_INVALID_ARGUMENT);
    if (!initialized) return reply(request,LOCO_NOT_INITIALIZED);
    if (status.state==STATE_DISABLED && status.pwm_state==PWM_DISABLED)
        return reply(request,LOCO_ALREADY_DISABLED,1);
    if (status.state==STATE_DISABLING_PWM) return reply(request,LOCO_NOT_ALLOWED);
    if (status.command[CMD_PREPARE].latest.result==OP_IN_PROGRESS)
        finish(CMD_PREPARE,OP_INTERRUPTED,LOCO_OK);
    if (status.command[CMD_SET_POSTURE].latest.result==OP_IN_PROGRESS)
        finish(CMD_SET_POSTURE,OP_INTERRUPTED,LOCO_OK);
    posture_controller_hold(&posture);
    attitude_correction_hold(&attitude,request->now_us);
    posture_goal_pending = posture_output_pending = control_loss_pending = 0;
    step = PREP_IDLE; waiting_output = 0; disable_requested = 1;
    status.prepared = status.floor_confirmed = false; status.state = STATE_DISABLING_PWM;
    status.planned_posture_valid = false;
    begin(CMD_DISABLE_PWM,request,STAGE_DISABLING_PWM);
    refresh_flags();
    return reply(request,LOCO_OK,1);
}

RequestResult locomotion_select_gait(const RequestContext *request, Gait gait)
{
    LocoCode code = request_check(request);
    if (code!=LOCO_OK) return reply(request,code);
    return reply(request,gait==GAIT_CRAWL ? LOCO_STAGE_UNAVAILABLE : LOCO_UNSUPPORTED_GAIT);
}
RequestResult locomotion_set_motion(const RequestContext *request, const MotionCommand *motion)
{
    LocoCode code = request_check(request);
    if (code!=LOCO_OK) return reply(request,code);
    if (!motion || !isfinite(motion->forward_m_s) || !isfinite(motion->yaw_rate_rad_s))
        return reply(request,LOCO_INVALID_ARGUMENT);
    return reply(request,LOCO_STAGE_UNAVAILABLE);
}
RequestResult locomotion_start(const RequestContext *request)
{
    LocoCode code = request_check(request);
    return reply(request,code==LOCO_OK ? LOCO_STAGE_UNAVAILABLE : code);
}
RequestResult locomotion_stop(const RequestContext *request)
{
    LocoCode code = request_check(request);
    if (code!=LOCO_OK) return reply(request,code);
    if (!status.floor_confirmed) return reply(request,LOCO_NOT_ON_FLOOR);
    if (status.state!=STATE_STANDING) return reply(request,LOCO_NOT_ALLOWED);
    begin(CMD_STOP,request,STAGE_FINISHED); finish(CMD_STOP,OP_COMPLETED,LOCO_ALREADY_STOPPED);
    return reply(request,LOCO_ALREADY_STOPPED,1);
}

void locomotion_notify_control_loss(uint64_t now_us)
{
    if (initialized && status.state==STATE_PREPARING) fault(LOCO_CONTROL_LINK_LOST,now_us);
    else if (initialized && status.state==STATE_STANDING
             && (config->attitude.enabled || status.command[CMD_SET_POSTURE].latest.result==OP_IN_PROGRESS))
        control_loss_pending = 1; //First account for any batch already applied by ServoOutput.
}

static void issue(OutputAction action, const JointAngles *targets, uint64_t now_us,
                  ServoOutputInstruction *out)
{
    out->action = action; out->instruction_seq = ++sequence;
    if (targets) out->targets = *targets;
    for (int l=0; l<LEG_COUNT; l++) for (int j=0; j<JOINT_COUNT; j++) out->selected[l][j] = 1;
    waiting_output = 1; awaited_sequence = sequence; sent_at_us = now_us;
}

//Slow the entire reference/correction step, then validate one complete joint batch.
static RequestResult grounded_candidate(uint64_t now_us, JointAngles *out)
{
    double dt=(now_us-posture.updated_at_us)*1e-6, scale=1;
    RequestResult r={}; r.code=LOCO_TIMING_ERROR; r.leg=LEG_NONE; r.joint=JOINT_NONE;
    if (now_us<=posture.updated_at_us || now_us-posture.updated_at_us>config->max_update_gap_us) return r;
    for (int n=0; n<12; n++,scale*=0.5) {
        posture_candidate=posture; attitude_candidate=attitude;
        JointAngles q;
        r=posture_controller_sample(&posture_candidate,config,now_us,scale,&q);
        if (r.code==LOCO_RATE_LIMIT) continue;
        if (!r.accepted) return r;
        corrected_candidate=posture_candidate.current;
        if (config->attitude.enabled) {
            attitude_correction_update(&attitude_candidate,&config->attitude,&posture_candidate.current,
                posture_candidate.velocity,&imu_cache,now_us,scale,&corrected_candidate);
            r=standing_calculate_targets_at_feet(config,&corrected_candidate,posture.foot_bottom_W_m,&q);
            if (!r.accepted) return r;
        }
        int rate_ok=1;
        for (int l=0; l<LEG_COUNT; l++) for (int j=0; j<JOINT_COUNT; j++) {
            if (!output_cache.commanded[l][j].available || !isfinite(output_cache.commanded[l][j].q_rad)) {
                r.accepted=false; r.code=LOCO_OUTPUT_ERROR; return r;
            }
            double dq=q.q_rad[l][j]-output_cache.commanded[l][j].q_rad;
            if (fabs(dq)>config->max_joint_speed_rad_s*dt+1e-12) rate_ok=0;
        }
        if (rate_ok) { *out=q; return r; }
    }
    r.accepted=false; r.code=LOCO_RATE_LIMIT; return r;
}

//Advance at most one target batch. Getters and requests never advance this clock.
void locomotion_update(uint64_t now_us, const JointFeedbackSnapshot *feedback,
                       const ImuSnapshot *imu, const ServoOutputReport *output_report,
                       ServoOutputInstruction *out_instruction)
{
    if (!out_instruction) return;
    memset(out_instruction,0,sizeof(*out_instruction));
    if (!initialized || !feedback || !output_report) return;
    feedback_cache = *feedback; output_cache = *output_report;
    if (imu) imu_cache=*imu; else memset(&imu_cache,0,sizeof(imu_cache));
    int bad_gap = configured && primed && (now_us<last_update_us || now_us-last_update_us>config->max_update_gap_us);
    last_update_us = now_us; primed = 1;
    status.timestamp_us = now_us; status.update_seq++;
    //An applied batch remains our reference even if loss/timing now interrupts the curve.
    if (posture_output_pending && output_cache.instruction_seq==awaited_sequence
        && output_cache.progress==OUTPUT_COMPLETED && all_channels(CHANNEL_ENABLED)) {
        posture = posture_candidate; attitude=attitude_candidate; posture_output_pending = waiting_output = 0;
        status.planned_posture = corrected_candidate; status.planned_posture_valid = true;
        if (!posture.active && !posture_goal_pending && !control_loss_pending && !bad_gap
            && status.command[CMD_SET_POSTURE].latest.result==OP_IN_PROGRESS)
            finish(CMD_SET_POSTURE,OP_COMPLETED,LOCO_OK);
    }
    refresh_flags(); update_feedback_warnings(now_us);
    if ((status.state==STATE_WAITING_FOR_FLOOR || status.state==STATE_STANDING
         || (status.state==STATE_FAULT_HOLD && status.floor_confirmed && status.planned_posture_valid))
        && (!all_channels(CHANNEL_ENABLED) || output_cache.progress==OUTPUT_FAILED))
        fault(LOCO_OUTPUT_ERROR,now_us,output_cache.result.leg,output_cache.result.joint);
    if (configured && bad_gap && (status.state==STATE_PREPARING
        || (status.state==STATE_STANDING && (config->attitude.enabled
            || status.command[CMD_SET_POSTURE].latest.result==OP_IN_PROGRESS))))
        fault(LOCO_TIMING_ERROR,now_us);
    if (control_loss_pending) fault(LOCO_CONTROL_LINK_LOST,now_us);
    if (configured && config->attitude.enabled && status.state==STATE_STANDING && status.floor_confirmed) {
        ImuProblemDetails details;
        const uint32_t *epoch=attitude.epoch_known ? &attitude.reference_epoch : NULL;
        LocoCode code=attitude_correction_check(&config->attitude,&imu_cache,now_us,epoch,&details);
        if (code!=LOCO_OK) imu_fault(code,&details,now_us);
    }
    if (disable_requested) {
        disable_requested = 0;
        issue(OUTPUT_DISABLE_PWM,NULL,now_us,out_instruction);
        return;
    }
    if (waiting_output) {
        if (output_cache.instruction_seq==awaited_sequence && output_cache.progress==OUTPUT_COMPLETED) {
            waiting_output = 0;
            if (status.state==STATE_DISABLING_PWM) {
                if (!all_channels(CHANNEL_DISABLED)) { fault(LOCO_OUTPUT_ERROR,now_us); return; }
                finish(CMD_DISABLE_PWM,OP_COMPLETED,LOCO_OK);
                memset(status.problem,0,sizeof(status.problem));
                captured_valid = 0; status.state = STATE_DISABLED; refresh_flags(); return;
            }
            if (!all_channels(CHANNEL_ENABLED)) { fault(LOCO_OUTPUT_ERROR,now_us); return; }
            if (step==PREP_WAIT_ENABLE) {
                standing_begin(config,&captured,&destination,now_us,&transition);
                step = PREP_RAMP; last_target_us = now_us;
                status.command[CMD_PREPARE].latest.stage = STAGE_MOVING_TO_STAND;
                refresh_flags(); return;
            }
            if (step==PREP_WAIT_FINAL) {
                step = PREP_IDLE; status.prepared = true; status.state = STATE_WAITING_FOR_FLOOR;
                status.planned_posture = status.requested_posture; status.planned_posture_valid = true;
                finish(CMD_PREPARE,OP_COMPLETED,LOCO_OK); refresh_flags(); return;
            }
        } else if (output_cache.instruction_seq==awaited_sequence
                   && (output_cache.progress==OUTPUT_FAILED || output_cache.progress==OUTPUT_CANCELLED)) {
            fault(LOCO_OUTPUT_ERROR,now_us,output_cache.result.leg,output_cache.result.joint); return;
        } else {
            if (configured && (now_us<sent_at_us || now_us-sent_at_us>config->max_update_gap_us))
                fault(LOCO_OUTPUT_ERROR,now_us);
            return;
        }
    }
    if (status.state==STATE_STANDING && status.floor_confirmed) {
        if (posture_goal_pending) {
            RequestResult r = posture_controller_set_target(&posture,config,&status.requested_posture,now_us);
            if (!r.accepted) { fault(r.code,now_us,r.leg,r.joint); return; }
            posture_goal_pending = 0; last_target_us = now_us;
            attitude_correction_hold(&attitude,now_us);
            if (!posture.active) finish(CMD_SET_POSTURE,OP_COMPLETED,LOCO_OK);
            refresh_flags(); return;
        }
        if ((!posture.active && !config->attitude.enabled) || now_us-last_target_us<config->control_period_us) return;
        JointAngles q;
        RequestResult r = grounded_candidate(now_us,&q);
        if (!r.accepted) { fault(r.code,now_us,r.leg,r.joint); return; }
        issue(OUTPUT_SET_TARGETS,&q,now_us,out_instruction);
        posture_output_pending = 1; last_target_us = now_us;
        return;
    }
    if (status.state!=STATE_PREPARING) return;
    if (step==PREP_ENABLE) {
        issue(OUTPUT_ENABLE_HOLD,&captured,now_us,out_instruction);
        step = PREP_WAIT_ENABLE; refresh_flags(); return;
    }
    if (step!=PREP_RAMP || now_us-last_target_us<config->control_period_us) return;
    JointAngles target;
    int finished = standing_update(&transition,now_us,&target);
    RequestResult checked = standing_check_targets(config,&target);
    if (!checked.accepted) { fault(checked.code,now_us,checked.leg,checked.joint); return; }
    issue(OUTPUT_SET_TARGETS,&target,now_us,out_instruction);
    last_target_us = now_us;
    if (finished) step = PREP_WAIT_FINAL;
}

//Return a copy; this does not read sensors, progress preparation or clear faults.
void locomotion_get_status(LocomotionStatus *out_status) { if (out_status) *out_status = status; }
