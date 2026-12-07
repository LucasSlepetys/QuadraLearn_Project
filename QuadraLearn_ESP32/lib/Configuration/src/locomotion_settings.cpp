/*
 * One editable place for supported preparation and grounded posture settings.
 * The footprint uses each measured hip origin; no CAD dimensions are copied.
 * Grounded IMU correction adds a bounded tilt; walking comes later.
 */
#include "locomotion_settings.h"
#include <string.h>

//Foot x/y displacement from its own hip roll [m]: FL, FR, RL, RR.
static const double FOOT_OFFSET_M[LEG_COUNT][2] = {
    {-0.035, 0.020}, {-0.035, -0.020},
    {-0.035, 0.020}, {-0.035, -0.020}
};
//Initial chassis-origin height above the planned floor [m], about 150 mm at the hips.
static const double INITIAL_BODY_HEIGHT_M = 0.1608;
//Initial body attitude [degrees]; PC requests may replace this before preparation.
static const double INITIAL_ROLL_DEG = 0.0, INITIAL_PITCH_DEG = 0.0;
//Peak commanded joint speed [degrees/s]; the smooth ramp starts and ends at rest.
static const double MAX_JOINT_SPEED_DEG_S = 40.0;
//Even a short movement takes at least this long [s].
static const double PREPARATION_MIN_DURATION_S = 3.0;
//Maximum grounded height-change speed [m/s].
static const double POSTURE_HEIGHT_SPEED_M_S = 0.015;
//Maximum grounded roll/pitch speed [degrees/s].
static const double POSTURE_ANGLE_SPEED_DEG_S = 10.0;
//Minimum nonzero grounded posture transition [s]; rate limits can extend it.
static const double POSTURE_MIN_DURATION_S = 1.0;
//Initial feedback may be at most this old; later feedback is warning-only.
static const uint64_t INITIAL_FEEDBACK_MAX_AGE_US = 250000;
//New targets at most every 20 ms; a longer-than-100-ms control gap interrupts preparation.
static const uint64_t CONTROL_PERIOD_US = 20000, MAX_UPDATE_GAP_US = 100000;

//Grounded correction only; false keeps the planned posture open-loop.
static const bool ATTITUDE_ENABLED = true;
//P: extra tilt per measured angle error; order is roll, pitch.
static const double ATTITUDE_KP[2] = {0.2, 0.2};
//D [s]: damp angular motion relative to the moving reference.
static const double ATTITUDE_KD_S[2] = {0.0, 0.0};
//I [1/s]: persistent-error correction; zero also disables accumulation.
static const double ATTITUDE_KI_PER_S[2] = {0.5, 0.5};
//Maximum extra tilt [degrees]; reaching this bound reports LIMITED.
static const double ATTITUDE_MAX_CORRECTION_DEG[2] = {8.0, 8.0};
//Maximum change in extra tilt [degrees/s]; the combined joint cap still applies.
static const double ATTITUDE_MAX_RATE_DEG_S[2] = {10.0, 10.0};
//Maximum I contribution [degrees], only used if Ki is later made nonzero.
static const double ATTITUDE_MAX_INTEGRAL_DEG[2] = {8.0, 8.0};
//Older roll, pitch or gyro pauses the whole adjustment; Apply explicitly recovers.
static const uint64_t ATTITUDE_MAX_IMU_AGE_US = 150000;

void locomotion_settings_prepare(LocomotionConfig *out, const ServoConfiguration *servos)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->geometry = &ROBOT_GEOMETRY;
    out->servos = servos;
    for (int l=0; l<LEG_COUNT; l++) for (int k=0; k<2; k++) {
        double h = ROBOT_GEOMETRY.leg[l].hip_position_B_m[k];
        double d = FOOT_OFFSET_M[l][k];
        out->nominal_foot_xy_m[l][k] = h + d;
    }
    const double r = 3.14159265358979323846 / 180.0;
    out->initial_posture = {INITIAL_BODY_HEIGHT_M, INITIAL_ROLL_DEG*r, INITIAL_PITCH_DEG*r};
    out->initial_feedback_max_age_us = INITIAL_FEEDBACK_MAX_AGE_US;
    out->control_period_us = CONTROL_PERIOD_US;
    out->max_update_gap_us = MAX_UPDATE_GAP_US;
    out->max_joint_speed_rad_s = MAX_JOINT_SPEED_DEG_S*r;
    out->preparation_min_duration_s = PREPARATION_MIN_DURATION_S;
    out->posture_height_speed_m_s = POSTURE_HEIGHT_SPEED_M_S;
    out->posture_angle_speed_rad_s = POSTURE_ANGLE_SPEED_DEG_S*r;
    out->posture_min_duration_s = POSTURE_MIN_DURATION_S;
    out->attitude.enabled = ATTITUDE_ENABLED;
    out->attitude.max_imu_age_us = ATTITUDE_MAX_IMU_AGE_US;
    for (int k=0; k<2; k++) {
        out->attitude.kp[k] = ATTITUDE_KP[k];
        out->attitude.kd_s[k] = ATTITUDE_KD_S[k];
        out->attitude.ki_per_s[k] = ATTITUDE_KI_PER_S[k];
        out->attitude.max_correction_rad[k] = ATTITUDE_MAX_CORRECTION_DEG[k]*r;
        out->attitude.max_rate_rad_s[k] = ATTITUDE_MAX_RATE_DEG_S[k]*r;
        out->attitude.max_integral_rad[k] = ATTITUDE_MAX_INTEGRAL_DEG[k]*r;
    }
}
