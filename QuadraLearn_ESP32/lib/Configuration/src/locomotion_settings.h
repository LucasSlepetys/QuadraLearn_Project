/** Shared preparation settings; edit robot defaults in locomotion_settings.cpp.
 * Geometry and servo calibration keep their existing owners. Diagram: 18C.
 */
#ifndef QUADRALEARN_LOCOMOTION_SETTINGS_H
#define QUADRALEARN_LOCOMOTION_SETTINGS_H

#include "robot_geometry.h"
#include "servo_configuration.h"
#include "locomotion_types.h"

/** Roll/pitch correction limits; angles/rates use radians internally. Diagram: 20D. */
typedef struct {
    bool enabled; /**< Off only for explicit open-loop comparisons. */
    double kp[2], kd_s[2], ki_per_s[2]; /**< Roll, pitch; I starts at zero. */
    double max_correction_rad[2], max_rate_rad_s[2], max_integral_rad[2];
    uint64_t max_imu_age_us; /**< Each required orientation/gyro measurement. */
} AttitudeCorrectionSettings;

/** Shared support/foot-path defaults, also used by the single-leg trial. */
typedef struct {
    double margin_m; /**< Required predicted distance inward from every support edge. */
    double trim_forward_m[LEG_COUNT], trim_left_m[LEG_COUNT]; /**< Per-leg body shift trim. */
    double maximum_shift_m, shift_speed_m_s;
    double swing_lift_m, step_forward_m, foot_speed_m_s;
    double com_allowance_m; /**< Additional horizontal allowance for the CoM estimate. */
    double correction_reserve_rad; /**< Preview around the held correction, not a new PID cap. */
} SupportShiftSettings;

/** Keep this record and its referenced configuration alive while Locomotion runs. */
typedef struct LocomotionConfig {
    const RobotGeometry *geometry;
    const ServoConfiguration *servos;
    double nominal_foot_xy_m[LEG_COUNT][2]; /**< Foot bottoms in the initial ground frame W. */
    PostureCommand initial_posture; /**< Chassis-origin height, roll and pitch. */
    uint64_t initial_feedback_max_age_us;
    uint64_t control_period_us;
    uint64_t max_update_gap_us;
    double max_joint_speed_rad_s; /**< Shared commanded cap for preparation and posture. */
    double preparation_min_duration_s;
    double posture_height_speed_m_s;
    double posture_angle_speed_rad_s;
    double posture_min_duration_s;
    AttitudeCorrectionSettings attitude; /**< Grounded correction; no new sensor service. */
    SupportShiftSettings support; /**< Shared shift and foot-path defaults. */
} LocomotionConfig;

#ifdef __cplusplus
extern "C" {
#endif
/** Resolve the chosen footprint from shared hip geometry; no hardware or movement. */
void locomotion_settings_prepare(LocomotionConfig *out, const ServoConfiguration *servos);
#ifdef __cplusplus
}
#endif

#endif
