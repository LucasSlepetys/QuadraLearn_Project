/** Shared preparation settings; edit robot defaults in locomotion_settings.cpp.
 * Geometry and servo calibration keep their existing owners. Diagram: 18C.
 */
#ifndef QUADRALEARN_LOCOMOTION_SETTINGS_H
#define QUADRALEARN_LOCOMOTION_SETTINGS_H

#include "robot_geometry.h"
#include "servo_configuration.h"
#include "locomotion_types.h"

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
