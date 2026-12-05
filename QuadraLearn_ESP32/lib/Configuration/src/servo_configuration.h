/**
 * One owner for installed servo assignments and measured calibration tables.
 * Feedback and future output conversion share this configuration read-only.
 * Diagram: Feedback FB22. New CAD mapping and command limits remain to add.
 */
#ifndef QUADRALEARN_SERVO_CONFIGURATION_H
#define QUADRALEARN_SERVO_CONFIGURATION_H

#include "robot_types.h"
#include "servo_calibration.h"
#include "joint_mapping.h"

typedef struct {
    const char *servo_id;                /**< NULL until the installed ID is verified. */
    ServoCalibration feedback;          /**< Shared a/V/duty table; Feedback ignores duty. NULL means missing. */
    JointMapping mapping;               /**< Unconfigured until the CAD formula exists. */
} ServoJointConfiguration;

typedef struct {
    ServoJointConfiguration joint[LEG_COUNT][JOINT_COUNT]; /**< FL/FR/RL/RR; roll/pitch/knee. */
    unsigned int pwm_calibration_frequency_hz; /**< Frequency used for table duties; 0 unknown. */
} ServoConfiguration;

/** Clearance inward from each labelled physical stop, in servo-angle degrees.
 * HOME/OTHER are capture labels, not necessarily the numerical minimum/maximum.
 * These margins will be applied to measured endpoints by the command-limit path.
 * They do not clamp feedback readings or establish the endpoints themselves.
 */
typedef struct {
    double home_deg;  /**< Distance inward from captured HOME. */
    double other_deg; /**< Distance inward from captured OTHER. */
} ServoJointClearance;

#ifdef __cplusplus
extern "C" {
#endif
extern const ServoConfiguration ROBOT_SERVO_CONFIGURATION;
extern const ServoJointClearance ROBOT_JOINT_CLEARANCES[LEG_COUNT][JOINT_COUNT];
#ifdef __cplusplus
}
#endif
#endif
