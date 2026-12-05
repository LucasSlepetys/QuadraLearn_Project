/**
 * One owner for installed servo assignments and measured calibration tables.
 * Feedback and future output conversion share this configuration read-only.
 * Startup combines these tables with saved endpoints and CAD references.
 * Diagram: Feedback FB22 and JointMapping tab 12.
 */
#ifndef QUADRALEARN_SERVO_CONFIGURATION_H
#define QUADRALEARN_SERVO_CONFIGURATION_H

#include "robot_types.h"
#include "servo_calibration.h"
#include "joint_mapping.h"

/** Derived command interval, after the configured HOME/OTHER clearances.
 * Read-only for consumers; unavailable limits never mean an unrestricted joint.
 * Feedback does not clamp its measured angle to this interval.
 */
typedef struct {
    int available;
    double servo_min_deg;
    double servo_max_deg;
    double joint_min_rad;
    double joint_max_rad;
} ServoJointLimits;

typedef struct {
    const char *servo_id;                /**< NULL until the installed ID is verified. */
    ServoCalibration feedback;          /**< Shared a/V/duty table; Feedback ignores duty. NULL means missing. */
    JointMapping mapping;               /**< Derived once from endpoints + CAD, not hand-entered. */
    ServoJointLimits limits;            /**< Separate from mapping availability. */
} ServoJointConfiguration;

typedef struct {
    ServoJointConfiguration joint[LEG_COUNT][JOINT_COUNT]; /**< FL/FR/RL/RR; roll/pitch/knee. */
    unsigned int pwm_calibration_frequency_hz; /**< Frequency used for table duties; 0 unknown. */
} ServoConfiguration;

/** Clearance inward from each labelled physical stop, in servo-angle degrees.
 * HOME/OTHER are capture labels, not necessarily the numerical minimum/maximum.
 * Startup applies these margins to the measured endpoints for future commands.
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

/** Build the application's installed configuration once at startup (no hardware).
 * Uses ROBOT_SERVO_CONFIGURATION, ROBOT_INSTALLED_ENDPOINTS, ROBOT_GEOMETRY and
 * ROBOT_JOINT_CLEARANCES. Returns the number of available mappings; NULL returns 0.
 * Missing/mismatched data leave that mapping unavailable; V/a can still be read.
 * Bad clearances leave only command limits unavailable. Keep *out alive and
 * unchanged while Feedback uses it; rerun at next startup after recapturing.
 */
unsigned int servo_configuration_prepare(ServoConfiguration *out);
#ifdef __cplusplus
}
#endif
#endif
