/**
 * @file servo_feedback.h
 * @brief Public measurements from the separate joint-feedback service.
 * That service will acquire feedback and use shared calibration/mapping helpers.
 * This stage defines its snapshot only; acquisition/getter functions remain to design.
 * Diagram: tab 02 D06/D08; tab 06 I02/I04.
 */
#ifndef QUADRALEARN_SERVO_FEEDBACK_H
#define QUADRALEARN_SERVO_FEEDBACK_H

#include "robot_types.h"

/**
 * @brief Latest mathematical joint-angle samples for all four legs.
 * The feedback service produces this record; locomotion and other modules read it.
 * Each joint has its own sample time and quality; the samples need not be simultaneous.
 * Consumers decide whether the quality/age is sufficient for their own operation.
 * Diagram: I02. Angles: alpha, theta_1, relative theta_2 [rad].
 */
typedef struct {
    AngleMeasurement joint[LEG_COUNT][JOINT_COUNT]; /**< Indexed by LegId, then JointId. */
} JointFeedbackSnapshot;

/* ADC pins, sampling and averaging settings will have one owner in Configuration.
 * No acquisition, blocking reads or locomotion-specific validity rules are defined here.
 */

#endif
