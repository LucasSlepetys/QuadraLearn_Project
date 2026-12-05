/** One authoritative location for physical connections and acquisition settings.
 * Feedback settings are declared here and filled in hardware_settings.cpp.
 * Diagram: FB21. Other hardware services remain for their own implementation.
 */
#ifndef QUADRALEARN_HARDWARE_SETTINGS_H
#define QUADRALEARN_HARDWARE_SETTINGS_H
#include "servo_feedback.h"

#ifdef __cplusplus
extern "C" {
#endif
extern const FeedbackSettings ROBOT_FEEDBACK_SETTINGS;

/** Servo output pins only; declaring them does not configure or enable PWM. */
extern const int ROBOT_SERVO_PWM_GPIO[LEG_COUNT][JOINT_COUNT];
#ifdef __cplusplus
}
#endif
#endif
