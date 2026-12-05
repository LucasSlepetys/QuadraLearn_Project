/**
 * @file servo_output.h
 * @brief Instructions and reports exchanged with the servo-output service.
 * That service will convert mathematical angles to calibrated pulses and manage PWM.
 * It shares calibration/mapping data with Feedback; it does not own walking rules.
 * Records only for now: no PWM driver or service functions are implemented.
 * Diagram: tab 02 D05/D08; tab 06 O01-O06.
 */
#ifndef QUADRALEARN_SERVO_OUTPUT_H
#define QUADRALEARN_SERVO_OUTPUT_H

#include "robot_types.h"

/** @brief Requested output action. Only hold/target actions use the angle array. */
typedef enum {
    OUTPUT_NO_CHANGE,    /**< Preserve existing outputs; this does not disable PWM. */
    OUTPUT_ENABLE_HOLD,  /**< Enable holding at the captured starting angles. */
    OUTPUT_SET_TARGETS,  /**< Apply new approved mathematical angle targets. */
    OUTPUT_DISABLE_PWM   /**< Progress the explicit controlled signal shutdown. */
} OutputAction;

/**
 * @brief One instruction produced by locomotion and passed to ServoOutput.
 * The application passes the instruction on; it does not calculate new targets.
 * instruction_seq associates a requested action with its later output report.
 * Diagram: O01-O02; application handoff A05-A06.
 */
typedef struct {
    uint32_t instruction_seq; /**< Identity of the instruction being reported. */
    OutputAction action;     /**< Preserve, hold, set targets or disable. */
    JointAngles targets;     /**< Mathematical radians; used only for hold/set targets. */
} ServoOutputInstruction;

/** @brief Output-service progress, not measured joint motion. */
typedef enum {
    OUTPUT_IDLE,        /**< No action is being progressed. */
    OUTPUT_IN_PROGRESS, /**< The output action has not finished. */
    OUTPUT_COMPLETED,   /**< The output action was applied. */
    OUTPUT_FAILED       /**< The action could not be completed. */
} OutputProgress;

/** @brief Reported PWM signal state of one joint channel. */
typedef enum {
    CHANNEL_UNKNOWN,  /**< Not yet confirmed; do not treat as disabled. */
    CHANNEL_DISABLED, /**< PWM signal generation is disabled. */
    CHANNEL_ENABLED   /**< PWM signal generation is enabled. */
} PwmChannelState;

/** @brief Output-layer issue for one joint; locomotion decides the overall response. */
typedef enum {
    OUTPUT_ISSUE_NONE,        /**< No output issue reported for this channel. */
    OUTPUT_ISSUE_CALIBRATION, /**< Calibration/mapping prevented output conversion. */
    OUTPUT_ISSUE_PWM          /**< The PWM service reported an output failure. */
} OutputIssue;

/**
 * @brief Output acknowledgement and all twelve channel states/issues.
 * Match instruction_seq with the pending action before declaring completion.
 * Shutdown needs all channels confirmed disabled; unknown/failed is not success.
 * Applied PWM does not prove a joint reached its target. Disabled PWM does not
 * establish that servo electrical power was removed. Diagram: O03-O06.
 */
typedef struct {
    uint32_t instruction_seq; /**< Instruction to which progress refers. */
    OutputProgress progress; /**< Progress of the output action. */
    PwmChannelState channel[LEG_COUNT][JOINT_COUNT]; /**< Confirmed per-channel state. */
    OutputIssue issue[LEG_COUNT][JOINT_COUNT];       /**< Per-channel output issue. */
} ServoOutputReport;

/* Service functions, GPIO assignments and shutdown timing will be designed later. */

#endif
