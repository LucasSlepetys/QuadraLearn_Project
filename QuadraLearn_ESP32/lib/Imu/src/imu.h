/**
 * @file imu.h
 * @brief Public attitude measurements from the independent ESP32 IMU service.
 * The service will convert sensor mounting/signs to the agreed robot-axis convention.
 * This stage defines its snapshot only; driver and getter functions remain to design.
 * Diagram: tab 02 D06; tab 06 I03-I04.
 */
#ifndef QUADRALEARN_IMU_H
#define QUADRALEARN_IMU_H

#include "robot_types.h"

/**
 * @brief Latest measured robot attitude; not a commanded body posture.
 * Roll/pitch use the robot-axis, gravity-referenced convention used by PostureCommand.
 * Yaw's heading reference must be documented when the IMU service is implemented.
 * Providing a yaw field does not enable yaw correction; that work remains deferred.
 * Each axis reports its own quality and sample time. Diagram: I03.
 */
typedef struct {
    AngleMeasurement roll;  /**< Measured body roll [rad]. */
    AngleMeasurement pitch; /**< Measured body pitch [rad]. */
    AngleMeasurement yaw;   /**< Measured heading [rad]; reference still to specify. */
} ImuSnapshot;

/* Reading the IMU belongs here. Choosing body corrections belongs in Locomotion. */

#endif
