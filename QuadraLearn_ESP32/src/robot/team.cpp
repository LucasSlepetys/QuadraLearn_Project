/*
 * Empty integration point for the team's modules.
 * Main passes the latest feedback, IMU and locomotion status copies.
 * Add short, non-blocking work here; the runtime owns service updates.
 */
#include "team.h"

void team_update(const JointFeedbackSnapshot *feedback,
                 const ImuSnapshot *imu,
                 const LocomotionStatus *walking)
{
    (void)feedback;
    (void)imu;
    (void)walking;
}
