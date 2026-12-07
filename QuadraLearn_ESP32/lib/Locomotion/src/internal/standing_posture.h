/** Private preparation maths: foot-bottom targets -> IK and a smooth joint ramp. */
#ifndef QUADRALEARN_STANDING_POSTURE_H
#define QUADRALEARN_STANDING_POSTURE_H
#include "locomotion_settings.h"

typedef struct {
    JointAngles start, destination;
    uint64_t started_at_us;
    double duration_s;
} StandingTransition;

RequestResult standing_check_targets(const LocomotionConfig *config, const JointAngles *targets);
RequestResult standing_calculate_targets(const LocomotionConfig *config,
                                         const PostureCommand *posture, JointAngles *out);
RequestResult standing_calculate_targets_at_feet(const LocomotionConfig *config,
    const PostureCommand *posture, const double foot_bottom_W_m[LEG_COUNT][3], JointAngles *out);
void standing_begin(const LocomotionConfig *config, const JointAngles *start,
                    const JointAngles *destination, uint64_t now_us, StandingTransition *out);
int standing_update(const StandingTransition *transition, uint64_t now_us, JointAngles *out);
#endif
