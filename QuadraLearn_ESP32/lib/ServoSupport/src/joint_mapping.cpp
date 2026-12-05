/*
 * This is the boundary for the new CAD-to-mathematical-angle conversion.
 * The formula and its parameters are deliberately not filled in yet.
 * It never substitutes the old robot's mapping or returns a fabricated q.
 */
#include "joint_mapping.h"
#include <math.h>
#include <stddef.h>

int joint_mapping_is_available(const JointMapping *mapping)
{
    (void)mapping;
    return 0; //Pending the new CAD formula and verified parameters.
}

JointMappingResult joint_angle_from_servo(const JointMapping *mapping,
                                         double servo_angle_deg, double *q_rad)
{
    if (q_rad == NULL || !isfinite(servo_angle_deg)) return JOINT_MAPPING_INVALID_INPUT;
    (void)mapping;
    return JOINT_MAPPING_UNAVAILABLE;
}
