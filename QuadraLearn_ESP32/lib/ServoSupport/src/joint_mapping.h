/** Reserved boundary for physical servo a -> CAD angle -> mathematical q. */
#ifndef QUADRALEARN_JOINT_MAPPING_H
#define QUADRALEARN_JOINT_MAPPING_H

typedef enum {
    JOINT_MAPPING_UNCONFIGURED = 0 /**< No approved new-robot mapping exists yet. */
} JointMappingType;

typedef struct {
    JointMappingType type; /**< CAD parameters will be added after agreement. */
} JointMapping;

typedef enum {
    JOINT_MAPPING_OK,
    JOINT_MAPPING_UNAVAILABLE,
    JOINT_MAPPING_INVALID_INPUT,
    JOINT_MAPPING_CONVERSION_FAILED
} JointMappingResult;

#ifdef __cplusplus
extern "C" {
#endif
/** Currently returns 0: a flag alone cannot enable an undefined formula. */
int joint_mapping_is_available(const JointMapping *mapping);

/** Future a [deg] -> q [rad]. Currently unavailable; *q_rad is unchanged. */
JointMappingResult joint_angle_from_servo(const JointMapping *mapping,
                                         double servo_angle_deg, double *q_rad);
#ifdef __cplusplus
}
#endif
#endif
