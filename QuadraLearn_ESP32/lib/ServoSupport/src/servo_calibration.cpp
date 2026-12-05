/*
 * Shared calibration maths converts measured voltage V into physical angle a.
 * It uses the two surrounding calibration rows; no robot values live here.
 * Feedback can use this before installed CAD/joint mapping is available.
 */
#include "servo_calibration.h"
#include <math.h>
#include <stddef.h>

int servo_calibration_is_valid(const ServoCalibration *calibration)
{
    if (calibration == NULL || calibration->points == NULL || calibration->point_count < 2) return 0;
    const ServoCalibrationPoint *p = calibration->points;
    int increases = p[1].feedback_V > p[0].feedback_V;
    for (unsigned int i = 0; i < calibration->point_count; i++) {
        if (!isfinite(p[i].servo_angle_deg) || !isfinite(p[i].feedback_V) || p[i].feedback_V < 0) return 0;
        if (i == 0) continue;
        if (p[i].servo_angle_deg <= p[i - 1].servo_angle_deg) return 0;
        if (increases ? p[i].feedback_V <= p[i - 1].feedback_V : p[i].feedback_V >= p[i - 1].feedback_V) return 0;
    }
    return 1;
}

int servo_angle_from_feedback(const ServoCalibration *calibration,
                             double feedback_V, double *servo_angle_deg)
{
    if (servo_angle_deg == NULL || !isfinite(feedback_V) || !servo_calibration_is_valid(calibration)) return 0;
    const ServoCalibrationPoint *p = calibration->points;
    for (unsigned int i = 0; i + 1 < calibration->point_count; i++) {
        double V0 = p[i].feedback_V;
        double V1 = p[i + 1].feedback_V;
        if (feedback_V < fmin(V0, V1) || feedback_V > fmax(V0, V1)) continue;
        //a = a0 + (V - V0)/(V1 - V0) * (a1 - a0).
        double a = p[i].servo_angle_deg + (feedback_V - V0) / (V1 - V0)
                   * (p[i + 1].servo_angle_deg - p[i].servo_angle_deg);
        if (!isfinite(a)) return 0;
        *servo_angle_deg = a;
        return 1;
    }
    return 0;
}
