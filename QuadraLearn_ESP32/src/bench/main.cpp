/*
 * Entry point for bench tests and calibration.
 * PlatformIO selects endpoint capture or measured-leg visualization.
 * Each application has its own folder and initialize/update pair; neither uses PWM.
 */
#include <Arduino.h>
#ifdef QUADRALEARN_LEG_VISUALIZATION
#include "leg_visualization/leg_visualization_app.h"
#else
#include "endpoint_capture/endpoint_capture_app.h"
#endif

void setup(void)
{
#ifdef QUADRALEARN_LEG_VISUALIZATION
    leg_visualization_app_initialize();
#else
    endpoint_capture_app_initialize();
#endif
}

void loop(void)
{
#ifdef QUADRALEARN_LEG_VISUALIZATION
    leg_visualization_app_update();
#else
    endpoint_capture_app_update();
#endif
}
