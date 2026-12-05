/*
 * Entry point for bench tests and calibration.
 * Endpoint capture is the selected application for now.
 * Later tests get their own folder; select one application's initialize/update pair.
 */
#include <Arduino.h>
#include "endpoint_capture/endpoint_capture_app.h"

void setup(void)
{
    endpoint_capture_app_initialize();
}

void loop(void)
{
    endpoint_capture_app_update();
}
