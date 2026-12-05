/*
 * Physical servo pins from Servo Pins.xlsx, Sheet1 rows 8..11.
 * Rows are FL / FR / RL / RR; columns are hip roll / hip pitch / knee pitch.
 * ADC and sampling choices remain unconfigured; no readings start yet.
 * PWM pins are stored for the future output service; nothing enables them here.
 */
#include "hardware_settings.h"

const FeedbackSettings ROBOT_FEEDBACK_SETTINGS = {
    { //Feedback GPIOs; FR pitch=2 and RR pitch=19 confirmed by the user.
        {4, 5, 6}, //FL.
        {1, 2, 11}, //FR.
        {17, 8, 9}, //RL.
        {20, 19, 12}, //RR.
    },
    0, //ADC resolution [bits]; this S3 single-read driver requires 12 when enabled.
    FEEDBACK_ADC_ATTENUATION_UNCONFIGURED, //Confirm usable voltage range, especially S14.
    0, //Desired sample period PER JOINT [us]; choose after timing checks.
    0  //Moving-average count N; 1..FEEDBACK_WINDOW_CAPACITY when chosen.
};

const int ROBOT_SERVO_PWM_GPIO[LEG_COUNT][JOINT_COUNT] = {
    {7, 15, 16}, //FL.
    {42, 41, 40}, //FR.
    {18, 3, 46}, //RL.
    {45, 48, 47}, //RR.
};
