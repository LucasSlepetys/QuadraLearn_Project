/*
 * Physical servo pins from Servo Pins.xlsx, Sheet1 rows 8..11.
 * Rows are FL / FR / RL / RR; columns are hip roll / hip pitch / knee pitch.
 * ADC: 12 bits / 12 dB; aim for 10 ms per joint and average the latest 8 samples.
 * PWM pins are stored for the future output service; nothing enables them here.
 */
#include "hardware_settings.h"

const FeedbackSettings ROBOT_FEEDBACK_SETTINGS = {
    { //Feedback GPIOs; FR pitch=2 and RR pitch=19 confirmed by the user.
        {4, 5, 6}, //FL.
        {1, 2, 11}, //FR.
        {20, 8, 9}, //RL.
        {17, 19, 12}, //RR.
    },
    12, //ADC resolution [bits], using the S3 calibrated single-read driver.
    FEEDBACK_ADC_ATTENUATION_12_DB, //Approx. 0..3.1 V input measurement range.
    10000, //Desired sample period PER JOINT [us]; verify actual timing on the bench.
    8  //Moving-average count N; smooths voltage over approx. 70 ms at this rate.
};

const int ROBOT_SERVO_PWM_GPIO[LEG_COUNT][JOINT_COUNT] = {
    {7, 15, 16}, //FL.
    {42, 41, 40}, //FR.
    {18, 3, 46}, //RL.
    {45, 48, 47}, //RR.
};
