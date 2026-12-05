/**
 * @file communication.h
 * @brief Reserved interface for the PC/Pi JSON-to-C adapter on the ESP32.
 * Diagram: D01-D03, R08 and A04/A07. Adapter functions remain to design.
 * It will decode requests, call locomotion.h, then encode replies and status.
 * Movement permission and gait rules stay in Locomotion, not in this adapter.
 */
#ifndef QUADRALEARN_COMMUNICATION_H
#define QUADRALEARN_COMMUNICATION_H

/* Agreed wire format: one JSON object per line, terminated by a newline.
 * Request: version, type, id, module, command, params.
 * Reply:   version, type, id, module, accepted, code (plus optional details/status).
 * Status:  version, type, module, status; no request ID for automatic status.
 *
 * version = 1; module = "locomotion" for this service.
 * Commands: set_posture, select_gait, set_motion, prepare, confirm_on_floor,
 *           start, stop, disable_pwm, get_status.
 * Posture params: height_m, roll_rad, pitch_rad. Gait: gait = "crawl" initially.
 * Motion params: forward_m_s, yaw_rate_rad_s. Other commands use params = {}.
 * now_us is added from the ESP32 clock, not received as a movement parameter.
 *
 * get_status returns one correlated reply containing status. Request IDs correlate
 * results; they do not imply deduplication or automatic replay after reconnection.
 * UART setup, bounded parsing/transmission and service functions are still to design.
 */

#endif
