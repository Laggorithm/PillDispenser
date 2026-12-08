#ifndef MOCK_DISPENSER_BOARD_H
#define MOCK_DISPENSER_BOARD_H
#include <stdint.h>

typedef enum { BOARD_BUTTON_NONE, BOARD_BUTTON_CALIBRATE, BOARD_BUTTON_START } BoardButtonPress;
typedef enum { BOARD_LED_OFF, BOARD_LED_SOLID, BOARD_LED_BLINK_WAIT } BoardLedPattern;
typedef enum { BOARD_MOTION_CALIBRATE, BOARD_MOTION_DISPENSE } BoardMotionKind;
typedef enum { BOARD_MOTION_ACCEPTED, BOARD_MOTION_BUSY } BoardMotionStartResult;
typedef enum { BOARD_MOTION_IDLE, BOARD_MOTION_RUNNING, BOARD_MOTION_DONE, BOARD_MOTION_FAULT } BoardMotionStatus;
typedef enum { BOARD_PILL_PENDING, BOARD_PILL_DETECTED, BOARD_PILL_MISSED, BOARD_PILL_FAULT } BoardPillDetection;

void board_init(void);
void board_tick(uint64_t now_ms);
BoardButtonPress board_take_button_press(void);
void board_set_led(BoardLedPattern pattern, uint64_t now_ms);
BoardMotionStartResult board_start_motion(BoardMotionKind kind, uint8_t slot, uint64_t now_ms);
BoardMotionStatus board_motion_status(void);
void board_stop_motion(void);
void board_arm_pill_detection(uint64_t event_id, uint64_t now_ms);
BoardPillDetection board_poll_pill_detection(uint64_t event_id, uint64_t now_ms);
#endif
