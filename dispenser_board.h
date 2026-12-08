#ifndef DISPENSER_BOARD_H
#define DISPENSER_BOARD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define DISPENSE_LOG_CAPACITY 8u

typedef enum {
    BOARD_BUTTON_NONE = 0,
    BOARD_BUTTON_CALIBRATE,
    BOARD_BUTTON_START
} BoardButtonPress;

typedef enum {
    BOARD_LED_OFF = 0,
    BOARD_LED_SOLID,
    BOARD_LED_BLINK_WAIT,
    BOARD_LED_BLINK_MISSED_FIVE
} BoardLedPattern;

typedef enum {
    BOARD_MOTION_CALIBRATE = 0,
    BOARD_MOTION_DISPENSE
} BoardMotionKind;

typedef enum {
    BOARD_MOTION_ACCEPTED = 0,
    BOARD_MOTION_BUSY,
    BOARD_MOTION_REJECTED
} BoardMotionStartResult;

typedef enum {
    BOARD_MOTION_IDLE = 0,
    BOARD_MOTION_RUNNING,
    BOARD_MOTION_DONE,
    BOARD_MOTION_FAULT
} BoardMotionStatus;

typedef enum {
    BOARD_PILL_PENDING = 0,
    BOARD_PILL_DETECTED,
    BOARD_PILL_MISSED,
    BOARD_PILL_FAULT
} BoardPillStatus;

typedef enum {
    RESUME_WAIT_CALIBRATION = 0,
    RESUME_READY,
    RESUME_DISPENSING,
    RESUME_FAULT
} ResumePhase;

typedef struct {
    uint64_t event_id;
    uint32_t cycle_id;
    uint8_t slot;
    uint8_t outcome;
    uint8_t reserved[2];
} DispenseLogEntry;

typedef struct {
    uint16_t schema_version;
    uint16_t reserved;
    uint32_t sequence_number;
    uint32_t cycle_id;
    ResumePhase resume_phase;
    uint8_t completed_moves;
    uint8_t dispense_log_count;
    uint8_t pending_motion_active;
    uint8_t pending_motion_slot;
    uint64_t pending_motion_event_id;
    uint64_t next_event_id;
    DispenseLogEntry dispense_log[DISPENSE_LOG_CAPACITY];
} PersistentSnapshot;

typedef enum {
    BOARD_STATE_VALID = 0,
    BOARD_STATE_UNINITIALIZED,
    BOARD_STATE_CORRUPT,
    BOARD_STATE_IO_ERROR
} BoardLoadResult;

typedef enum {
    BOARD_COMMIT_ACCEPTED = 0,
    BOARD_COMMIT_BUSY,
    BOARD_COMMIT_IO_ERROR
} BoardCommitStartResult;

typedef enum {
    BOARD_COMMIT_STATUS_IDLE = 0,
    BOARD_COMMIT_STATUS_PENDING,
    BOARD_COMMIT_STATUS_COMMITTED,
    BOARD_COMMIT_STATUS_IO_ERROR
} BoardCommitStatus;

// Perusajurit ja sykli
void board_init(void);
void board_tick(uint64_t now_ms);

// Napit ja LED1
BoardButtonPress board_take_button_press(void);
void board_set_led(BoardLedPattern pattern, uint64_t now_ms);

// Askelmoottori ja optinen kalibrointi
BoardMotionStartResult board_start_motion(BoardMotionKind motion_kind, uint8_t target_slot, uint64_t now_ms);
BoardMotionStatus board_motion_status(void);
void board_stop_motion(void);

// Pietsotunnistus
void board_arm_pill_detection(uint64_t event_id, uint64_t now_ms);
BoardPillStatus board_poll_pill_detection(uint64_t event_id, uint64_t now_ms);

// EEPROM-tilakuvat (A1)
BoardLoadResult board_load_state(PersistentSnapshot *out_snapshot);
BoardCommitStartResult board_begin_state_commit(const PersistentSnapshot *snapshot);
BoardCommitStatus board_state_commit_status(void);

#endif // DISPENSER_BOARD_H