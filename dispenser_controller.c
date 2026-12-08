#include "dispenser_controller.h"

#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>

#include "dispenser_board.h"
#include "pico/stdlib.h"

#ifdef PILL_DISPENSER_ENABLE_LORA
#include "lora_telemetry.h"
#endif

typedef enum {
    BOOT_CHECK,
    WAIT_CALIBRATION,
    CALIBRATING,
    READY,
    DISPENSING,
    RECOVERY_REQUIRED,
    FAULT
} ControllerState;

typedef enum {
    NO_OUTCOME,
    DISPENSED_OUTCOME,
    MISSED_OUTCOME
} DispenseOutcome;

typedef struct {
    bool active;
    uint64_t event_id;
} PendingMotion;

enum {
    SLOT_COUNT = 7,
    MISS_BLINKS = 5,
    BLINK_HALF_PERIOD_MS = 250
};

static const uint64_t dispense_interval_ms = 30000;
static ControllerState controller_state;
static uint32_t cycle_id;
static uint64_t dispense_started_at_ms;
static uint64_t next_dispense_at_ms;
static uint8_t completed_moves;
static uint64_t next_event_id;
static PendingMotion pending_motion;
static DispenseOutcome last_outcome;
static unsigned miss_blink_edges_remaining;
static uint64_t next_blink_edge_at_ms;

#ifdef PILL_DISPENSER_ENABLE_EEPROM
typedef enum {
    COMMIT_NONE, COMMIT_BOOT, COMMIT_BEFORE_MOTION, COMMIT_CALIBRATED, COMMIT_RESULT
} CommitAction;
enum { SNAPSHOT_SCHEMA_VERSION = 1 };
static PersistentSnapshot snapshot;
static CommitAction commit_action;
static uint64_t boot_event_id, interrupted_event_id, empty_event_id;
static bool recovery_required;
#endif

static void report_event(uint64_t event_id, const char *label
#ifdef PILL_DISPENSER_ENABLE_LORA
                         , EventType event_type
#endif
)
{
    unsigned remaining_slots = SLOT_COUNT - completed_moves;
    printf("[controller] %s id=%" PRIu64 " cycle=%" PRIu32 " remaining=%u\n",
           label, event_id, cycle_id, remaining_slots);
#ifdef PILL_DISPENSER_ENABLE_LORA
    TelemetryEvent event = {
        .event_id = (uint32_t)event_id,
        .cycle_id = cycle_id,
        .event_type = event_type,
        .completed_moves = completed_moves,
        .remaining_slots = remaining_slots
    };
    if (telemetry_enqueue(event) != ENQUEUE_QUEUED) {
        printf("[controller] telemetry enqueue failed id=%" PRIu64 "\n", event_id);
    }
#endif
}

#ifdef PILL_DISPENSER_ENABLE_LORA
#define REPORT_EVENT(id, kind) report_event((id), #kind, EVENT_##kind)
#else
#define REPORT_EVENT(id, kind) report_event((id), #kind)
#endif

static void enter_fault(const char *reason, uint64_t now_ms)
{
    board_stop_motion();
    board_set_led(BOARD_LED_OFF, now_ms);
    controller_state = FAULT;
    printf("[controller] FAULT: %s\n", reason);
}

static void wait_for_calibration(uint64_t now_ms)
{
    controller_state = WAIT_CALIBRATION;
    board_set_led(BOARD_LED_BLINK_WAIT, now_ms);
    puts("[controller] WAIT_CALIBRATION");
}

static void schedule_next_dispense(uint64_t now_ms)
{
    uint64_t elapsed = now_ms - dispense_started_at_ms;
    next_dispense_at_ms = now_ms + dispense_interval_ms - elapsed % dispense_interval_ms;
}

#ifdef PILL_DISPENSER_ENABLE_EEPROM
static bool commit_state(CommitAction action, uint64_t now_ms)
{
    if (snapshot.sequence_number == UINT32_MAX || next_event_id > UINT32_MAX) {
        enter_fault("EEPROM counters exhausted", now_ms);
        return false;
    }
    ++snapshot.sequence_number;
    snapshot.next_event_id = next_event_id;
    snapshot.cycle_id = cycle_id;
    snapshot.completed_moves = completed_moves;
    if (board_begin_state_commit(&snapshot) != BOARD_COMMIT_ACCEPTED) {
        enter_fault("EEPROM commit could not start", now_ms);
        return false;
    }
    commit_action = action;
    return true;
}

static void store_outcome(DispenseOutcome outcome)
{
    if (snapshot.dispense_log_count == DISPENSE_LOG_CAPACITY) {
        for (size_t i = 1; i < DISPENSE_LOG_CAPACITY; ++i) {
            snapshot.dispense_log[i - 1] = snapshot.dispense_log[i];
        }
        --snapshot.dispense_log_count;
    }
    snapshot.dispense_log[snapshot.dispense_log_count++] = (DispenseLogEntry){
        .event_id = pending_motion.event_id, .cycle_id = cycle_id,
        .slot = completed_moves, .outcome = (uint8_t)outcome
    };
}
#endif

static bool begin_board_motion(BoardMotionKind motion_kind, uint64_t event_id, uint64_t now_ms)
{
    uint8_t target_slot = 0;
    if (motion_kind == BOARD_MOTION_DISPENSE) {
        target_slot = completed_moves + 1;
        board_arm_pill_detection(event_id, now_ms);
    }

    if (board_start_motion(motion_kind, target_slot, now_ms) != BOARD_MOTION_ACCEPTED) {
        enter_fault("board did not accept movement", now_ms);
        return false;
    }

    pending_motion = (PendingMotion){ .active = true, .event_id = event_id };
    return true;
}

static bool start_motion(BoardMotionKind motion_kind, uint64_t event_id, uint64_t now_ms)
{
#ifdef PILL_DISPENSER_ENABLE_EEPROM
    snapshot.pending_motion_active = true;
    snapshot.pending_motion_slot = motion_kind == BOARD_MOTION_CALIBRATE ? 0 : completed_moves + 1;
    snapshot.pending_motion_event_id = event_id;
    snapshot.resume_phase = motion_kind == BOARD_MOTION_CALIBRATE ?
        RESUME_WAIT_CALIBRATION : RESUME_DISPENSING;
    return commit_state(COMMIT_BEFORE_MOTION, now_ms);
#else
    return begin_board_motion(motion_kind, event_id, now_ms);
#endif
}

static void publish_dispense(DispenseOutcome outcome, uint64_t now_ms)
{
    if (outcome == MISSED_OUTCOME) {
        REPORT_EVENT(pending_motion.event_id, MISSED);
        board_set_led(BOARD_LED_SOLID, now_ms);
        miss_blink_edges_remaining = MISS_BLINKS * 2 - 1;
        next_blink_edge_at_ms = now_ms + BLINK_HALF_PERIOD_MS;
    } else {
        REPORT_EVENT(pending_motion.event_id, DISPENSED);
    }

    if (completed_moves == SLOT_COUNT) {
#ifdef PILL_DISPENSER_ENABLE_EEPROM
        REPORT_EVENT(empty_event_id, EMPTY);
#else
        REPORT_EVENT(next_event_id++, EMPTY);
#endif
        if (miss_blink_edges_remaining == 0) {
            wait_for_calibration(now_ms);
        }
    }
}

static void finalize_dispense(DispenseOutcome outcome, uint64_t now_ms)
{
    pending_motion.active = false;
    ++completed_moves;
#ifdef PILL_DISPENSER_ENABLE_EEPROM
    store_outcome(outcome);
    snapshot.pending_motion_active = false;
    snapshot.pending_motion_slot = 0;
    snapshot.pending_motion_event_id = 0;
    snapshot.resume_phase = completed_moves == SLOT_COUNT ?
        RESUME_WAIT_CALIBRATION : RESUME_DISPENSING;
    if (completed_moves == SLOT_COUNT) {
        empty_event_id = next_event_id++;
    }
    commit_state(COMMIT_RESULT, now_ms);
#else
    publish_dispense(outcome, now_ms);
#endif
}

static void finish_calibration(uint64_t now_ms)
{
    controller_state = READY;
    board_set_led(BOARD_LED_SOLID, now_ms);
    puts("[controller] READY");
}

#ifdef PILL_DISPENSER_ENABLE_EEPROM
static void tick_commit(uint64_t now_ms)
{
    BoardCommitStatus status = board_state_commit_status();
    if (status == BOARD_COMMIT_STATUS_PENDING) {
        return;
    }
    CommitAction action = commit_action;
    commit_action = COMMIT_NONE;
    if (status != BOARD_COMMIT_STATUS_COMMITTED) {
        enter_fault("EEPROM commit failed", now_ms);
        return;
    }

    switch (action) {
    case COMMIT_BOOT:
        REPORT_EVENT(boot_event_id, BOOT);
        if (recovery_required) {
            if (interrupted_event_id != 0) {
                REPORT_EVENT(interrupted_event_id, INTERRUPTED_TURN);
            }
            controller_state = RECOVERY_REQUIRED;
            board_set_led(BOARD_LED_OFF, now_ms);
            puts("[controller] RECOVERY_REQUIRED: wheel position requires verification");
        } else {
            wait_for_calibration(now_ms);
        }
        break;
    case COMMIT_BEFORE_MOTION:
        begin_board_motion(snapshot.pending_motion_slot == 0 ? BOARD_MOTION_CALIBRATE :
                           BOARD_MOTION_DISPENSE, snapshot.pending_motion_event_id, now_ms);
        break;
    case COMMIT_CALIBRATED:
        finish_calibration(now_ms);
        break;
    case COMMIT_RESULT:
        publish_dispense(last_outcome, now_ms);
        if (next_dispense_at_ms <= now_ms) {
            schedule_next_dispense(now_ms);
        }
        break;
    case COMMIT_NONE:
        break;
    }
}

static void load_persistent_state(uint64_t now_ms)
{
    snapshot = (PersistentSnapshot){ .schema_version = SNAPSHOT_SCHEMA_VERSION };
    commit_action = COMMIT_NONE;
    interrupted_event_id = 0;
    recovery_required = false;
    switch (board_load_state(&snapshot)) {
    case BOARD_STATE_VALID:
        if (snapshot.schema_version != SNAPSHOT_SCHEMA_VERSION ||
            snapshot.completed_moves > SLOT_COUNT ||
            snapshot.dispense_log_count > DISPENSE_LOG_CAPACITY ||
            snapshot.pending_motion_active > 1 || snapshot.pending_motion_slot > SLOT_COUNT ||
            snapshot.next_event_id == 0 || snapshot.next_event_id > UINT32_MAX) {
            enter_fault("invalid EEPROM snapshot", now_ms);
            return;
        }
        completed_moves = snapshot.completed_moves;
        cycle_id = snapshot.cycle_id;
        next_event_id = snapshot.next_event_id;
        recovery_required = snapshot.pending_motion_active ||
            snapshot.resume_phase != RESUME_WAIT_CALIBRATION;
        break;
    case BOARD_STATE_UNINITIALIZED:
        puts("[controller] blank EEPROM: verify empty wheel before SW0");
        break;
    default:
        enter_fault("EEPROM unreadable or corrupt", now_ms);
        return;
    }
    boot_event_id = next_event_id++;
    if (snapshot.pending_motion_active) {
        interrupted_event_id = next_event_id++;
    }
    commit_state(COMMIT_BOOT, now_ms);
}
#endif

static void tick_miss_blinks(uint64_t now_ms)
{
    if (now_ms < next_blink_edge_at_ms) {
        return;
    }

    unsigned remaining_edges = --miss_blink_edges_remaining;
    board_set_led(remaining_edges % 2 == 0 ? BOARD_LED_OFF : BOARD_LED_SOLID, now_ms);
    next_blink_edge_at_ms = now_ms + BLINK_HALF_PERIOD_MS;
}

static void tick_dispensing(uint64_t now_ms)
{
    if (miss_blink_edges_remaining != 0) {
        tick_miss_blinks(now_ms);
        return;
    }
    if (completed_moves == SLOT_COUNT) {
        if (now_ms >= next_blink_edge_at_ms) {
            wait_for_calibration(now_ms);
        }
        return;
    }

    if (!pending_motion.active) {
        if (now_ms >= next_dispense_at_ms) {
            last_outcome = NO_OUTCOME;
            if (start_motion(BOARD_MOTION_DISPENSE, next_event_id++, now_ms)) {
                schedule_next_dispense(now_ms);
            }
        }
        return;
    }

    BoardMotionStatus motion = board_motion_status();
    if (motion != BOARD_MOTION_RUNNING && motion != BOARD_MOTION_DONE) {
        enter_fault("dispense motion failed", now_ms);
        return;
    }

    if (last_outcome == NO_OUTCOME) {
        switch (board_poll_pill_detection(pending_motion.event_id, now_ms)) {
        case BOARD_PILL_DETECTED:
            last_outcome = DISPENSED_OUTCOME;
            break;
        case BOARD_PILL_MISSED:
            last_outcome = MISSED_OUTCOME;
            break;
        case BOARD_PILL_PENDING:
            break;
        default:
            enter_fault("pill detection failed", now_ms);
            return;
        }
    }
    if (motion == BOARD_MOTION_DONE && last_outcome != NO_OUTCOME) {
        finalize_dispense(last_outcome, now_ms);
        if (next_dispense_at_ms <= now_ms) {
            schedule_next_dispense(now_ms);
        }
    }
}

void controller_init(uint64_t now_ms)
{
    controller_state = BOOT_CHECK;
    cycle_id = 0;
    completed_moves = 0;
    next_event_id = 1;
    pending_motion = (PendingMotion){0};
    last_outcome = NO_OUTCOME;
    miss_blink_edges_remaining = 0;
    board_init();
#ifdef PILL_DISPENSER_ENABLE_EEPROM
    load_persistent_state(now_ms);
#else
    REPORT_EVENT(next_event_id++, BOOT);
    wait_for_calibration(now_ms);
#endif
}

void controller_tick(uint64_t now_ms)
{
    board_tick(now_ms);
#ifdef PILL_DISPENSER_ENABLE_LORA
    telemetry_tick((uint32_t)now_ms);
#endif
    BoardButtonPress button = board_take_button_press();
#ifdef PILL_DISPENSER_ENABLE_EEPROM
    if (commit_action != COMMIT_NONE) {
        tick_commit(now_ms);
        return;
    }
#endif
    switch (controller_state) {
    case WAIT_CALIBRATION:
        if (button == BOARD_BUTTON_CALIBRATE &&
            start_motion(BOARD_MOTION_CALIBRATE, 0, now_ms)) {
            controller_state = CALIBRATING;
            puts("[controller] CALIBRATING");
        }
        break;
    case CALIBRATING: {
        BoardMotionStatus motion = board_motion_status();
        if (motion == BOARD_MOTION_DONE) {
            pending_motion.active = false;
#ifdef PILL_DISPENSER_ENABLE_EEPROM
            snapshot.pending_motion_active = false;
            snapshot.resume_phase = RESUME_READY;
            commit_state(COMMIT_CALIBRATED, now_ms);
#else
            finish_calibration(now_ms);
#endif
        } else if (motion != BOARD_MOTION_RUNNING) {
            enter_fault("calibration failed", now_ms);
        }
        break;
    }
    case READY:
        if (button == BOARD_BUTTON_START) {
            ++cycle_id;
            completed_moves = 0;
            dispense_started_at_ms = now_ms;
            schedule_next_dispense(now_ms);
            board_set_led(BOARD_LED_OFF, now_ms);
            controller_state = DISPENSING;
            puts("[controller] DISPENSING");
        }
        break;
    case DISPENSING:
        tick_dispensing(now_ms);
        break;
    case BOOT_CHECK:
    case RECOVERY_REQUIRED:
    case FAULT:
        break;
    }
}

int main(void)
{
    stdio_init_all();
    uint64_t now_ms = to_ms_since_boot(get_absolute_time());
#ifdef PILL_DISPENSER_ENABLE_LORA
    const TelemetryConfig config = { .appkey = PILL_DISPENSER_LORA_APP_KEY };
    telemetry_init(&config, (uint32_t)now_ms);
#endif
    controller_init(now_ms);

    for (;;) {
        now_ms = time_us_64() / 1000;
        controller_tick(now_ms);
        tight_loop_contents();
    }
}
