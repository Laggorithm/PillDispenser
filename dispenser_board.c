#include "dispenser_board.h"
#include <string.h>
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/pwm.h"

// pins for sw0-2
#define SW0_PIN 9
#define SW1_PIN 8
#define SW2_PIN 7

// LED pins
#define LED0_PIN 22
#define LED1_PIN 21
#define LED2_PIN 20

// PWM for LED
#define PWM_CLKDIV 125
#define PWM_WRAP 999
#define DEFAULT_BRIGHTNESS 100

// GPIO pins for stepper motor
#define IN1_PIN 2
#define IN2_PIN 3
#define IN3_PIN 6
#define IN4_PIN 13

#define PIEZO_PIN 27
#define OPTO_PIN 28

// EEPROM J1/I2C0
#define EEPROM_I2C_ID i2c0
#define EEPROM_SDA_PIN 16
#define EEPROM_SCL_PIN 17
#define EEPROM_BAUD_RATE 100000
#define EEPROM_TOTAL_BYTES 32768u
#define EEPROM_WRITE_TIMEOUT_MS 15u
#define EEPROM_I2C_TIMEOUT_US 100000u

// Internal names
static const uint64_t button_debounce_ms = 30u;
static const uint64_t wait_blink_half_period_ms = 500u;
static const uint64_t missed_blink_half_period_ms = 200u;
static const uint8_t missed_blink_target_count = 5u;

static const uint64_t step_interval_ms = 2u;
static const uint32_t min_rev_steps = 500u;
static const uint32_t max_calib_steps = 6000u;
static const uint8_t total_compartments = 8u;
static const uint32_t home_offset_steps = 190u;
static const uint64_t pill_window_ms = 500u;

static const uint8_t eeprom_address = 0x50;
static const uint16_t eeprom_page_size_bytes = 64u;
static const uint16_t state_slot_addresses[2] = { 0x0000u, 0x0800u };

#define SNAPSHOT_SLOT_MAGIC 0x534E4150u   // "SNAP"
#define SNAPSHOT_COMMIT_VALID 0x434D4954u // "CMIT"
#define SNAPSHOT_COMMIT_INVALID 0x00000000u


typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint32_t commit_marker; // Always write last!
    uint16_t crc16;         // Count from payload
    uint16_t payload_size;
    PersistentSnapshot payload;
} EepromSnapshotRecord;

// Half-step-sequence
static const uint8_t half_step_seq[8][4] = {
    {1, 0, 0, 0},
    {1, 1, 0, 0},
    {0, 1, 0, 0},
    {0, 1, 1, 0},
    {0, 0, 1, 0},
    {0, 0, 1, 1},
    {0, 0, 0, 1},
    {1, 0, 0, 1}
};

typedef struct {
    uint pin;
    bool raw_pressed;
    bool stable_pressed;
    uint64_t last_raw_change_ms;
} button_debounce_t;

typedef enum {
    MOTION_PHASE_NONE = 0,
    MOTION_PHASE_CALIB_SEEK_EDGE,
    MOTION_PHASE_CALIB_MEASURE_REV,
    MOTION_PHASE_CALIB_APPLY_OFFSET,
    MOTION_PHASE_DISPENSE_MOVE
} motion_phase_t;

typedef enum {
    COMMIT_STEP_IDLE = 0,
    COMMIT_STEP_INVALIDATE_START,
    COMMIT_STEP_INVALIDATE_WAIT,
    COMMIT_STEP_PAYLOAD_CHUNK,
    COMMIT_STEP_PAYLOAD_WAIT,
    COMMIT_STEP_MARKER_START,
    COMMIT_STEP_MARKER_WAIT,
    COMMIT_STEP_VERIFY
} commit_fsm_step_t;

static struct {
    // buttons and LED 1
    button_debounce_t sw0;
    button_debounce_t sw1;
    bool pending_calibrate;
    bool pending_start;
    BoardLedPattern led_pattern;
    uint64_t led_pattern_started_ms;

    // Rotor and Opto
    uint8_t step_index;
    uint32_t steps_per_revolution;
    uint32_t current_wheel_steps;
    bool is_calibrated;

    BoardMotionStatus motion_status;
    motion_phase_t motion_phase;
    uint64_t last_step_ms;
    uint32_t phase_steps;
    uint32_t target_phase_steps;
    uint64_t motion_finished_ms;

    // Piezo
    bool pill_armed;
    uint64_t armed_event_id;
    bool release_point_reached;

    // EEPROM-state machine
    int8_t active_slot_index; // -1 = no valid slots, 0 tai 1 = newest valid slot
    BoardCommitStatus commit_status;
    commit_fsm_step_t commit_step;
    uint8_t target_slot_index;
    EepromSnapshotRecord staging_record;
    uint16_t write_addr;
    size_t write_offset;
    size_t write_total;
    uint64_t eeprom_op_started_ms;
} board_ctx;

// Interrupt flags
static volatile bool opto_falling_edge = false;
static volatile bool piezo_armed_irq = false;
static volatile bool piezo_impact_irq = false;

// Handles interrupts from opto and piezo sensors
static void board_gpio_irq_handler(uint gpio, uint32_t events) {
    if (gpio == OPTO_PIN && (events & GPIO_IRQ_EDGE_FALL)) {
        opto_falling_edge = true;
    } else if (gpio == PIEZO_PIN && (events & GPIO_IRQ_EDGE_FALL)) {
        if (piezo_armed_irq && !piezo_impact_irq) {
            piezo_impact_irq = true;
        }
    }
}

// --- CRC16 & timeout-protected EEPROM I2C ---

// Calculates CRC16 to check EEPROM data
static uint16_t compute_crc16(const uint8_t *data_p, size_t length) {
    uint8_t x;
    uint16_t crc = 0xFFFFu;

    while (length--) {
        x = (uint8_t)((crc >> 8) ^ *data_p++);
        x ^= (uint8_t)(x >> 4);
        crc = (uint16_t)((crc << 8) ^ ((uint16_t)(x << 12)) ^ ((uint16_t)(x << 5)) ^ ((uint16_t)x));
    }

    return crc;
}

// Reads data from EEPROM to buffer
static bool eeprom_read_raw(uint16_t address, uint8_t *data, size_t length) {
    if (data == NULL || length == 0u || ((uint32_t)address + length) > EEPROM_TOTAL_BYTES) {
        return false;
    }

    const uint8_t addr_buf[2] = {
        (uint8_t)(address >> 8),
        (uint8_t)(address & 0xFFu)
    };
    const uint32_t timeout_us = EEPROM_I2C_TIMEOUT_US + (uint32_t)length * 250u;

    if (i2c_write_timeout_us(EEPROM_I2C_ID, eeprom_address, addr_buf, sizeof(addr_buf), true, EEPROM_I2C_TIMEOUT_US) != (int)sizeof(addr_buf)) {
        return false;
    }
    if (i2c_read_timeout_us(EEPROM_I2C_ID, eeprom_address, data, length, false, timeout_us) != (int)length) {
        return false;
    }
    return true;
}

// Writes at most one 64 byte at a time
static bool eeprom_send_page_chunk(uint16_t *addr, const uint8_t *src, size_t *offset, size_t total_len) {
    size_t remaining = total_len - *offset;
    uint16_t page_offset = (uint16_t)(*addr % eeprom_page_size_bytes);
    size_t space_in_page = eeprom_page_size_bytes - page_offset;
    size_t chunk_len = (remaining < space_in_page) ? remaining : space_in_page;

    uint8_t tx_buf[2 + 64];
    tx_buf[0] = (uint8_t)(*addr >> 8);
    tx_buf[1] = (uint8_t)(*addr & 0xFFu);
    memcpy(&tx_buf[2], &src[*offset], chunk_len);

    int written = i2c_write_timeout_us(EEPROM_I2C_ID, eeprom_address, tx_buf, 2u + chunk_len, false, EEPROM_I2C_TIMEOUT_US);
    if (written != (int)(2u + chunk_len)) {
        return false;
    }

    *addr = (uint16_t)(*addr + chunk_len);
    *offset += chunk_len;
    return true;
}

// Check if EEPROM is ready after write to receive new commands
static bool eeprom_poll_ack_ready(void) {
    uint8_t dummy = 0u;
    return (i2c_read_timeout_us(EEPROM_I2C_ID, eeprom_address, &dummy, 1, false, EEPROM_I2C_TIMEOUT_US) == 1);
}

// Check if buffer contains only 0xFF bytes
static bool is_buffer_erased_ff(const uint8_t *buf, size_t len) {
    for (size_t i = 0u; i < len; i++) {
        if (buf[i] != 0xFFu) {
            return false;
        }
    }
    return true;
}

// Check if data read from EEPROM is valid and usable
static bool is_record_valid(const EepromSnapshotRecord *rec) {
    if (rec->magic != SNAPSHOT_SLOT_MAGIC) {
        return false;
    }
    if (rec->commit_marker != SNAPSHOT_COMMIT_VALID) {
        return false;
    }
    if (rec->payload_size != sizeof(PersistentSnapshot)) {
        return false;
    }
    if (rec->payload.dispense_log_count > DISPENSE_LOG_CAPACITY) {
        return false;
    }

    uint16_t calc_crc = compute_crc16((const uint8_t *)&rec->payload, sizeof(PersistentSnapshot));
    return (calc_crc == rec->crc16);
}

// --- GPIO-, Rotor, and LED initializations ---

// Initialize buttons and pull-up
static void init_button_pin(uint pin) {
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_IN);
    gpio_pull_up(pin);
}

// Initialize LEDs
static void init_leds_pwm(void) {
    pwm_config config = pwm_get_default_config();
    pwm_config_set_clkdiv_int(&config, PWM_CLKDIV);
    pwm_config_set_wrap(&config, PWM_WRAP);

    gpio_set_function(LED0_PIN, GPIO_FUNC_PWM);
    gpio_set_function(LED1_PIN, GPIO_FUNC_PWM);
    gpio_set_function(LED2_PIN, GPIO_FUNC_PWM);

    pwm_init(pwm_gpio_to_slice_num(LED1_PIN), &config, true);
    pwm_init(pwm_gpio_to_slice_num(LED0_PIN), &config, true);

    pwm_set_gpio_level(LED0_PIN, 0);
    pwm_set_gpio_level(LED1_PIN, 0);
    pwm_set_gpio_level(LED2_PIN, 0);
}

// Frees stepper motor coils
static void motor_coils_off(void) {
    gpio_put(IN1_PIN, 0);
    gpio_put(IN2_PIN, 0);
    gpio_put(IN3_PIN, 0);
    gpio_put(IN4_PIN, 0);
}

// One half-step for motor
static void motor_step_once(void) {
    board_ctx.step_index = (uint8_t)((board_ctx.step_index + 1u) % 8u);
    gpio_put(IN1_PIN, half_step_seq[board_ctx.step_index][0]);
    gpio_put(IN2_PIN, half_step_seq[board_ctx.step_index][1]);
    gpio_put(IN3_PIN, half_step_seq[board_ctx.step_index][2]);
    gpio_put(IN4_PIN, half_step_seq[board_ctx.step_index][3]);
}

// Marks the movement as completed successfully
static void finish_motion_done(uint64_t now_ms) {
    motor_coils_off();
    board_ctx.motion_phase = MOTION_PHASE_NONE;
    board_ctx.motion_status = BOARD_MOTION_DONE;
    board_ctx.motion_finished_ms = now_ms;
    board_ctx.release_point_reached = true;
}

// Marks the movent as failed
static void finish_motion_fault(uint64_t now_ms) {
    motor_coils_off();
    board_ctx.motion_phase = MOTION_PHASE_NONE;
    board_ctx.motion_status = BOARD_MOTION_FAULT;
    board_ctx.motion_finished_ms = now_ms;
}

// Checks for a new button press after debounce
static bool update_button(button_debounce_t *btn, uint64_t now_ms) {
    bool current_pressed = !gpio_get(btn->pin);

    if (current_pressed != btn->raw_pressed) {
        btn->raw_pressed = current_pressed;
        btn->last_raw_change_ms = now_ms;
    }

    if ((now_ms - btn->last_raw_change_ms) >= button_debounce_ms) {
        if (btn->stable_pressed != btn->raw_pressed) {
            btn->stable_pressed = btn->raw_pressed;
            if (btn->stable_pressed) {
                return true;
            }
        }
    }

    return false;
}

// Updates LED1 based on current pattern
static void update_led(uint64_t now_ms) {
    uint64_t elapsed = now_ms - board_ctx.led_pattern_started_ms;
    bool led_on = false;

    switch (board_ctx.led_pattern) {
        case BOARD_LED_OFF:
            led_on = false;
            break;

        case BOARD_LED_SOLID:
            led_on = true;
            break;

        case BOARD_LED_BLINK_WAIT: {
            uint64_t phase = (elapsed / wait_blink_half_period_ms) % 2u;
            led_on = (phase == 0u);
            break;
        }

        case BOARD_LED_BLINK_MISSED_FIVE: {
            uint64_t half_periods = elapsed / missed_blink_half_period_ms;
            uint64_t max_active_half_periods = (uint64_t)(missed_blink_target_count * 2u - 1u);
            if (half_periods < max_active_half_periods) {
                led_on = ((half_periods % 2u) == 0u);
            } else {
                led_on = false;
            }
            break;
        }
    }

    pwm_set_gpio_level(LED1_PIN, led_on ? DEFAULT_BRIGHTNESS : 0);
}

// Handles motor calibration and dispensing movements
static void update_motion(uint64_t now_ms) {
    if (board_ctx.motion_status != BOARD_MOTION_RUNNING) {
        return;
    }

    if ((now_ms - board_ctx.last_step_ms) < step_interval_ms) {
        return;
    }

    board_ctx.last_step_ms = now_ms;

    switch (board_ctx.motion_phase) {
        case MOTION_PHASE_NONE:
            finish_motion_fault(now_ms);
            break;

        case MOTION_PHASE_CALIB_SEEK_EDGE:
            if (board_ctx.phase_steps >= max_calib_steps) {
                finish_motion_fault(now_ms);
                return;
            }

            motor_step_once();
            board_ctx.phase_steps++;

            if (opto_falling_edge) {
                opto_falling_edge = false;
                if (board_ctx.phase_steps >= 20u) {
                    board_ctx.phase_steps = 0u;
                    board_ctx.motion_phase = MOTION_PHASE_CALIB_MEASURE_REV;
                }
            }
            break;

        case MOTION_PHASE_CALIB_MEASURE_REV:
            if (board_ctx.phase_steps >= max_calib_steps) {
                finish_motion_fault(now_ms);
                return;
            }

            motor_step_once();
            board_ctx.phase_steps++;

            if (opto_falling_edge) {
                opto_falling_edge = false;
                if (board_ctx.phase_steps >= min_rev_steps) {
                    board_ctx.steps_per_revolution = board_ctx.phase_steps;
                    board_ctx.phase_steps = 0u;

                    if (home_offset_steps == 0u) {
                        board_ctx.current_wheel_steps = 0u;
                        board_ctx.is_calibrated = true;
                        finish_motion_done(now_ms);
                    } else {
                        board_ctx.target_phase_steps = home_offset_steps;
                        board_ctx.motion_phase = MOTION_PHASE_CALIB_APPLY_OFFSET;
                    }
                }
            }
            break;

        case MOTION_PHASE_CALIB_APPLY_OFFSET:
            if (board_ctx.phase_steps >= board_ctx.target_phase_steps) {
                board_ctx.current_wheel_steps = 0u;
                board_ctx.is_calibrated = true;
                finish_motion_done(now_ms);
                return;
            }

            motor_step_once();
            board_ctx.phase_steps++;

            if (board_ctx.phase_steps >= board_ctx.target_phase_steps) {
                board_ctx.current_wheel_steps = 0u;
                board_ctx.is_calibrated = true;
                finish_motion_done(now_ms);
            }
            break;

        case MOTION_PHASE_DISPENSE_MOVE:
            if (board_ctx.phase_steps >= board_ctx.target_phase_steps) {
                finish_motion_done(now_ms);
                return;
            }

            motor_step_once();
            board_ctx.phase_steps++;
            board_ctx.current_wheel_steps++;

            if (board_ctx.phase_steps >= board_ctx.target_phase_steps) {
                finish_motion_done(now_ms);
            }
            break;
    }
}

// Non-blocking EEPROM-commit-state machine
// Interrupts EEPROM writing in error mode
static void fail_eeprom_commit(void) {
    board_ctx.commit_step = COMMIT_STEP_IDLE;
    board_ctx.commit_status = BOARD_COMMIT_STATUS_IO_ERROR;
}

// Updates EEPROM-commit-state
static void update_eeprom_commit(uint64_t now_ms) {
    if (board_ctx.commit_status != BOARD_COMMIT_STATUS_PENDING) {
        return;
    }

    uint16_t slot_base = state_slot_addresses[board_ctx.target_slot_index];

    switch (board_ctx.commit_step) {
        case COMMIT_STEP_IDLE:
            break;

            // Clear the old commit marker before writing new data
        case COMMIT_STEP_INVALIDATE_START: {
            uint32_t invalid_marker = SNAPSHOT_COMMIT_INVALID;
            board_ctx.write_addr = (uint16_t)(slot_base + offsetof(EepromSnapshotRecord, commit_marker));
            board_ctx.write_offset = 0u;
            board_ctx.write_total = sizeof(invalid_marker);

            if (!eeprom_send_page_chunk(&board_ctx.write_addr, (const uint8_t *)&invalid_marker, &board_ctx.write_offset, board_ctx.write_total)) {
                fail_eeprom_commit();
                return;
            }
            board_ctx.eeprom_op_started_ms = now_ms;
            board_ctx.commit_step = COMMIT_STEP_INVALIDATE_WAIT;
            break;
        }

        case COMMIT_STEP_INVALIDATE_WAIT:
            if (eeprom_poll_ack_ready()) {
                board_ctx.write_addr = slot_base;
                board_ctx.write_offset = 0u;
                board_ctx.write_total = sizeof(EepromSnapshotRecord);
                board_ctx.commit_step = COMMIT_STEP_PAYLOAD_CHUNK;
            } else if ((now_ms - board_ctx.eeprom_op_started_ms) >= EEPROM_WRITE_TIMEOUT_MS) {
                fail_eeprom_commit();
            }
            break;

            // Write the EEPROM record in chunks
        case COMMIT_STEP_PAYLOAD_CHUNK:
            if (!eeprom_send_page_chunk(&board_ctx.write_addr, (const uint8_t *)&board_ctx.staging_record, &board_ctx.write_offset, board_ctx.write_total)) {
                fail_eeprom_commit();
                return;
            }
            board_ctx.eeprom_op_started_ms = now_ms;
            board_ctx.commit_step = COMMIT_STEP_PAYLOAD_WAIT;
            break;

        case COMMIT_STEP_PAYLOAD_WAIT:
            if (eeprom_poll_ack_ready()) {
                if (board_ctx.write_offset < board_ctx.write_total) {
                    board_ctx.commit_step = COMMIT_STEP_PAYLOAD_CHUNK;
                } else {
                    board_ctx.commit_step = COMMIT_STEP_MARKER_START;
                }
            } else if ((now_ms - board_ctx.eeprom_op_started_ms) >= EEPROM_WRITE_TIMEOUT_MS) {
                fail_eeprom_commit();
            }
            break;

            // Write the valid commit marker last
        case COMMIT_STEP_MARKER_START: {
            uint32_t valid_marker = SNAPSHOT_COMMIT_VALID;
            board_ctx.write_addr = (uint16_t)(slot_base + offsetof(EepromSnapshotRecord, commit_marker));
            board_ctx.write_offset = 0u;
            board_ctx.write_total = sizeof(valid_marker);

            if (!eeprom_send_page_chunk(&board_ctx.write_addr, (const uint8_t *)&valid_marker, &board_ctx.write_offset, board_ctx.write_total)) {
                fail_eeprom_commit();
                return;
            }
            board_ctx.eeprom_op_started_ms = now_ms;
            board_ctx.commit_step = COMMIT_STEP_MARKER_WAIT;
            break;
        }

        case COMMIT_STEP_MARKER_WAIT:
            if (eeprom_poll_ack_ready()) {
                board_ctx.commit_step = COMMIT_STEP_VERIFY;
            } else if ((now_ms - board_ctx.eeprom_op_started_ms) >= EEPROM_WRITE_TIMEOUT_MS) {
                fail_eeprom_commit();
            }
            break;

            // Read the record back and check its validity
        case COMMIT_STEP_VERIFY: {
            EepromSnapshotRecord verify_rec;
            if (!eeprom_read_raw(slot_base, (uint8_t *)&verify_rec, sizeof(verify_rec))) {
                fail_eeprom_commit();
                return;
            }
            if (!is_record_valid(&verify_rec)) {
                fail_eeprom_commit();
                return;
            }
            if (verify_rec.payload.sequence_number != board_ctx.staging_record.payload.sequence_number) {
                fail_eeprom_commit();
                return;
            }

            board_ctx.active_slot_index = (int8_t)board_ctx.target_slot_index;
            board_ctx.commit_step = COMMIT_STEP_IDLE;
            board_ctx.commit_status = BOARD_COMMIT_STATUS_COMMITTED;
            break;
        }
    }
}

// --- Public API ---

// Initializes all dispenser board hardware
void board_init(void) {
    init_button_pin(SW0_PIN);
    init_button_pin(SW1_PIN);
    init_button_pin(SW2_PIN);

    init_leds_pwm();

    const uint motor_pins[4] = {IN1_PIN, IN2_PIN, IN3_PIN, IN4_PIN};
    for (int i = 0; i < 4; i++) {
        gpio_init(motor_pins[i]);
        gpio_set_dir(motor_pins[i], GPIO_OUT);
        gpio_put(motor_pins[i], 0);
    }

    gpio_init(OPTO_PIN);
    gpio_set_dir(OPTO_PIN, GPIO_IN);
    gpio_pull_up(OPTO_PIN);
    opto_falling_edge = false;

    gpio_init(PIEZO_PIN);
    gpio_set_dir(PIEZO_PIN, GPIO_IN);
    gpio_pull_up(PIEZO_PIN);
    piezo_armed_irq = false;
    piezo_impact_irq = false;

    gpio_set_irq_enabled_with_callback(OPTO_PIN, GPIO_IRQ_EDGE_FALL, true, &board_gpio_irq_handler);
    gpio_set_irq_enabled(PIEZO_PIN, GPIO_IRQ_EDGE_FALL, true);

    // EEPROM I2C0
    i2c_init(EEPROM_I2C_ID, EEPROM_BAUD_RATE);
    gpio_set_function(EEPROM_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(EEPROM_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(EEPROM_SDA_PIN);
    gpio_pull_up(EEPROM_SCL_PIN);

    bool sw0_initial = !gpio_get(SW0_PIN);
    board_ctx.sw0 = (button_debounce_t){
        .pin = SW0_PIN,
        .raw_pressed = sw0_initial,
        .stable_pressed = sw0_initial,
        .last_raw_change_ms = 0u
    };

    bool sw1_initial = !gpio_get(SW1_PIN);
    board_ctx.sw1 = (button_debounce_t){
        .pin = SW1_PIN,
        .raw_pressed = sw1_initial,
        .stable_pressed = sw1_initial,
        .last_raw_change_ms = 0u
    };

    board_ctx.pending_calibrate = false;
    board_ctx.pending_start = false;
    board_ctx.led_pattern = BOARD_LED_OFF;
    board_ctx.led_pattern_started_ms = 0u;

    board_ctx.step_index = 7u;
    board_ctx.steps_per_revolution = 0u;
    board_ctx.current_wheel_steps = 0u;
    board_ctx.is_calibrated = false;
    board_ctx.motion_status = BOARD_MOTION_IDLE;
    board_ctx.motion_phase = MOTION_PHASE_NONE;
    board_ctx.last_step_ms = 0u;
    board_ctx.phase_steps = 0u;
    board_ctx.target_phase_steps = 0u;
    board_ctx.motion_finished_ms = 0u;

    board_ctx.pill_armed = false;
    board_ctx.armed_event_id = 0u;
    board_ctx.release_point_reached = false;

    board_ctx.active_slot_index = -1;
    board_ctx.commit_status = BOARD_COMMIT_STATUS_IDLE;
    board_ctx.commit_step = COMMIT_STEP_IDLE;
    board_ctx.target_slot_index = 0u;
}

// Updates timed operations, buttons, LEDs and State Machine
void board_tick(uint64_t now_ms) {
    if (update_button(&board_ctx.sw0, now_ms)) {
        board_ctx.pending_calibrate = true;
    }
    if (update_button(&board_ctx.sw1, now_ms)) {
        board_ctx.pending_start = true;
    }

    update_motion(now_ms);
    update_eeprom_commit(now_ms);
    update_led(now_ms);
}

// Returns latest button press that was not handled
BoardButtonPress board_take_button_press(void) {
    if (board_ctx.pending_calibrate) {
        board_ctx.pending_calibrate = false;
        return BOARD_BUTTON_CALIBRATE;
    }
    if (board_ctx.pending_start) {
        board_ctx.pending_start = false;
        return BOARD_BUTTON_START;
    }
    return BOARD_BUTTON_NONE;
}

// Updates LED1
void board_set_led(BoardLedPattern pattern, uint64_t now_ms) {
    if (pattern == BOARD_LED_BLINK_MISSED_FIVE && board_ctx.led_pattern == BOARD_LED_BLINK_MISSED_FIVE) {
        return;
    }

    if (board_ctx.led_pattern != pattern) {
        board_ctx.led_pattern = pattern;
        board_ctx.led_pattern_started_ms = now_ms;
    }

    update_led(now_ms);
}

// Starts calibration or dispensing movement
BoardMotionStartResult board_start_motion(BoardMotionKind motion_kind, uint8_t target_slot, uint64_t now_ms) {
    if (board_ctx.motion_status == BOARD_MOTION_RUNNING) {
        return BOARD_MOTION_BUSY;
    }

    if (motion_kind == BOARD_MOTION_CALIBRATE) {
        if (target_slot != 0u) {
            return BOARD_MOTION_REJECTED;
        }
        opto_falling_edge = false;
        board_ctx.is_calibrated = false;
        board_ctx.phase_steps = 0u;
        board_ctx.target_phase_steps = 0u;
        board_ctx.last_step_ms = now_ms;
        board_ctx.motion_phase = MOTION_PHASE_CALIB_SEEK_EDGE;
        board_ctx.motion_status = BOARD_MOTION_RUNNING;
        return BOARD_MOTION_ACCEPTED;
    }

    if (motion_kind == BOARD_MOTION_DISPENSE) {
        if (!board_ctx.is_calibrated || target_slot < 1u || target_slot > 7u) {
            return BOARD_MOTION_REJECTED;
        }

        uint32_t target_wheel_steps = ((uint32_t)target_slot * board_ctx.steps_per_revolution) / total_compartments;
        if (target_wheel_steps <= board_ctx.current_wheel_steps) {
            return BOARD_MOTION_REJECTED;
        }

        board_ctx.phase_steps = 0u;
        board_ctx.target_phase_steps = target_wheel_steps - board_ctx.current_wheel_steps;
        board_ctx.last_step_ms = now_ms;
        board_ctx.motion_phase = MOTION_PHASE_DISPENSE_MOVE;
        board_ctx.motion_status = BOARD_MOTION_RUNNING;
        return BOARD_MOTION_ACCEPTED;
    }

    return BOARD_MOTION_REJECTED;
}

// Returns motor status
BoardMotionStatus board_motion_status(void) {
    return board_ctx.motion_status;
}

// Stops ongoing movement immediately
void board_stop_motion(void) {
    motor_coils_off();
    board_ctx.motion_phase = MOTION_PHASE_NONE;
    board_ctx.motion_status = BOARD_MOTION_IDLE;
}

// Arms the piezo sensor to detect a falling pill
void board_arm_pill_detection(uint64_t event_id, uint64_t now_ms) {
    (void)now_ms;
    piezo_armed_irq = false;
    piezo_impact_irq = false;

    board_ctx.armed_event_id = event_id;
    board_ctx.release_point_reached = false;
    board_ctx.pill_armed = true;

    piezo_armed_irq = true;
}

// Checks if a pill has been detected, no detection or an error has occurred
BoardPillStatus board_poll_pill_detection(uint64_t event_id, uint64_t now_ms) {
    if (!board_ctx.pill_armed || board_ctx.armed_event_id != event_id) {
        return BOARD_PILL_FAULT;
    }

    if (piezo_impact_irq) {
        piezo_armed_irq = false;
        board_ctx.pill_armed = false;
        return BOARD_PILL_DETECTED;
    }

    if (board_ctx.motion_status == BOARD_MOTION_FAULT) {
        piezo_armed_irq = false;
        board_ctx.pill_armed = false;
        return BOARD_PILL_FAULT;
    }

    if (board_ctx.release_point_reached) {
        if ((now_ms - board_ctx.motion_finished_ms) >= pill_window_ms) {
            piezo_armed_irq = false;
            board_ctx.pill_armed = false;
            return BOARD_PILL_MISSED;
        }
    }

    return BOARD_PILL_PENDING;
}

// --- Persistence API (EEPROM) ---

// Loads latest valid snapshot from EEPROM
BoardLoadResult board_load_state(PersistentSnapshot *out_snapshot) {
    if (out_snapshot == NULL) {
        return BOARD_STATE_IO_ERROR;
    }
    if (board_ctx.commit_status == BOARD_COMMIT_STATUS_PENDING) {
        return BOARD_STATE_IO_ERROR;
    }

    EepromSnapshotRecord recs[2];
    bool valid[2] = { false, false };
    bool erased[2] = { false, false };

    for (uint8_t i = 0u; i < 2u; i++) {
        if (!eeprom_read_raw(state_slot_addresses[i], (uint8_t *)&recs[i], sizeof(EepromSnapshotRecord))) {
            return BOARD_STATE_IO_ERROR;
        }
        erased[i] = is_buffer_erased_ff((const uint8_t *)&recs[i], sizeof(EepromSnapshotRecord));
        if (!erased[i]) {
            valid[i] = is_record_valid(&recs[i]);
        }
    }

    if (valid[0] && valid[1]) {
        uint8_t chosen = (recs[1].payload.sequence_number >= recs[0].payload.sequence_number) ? 1u : 0u;
        *out_snapshot = recs[chosen].payload;
        board_ctx.active_slot_index = (int8_t)chosen;
        return BOARD_STATE_VALID;
    }

    if (valid[0]) {
        *out_snapshot = recs[0].payload;
        board_ctx.active_slot_index = 0;
        return BOARD_STATE_VALID;
    }

    if (valid[1]) {
        *out_snapshot = recs[1].payload;
        board_ctx.active_slot_index = 1;
        return BOARD_STATE_VALID;
    }

    board_ctx.active_slot_index = -1;

    if (erased[0] && erased[1]) {
        return BOARD_STATE_UNINITIALIZED;
    }

    return BOARD_STATE_CORRUPT;
}

// Starts writing a new snapshot into EEPROM
BoardCommitStartResult board_begin_state_commit(const PersistentSnapshot *snapshot) {
    if (snapshot == NULL) {
        return BOARD_COMMIT_IO_ERROR;
    }
    if (board_ctx.commit_status == BOARD_COMMIT_STATUS_PENDING) {
        return BOARD_COMMIT_BUSY;
    }

    // Always choose the slot that is not a currently active valid slot
    if (board_ctx.active_slot_index == 0) {
        board_ctx.target_slot_index = 1u;
    } else {
        board_ctx.target_slot_index = 0u;
    }

    memset(&board_ctx.staging_record, 0, sizeof(EepromSnapshotRecord));
    board_ctx.staging_record.magic = SNAPSHOT_SLOT_MAGIC;
    board_ctx.staging_record.commit_marker = SNAPSHOT_COMMIT_INVALID; // Write as valid last
    board_ctx.staging_record.payload_size = sizeof(PersistentSnapshot);
    board_ctx.staging_record.payload = *snapshot;
    board_ctx.staging_record.crc16 = compute_crc16((const uint8_t *)&board_ctx.staging_record.payload, sizeof(PersistentSnapshot));

    board_ctx.commit_status = BOARD_COMMIT_STATUS_PENDING;
    board_ctx.commit_step = COMMIT_STEP_INVALIDATE_START;
    return BOARD_COMMIT_ACCEPTED;
}

// Returns the status of the ongoing EEPROM write
BoardCommitStatus board_state_commit_status(void) {
    return board_ctx.commit_status;
}