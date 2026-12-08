#include "dispenser_board.h"
#include "lora_telemetry.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"

enum {
    SW0_GPIO = 9,
    SW1_GPIO = 8,
    SW2_GPIO = 7,
    LED_GPIO = 21,
    PIEZO_GPIO = 27,
    OPTO_GPIO = 28,
    DEBOUNCE_MS = 30,
    BLINK_MS = 250,
    SIMULATED_CALIBRATION_MS = 1000,
    SIMULATED_DISPENSE_MS = 250,
    PIEZO_TEST_WINDOW_MS = 5000
};

typedef struct {
    uint pin;
    bool sampled_pressed;
    bool stable_pressed;
    uint64_t changed_at_ms;
} TestButton;

static TestButton sw0 = { .pin = SW0_GPIO };
static TestButton sw1 = { .pin = SW1_GPIO };
static TestButton sw2 = { .pin = SW2_GPIO };
static BoardButtonPress pending_button;
static BoardMotionStatus motion_status;
static BoardLedPattern led_pattern;
static uint64_t motion_end_ms, led_anchor_ms, test_window_end_ms;
static uint64_t armed_id;
static volatile bool piezo_edge;
static bool opto_high;
static char last_diag[TELEMETRY_DIAG_MAX];
static int last_telemetry_status = -1;

static void init_pull_up(uint pin)
{
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_IN);
    gpio_pull_up(pin);
}

static void init_button(TestButton *button)
{
    init_pull_up(button->pin);
    button->sampled_pressed = !gpio_get(button->pin);
    button->stable_pressed = button->sampled_pressed;
}

static bool button_pressed(TestButton *button, uint64_t now_ms)
{
    bool pressed = !gpio_get(button->pin);
    if (pressed != button->sampled_pressed) {
        button->sampled_pressed = pressed;
        button->changed_at_ms = now_ms;
    }
    if (pressed == button->stable_pressed || now_ms - button->changed_at_ms < DEBOUNCE_MS) {
        return false;
    }
    button->stable_pressed = pressed;
    return pressed;
}

static void piezo_irq(uint pin, uint32_t events)
{
    if (pin == PIEZO_GPIO && (events & GPIO_IRQ_EDGE_FALL)) {
        piezo_edge = true;
    }
}

void board_init(void)
{
    init_button(&sw0);
    init_button(&sw1);
    init_button(&sw2);
    init_pull_up(OPTO_GPIO);
    init_pull_up(PIEZO_GPIO);
    gpio_init(LED_GPIO);
    gpio_set_dir(LED_GPIO, GPIO_OUT);
    gpio_put(LED_GPIO, false);
    gpio_set_irq_enabled_with_callback(PIEZO_GPIO, GPIO_IRQ_EDGE_FALL, true, piezo_irq);
    opto_high = gpio_get(OPTO_GPIO);
    motion_status = BOARD_MOTION_IDLE;
    printf("[test-board] opto GP28 initial %s; SW0 calibrate, SW1 start, SW2 inject fault\n",
           opto_high ? "HIGH" : "LOW");
    puts("[test-board] motor outputs untouched; all motion is simulated");
}

void board_tick(uint64_t now_ms)
{
    if (button_pressed(&sw0, now_ms)) {
        pending_button = BOARD_BUTTON_CALIBRATE;
        puts("[test-board] SW0 pressed");
    }
    if (button_pressed(&sw1, now_ms)) {
        pending_button = BOARD_BUTTON_START;
        puts("[test-board] SW1 pressed");
    }
    if (button_pressed(&sw2, now_ms) && motion_status == BOARD_MOTION_RUNNING) {
        motion_status = BOARD_MOTION_FAULT;
        puts("[test-board] injected motion fault");
    }
    if (motion_status == BOARD_MOTION_RUNNING && now_ms >= motion_end_ms) {
        motion_status = BOARD_MOTION_DONE;
        puts("[test-board] simulated motion complete");
    }

    bool level = gpio_get(OPTO_GPIO);
    if (level != opto_high) {
        opto_high = level;
        printf("[test-board] opto GP28 %s\n", level ? "HIGH" : "LOW");
    }
    if (led_pattern == BOARD_LED_BLINK_WAIT) {
        gpio_put(LED_GPIO, ((now_ms - led_anchor_ms) / BLINK_MS) % 2 == 0);
    }

    int status = telemetry_status();
    const char *diag = telemetry_get_diag();
    if (status != last_telemetry_status || strcmp(last_diag, diag) != 0) {
        last_telemetry_status = status;
        snprintf(last_diag, sizeof last_diag, "%s", diag);
        printf("[radio] %s | %s\n", status == STATUS_READY ? "READY" :
               status == STATUS_CONNECTING ? "CONNECTING" : "DEGRADED", last_diag);
    }
}

BoardButtonPress board_take_button_press(void)
{
    BoardButtonPress button = pending_button;
    pending_button = BOARD_BUTTON_NONE;
    return button;
}

void board_set_led(BoardLedPattern pattern, uint64_t now_ms)
{
    led_pattern = pattern;
    led_anchor_ms = now_ms;
    gpio_put(LED_GPIO, pattern != BOARD_LED_OFF);
}

BoardMotionStartResult board_start_motion(BoardMotionKind kind, uint8_t slot, uint64_t now_ms)
{
    if (motion_status == BOARD_MOTION_RUNNING) {
        return BOARD_MOTION_BUSY;
    }
    motion_status = BOARD_MOTION_RUNNING;
    motion_end_ms = now_ms + (kind == BOARD_MOTION_CALIBRATE ?
        SIMULATED_CALIBRATION_MS : SIMULATED_DISPENSE_MS);
    if (kind == BOARD_MOTION_DISPENSE) {
        printf("[test-board] simulated slot %u; tap piezo within %u seconds\n",
               (unsigned)slot, PIEZO_TEST_WINDOW_MS / 1000u);
    } else {
        puts("[test-board] simulated calibration started");
    }
    return BOARD_MOTION_ACCEPTED;
}

BoardMotionStatus board_motion_status(void) { return motion_status; }

void board_stop_motion(void)
{
    motion_status = BOARD_MOTION_IDLE;
    armed_id = 0;
    puts("[test-board] simulated motion stopped");
}

void board_arm_pill_detection(uint64_t event_id, uint64_t now_ms)
{
    piezo_edge = false;
    armed_id = event_id;
    test_window_end_ms = now_ms + PIEZO_TEST_WINDOW_MS;
}

BoardPillDetection board_poll_pill_detection(uint64_t event_id, uint64_t now_ms)
{
    if (event_id != armed_id) {
        return BOARD_PILL_FAULT;
    }
    if (piezo_edge && now_ms <= test_window_end_ms) {
        printf("[test-board] real piezo edge GP27 id=%" PRIu64 "\n", event_id);
        return BOARD_PILL_DETECTED;
    }
    if (now_ms >= test_window_end_ms) {
        printf("[test-board] no piezo edge GP27 id=%" PRIu64 "\n", event_id);
        return BOARD_PILL_MISSED;
    }
    return BOARD_PILL_PENDING;
}
