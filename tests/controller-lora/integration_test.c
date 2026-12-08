#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "dispenser_board.h"
#include "dispenser_controller.h"
#include "lora_telemetry.h"

#define TEST_APPKEY "00000000000000000000000000000000"

static struct {
    BoardButtonPress button;
    BoardLedPattern led;
    BoardMotionStatus motion;
    BoardPillDetection hit;
    uint64_t armed_id;
    unsigned moves, flashes, stops;
    bool invalid_call;
} board;

static struct {
    const char *rx;
    char tx[160];
    unsigned commands;
    unsigned pin_mask;
    bool invalid_config;
} modem;

static uart_inst_t mock_uart;
uart_inst_t *uart1 = &mock_uart;
static unsigned failures;
static unsigned passed;

#define CHECK(condition, message) do { \
    if (!(condition)) { \
        printf("FAIL: %s (%s:%d)\n", (message), __func__, __LINE__); \
        printf("  Last UART TX: %s | LoRa status: %d | diag: %s\n", \
               modem.tx, (int)telemetry_status(), telemetry_get_diag()); \
        printf("  Moves: %u | stops: %u | motion: %d | LED: %d | flashes: %u\n", \
               board.moves, board.stops, (int)board.motion, (int)board.led, board.flashes); \
        ++failures; \
        return; \
    } \
} while (0)

void board_init(void) { memset(&board, 0, sizeof board); }
void board_tick(uint64_t now_ms) { (void)now_ms; }

BoardButtonPress board_take_button_press(void)
{
    BoardButtonPress button = board.button;
    board.button = BOARD_BUTTON_NONE;
    return button;
}

void board_set_led(BoardLedPattern pattern, uint64_t now_ms)
{
    (void)now_ms;
    if (pattern == BOARD_LED_SOLID && board.led == BOARD_LED_OFF) {
        ++board.flashes;
    }
    board.led = pattern;
}

BoardMotionStartResult board_start_motion(BoardMotionKind kind, uint8_t slot, uint64_t now_ms)
{
    (void)now_ms;
    if (board.motion == BOARD_MOTION_RUNNING) {
        board.invalid_call = true;
        return BOARD_MOTION_BUSY;
    }
    if (kind == BOARD_MOTION_DISPENSE) {
        board.invalid_call |= !board.armed_id || slot != ++board.moves;
    } else {
        board.invalid_call |= slot != 0;
        board.moves = 0;
    }
    board.motion = BOARD_MOTION_RUNNING;
    return BOARD_MOTION_ACCEPTED;
}

BoardMotionStatus board_motion_status(void) { return board.motion; }
void board_stop_motion(void) { ++board.stops; board.motion = BOARD_MOTION_IDLE; }

void board_arm_pill_detection(uint64_t event_id, uint64_t now_ms)
{
    (void)now_ms;
    board.armed_id = event_id;
    board.hit = BOARD_PILL_PENDING;
}

BoardPillDetection board_poll_pill_detection(uint64_t event_id, uint64_t now_ms)
{
    (void)now_ms;
    if (event_id != board.armed_id) {
        board.invalid_call = true;
        return BOARD_PILL_FAULT;
    }
    return board.hit;
}

void uart_init(uart_inst_t *uart, uint baud)
{
    modem.invalid_config |= uart != uart1 || baud != 9600;
}

void gpio_set_function(uint pin, uint function)
{
    if ((pin != 4 && pin != 5) || function != GPIO_FUNC_UART) {
        modem.invalid_config = true;
    } else {
        modem.pin_mask |= 1u << pin;
    }
}

void uart_set_format(uart_inst_t *uart, uint bits, uint stops, uint parity)
{
    modem.invalid_config |= uart != uart1 || bits != 8 || stops != 1 || parity != UART_PARITY_NONE;
}

void uart_set_fifo_enabled(uart_inst_t *uart, bool enabled)
{
    modem.invalid_config |= uart != uart1 || !enabled;
}

void uart_puts(uart_inst_t *uart, const char *text)
{
    modem.invalid_config |= uart != uart1;
    if (strcmp(text, "\r\n") == 0) {
        return;
    }
    ++modem.commands;
    if (strncmp(text, "AT+KEY=", 7) == 0) {
        modem.invalid_config |= strcmp(text, "AT+KEY=APPKEY,\"" TEST_APPKEY "\"") != 0;
        text = "AT+KEY=APPKEY,<redacted>";
    }
    snprintf(modem.tx, sizeof modem.tx, "%s", text);
    printf("UART TX: %s\n", modem.tx);
}

bool uart_is_readable(uart_inst_t *uart)
{
    modem.invalid_config |= uart != uart1;
    return *modem.rx != '\0';
}

char uart_getc(uart_inst_t *uart)
{
    modem.invalid_config |= uart != uart1;
    return *modem.rx++;
}

static void reset_test(void)
{
    const TelemetryConfig config = { .appkey = TEST_APPKEY };
    memset(&modem, 0, sizeof modem);
    modem.rx = "";
    telemetry_init(&config, 0);
    controller_init(0);
}

static void reply(const char *line, uint64_t now_ms)
{
    modem.rx = line;
    controller_tick(now_ms);
}

static bool expect_command(const char *line, uint64_t now_ms, const char *expected)
{
    unsigned previous = modem.commands;
    reply(line, now_ms);
    if (modem.commands == previous + 1 && strcmp(modem.tx, expected) == 0) {
        return true;
    }
    printf("  At %" PRIu64 " ms expected UART TX: %s\n", now_ms, expected);
    return false;
}

static bool start_join(void)
{
    return expect_command("", 0, "AT")
        && expect_command("+AT: OK\r\n", 1, "AT+MODE=LWOTAA")
        && expect_command("+MODE: LWOTAA\r\n", 2, "AT+KEY=APPKEY,<redacted>")
        && expect_command("+KEY: APPKEY\r\n", 3, "AT+CLASS=A")
        && expect_command("+CLASS: A\r\n", 4, "AT+PORT=8")
        && expect_command("+PORT: 8\r\n", 5, "AT+JOIN");
}

static void start_cycle(void)
{
    board.button = BOARD_BUTTON_CALIBRATE;
    controller_tick(10);
    board.motion = BOARD_MOTION_DONE;
    controller_tick(11);
    board.button = BOARD_BUTTON_START;
    controller_tick(12);
}

static void test_full_cycle(void)
{
    puts("\nCASE: UART setup and seven-slot controller-to-LoRa flow");
    reset_test();
    CHECK(!modem.invalid_config && modem.pin_mask == ((1u << 4) | (1u << 5)), "UART1 configuration");
    CHECK(start_join(), "AT handshake and OTAA setup");
    CHECK(expect_command("+JOIN: NetID 000024 DevAddr 00\r\n+JOIN: Done\r\n", 6,
                         "AT+MSG=\"1,1,BOOT,7\""), "boot uplink after JOIN");
    reply("+MSG: Done\r\n", 7);
    board.button = BOARD_BUTTON_START;
    controller_tick(8);
    CHECK(board.motion == BOARD_MOTION_IDLE, "START ignored before calibration");
    start_cycle();
    controller_tick(30011);
    CHECK(board.moves == 0, "no dispense before 30-second deadline");

    for (unsigned slot = 1; slot <= 7; ++slot) {
        uint64_t now_ms = 12 + 30000 * slot;
        controller_tick(now_ms);
        CHECK(board.moves == slot && !board.invalid_call, "sequential slot with armed sensor");
        board.hit = slot == 7 ? BOARD_PILL_MISSED : BOARD_PILL_DETECTED;
        unsigned previous = modem.commands;
        controller_tick(now_ms + 1);
        CHECK(modem.commands == previous, "no result while motor is running");
        board.motion = BOARD_MOTION_DONE;
        controller_tick(now_ms + 2);
        char expected[64];
        snprintf(expected, sizeof expected, "AT+MSG=\"1,%u,%s,%u\"", slot + 1,
                 slot == 7 ? "MISSED" : "DISPENSED", 7 - slot);
        CHECK(expect_command("", now_ms + 3, expected), "dispense outcome and remaining slots");
        if (slot < 7) {
            reply("+MSG: Done\r\n", now_ms + 4);
        }
    }

    CHECK(expect_command("+MSG: Done\r\n", 210016, "AT+MSG=\"1,9,EMPTY,0\""), "empty event follows slot seven");
    reply("+MSG: Done\r\n", 210017);
    for (unsigned edge = 1; edge <= 10; ++edge) {
        controller_tick(210014 + edge * 250);
    }
    CHECK(board.flashes == 5 && board.led == BOARD_LED_BLINK_WAIT, "five flashes and return to waiting");
    CHECK(telemetry_status() == STATUS_READY, "telemetry remains joined");
    ++passed;
    puts("PASS: UART setup, BOOT, seven outcomes, EMPTY and LED sequence");
}

static void test_join_retry(void)
{
    puts("\nCASE: failed JOIN and retry");
    reset_test();
    CHECK(start_join(), "reach JOIN");
    unsigned previous = modem.commands;
    reply("+JOIN: Join failed\r\n", 6);
    controller_tick(5005);
    CHECK(modem.commands == previous && telemetry_status() == STATUS_CONNECTING, "no uplink before JOIN or during backoff");
    CHECK(expect_command("", 5006, "AT+JOIN"), "retry JOIN after backoff");
    CHECK(expect_command("+JOIN: Joined already\r\n", 5007, "AT+MSG=\"1,1,BOOT,7\""), "queued event sent after JOIN");
    ++passed;
    puts("PASS: JOIN retry preserves the pending boot event");
}

static void test_message_retry(void)
{
    puts("\nCASE: modem busy during uplink");
    reset_test();
    CHECK(start_join(), "reach JOIN");
    CHECK(expect_command("+JOIN: Joined already\r\n", 6, "AT+MSG=\"1,1,BOOT,7\""), "first boot transmission");
    unsigned previous = modem.commands;
    reply("+MSG: LoRaWAN modem is busy\r\n", 7);
    controller_tick(5006);
    CHECK(modem.commands == previous, "message backoff observed");
    CHECK(expect_command("", 5007, "AT+MSG=\"1,1,BOOT,7\""), "same event ID and payload on retry");
    reply("+MSG: Done\r\n", 5008);
    CHECK(modem.commands == previous + 1, "completed message leaves queue");
    ++passed;
    puts("PASS: retry preserves event ID and successful completion drains the queue");
}

static void test_motion_fault(void)
{
    puts("\nCASE: actuator fault with unavailable radio");
    reset_test();
    start_cycle();
    controller_tick(30012);
    CHECK(board.moves == 1, "motor starts while radio is unavailable");
    board.motion = BOARD_MOTION_FAULT;
    controller_tick(30013);
    controller_tick(60012);
    CHECK(board.stops == 1 && board.moves == 1 && board.led == BOARD_LED_OFF,
          "motor stops and does not advance again after fault");
    ++passed;
    puts("PASS: radio absence does not prevent scheduling; motor fault stops the cycle");
}

int main(void)
{
    test_full_cycle();
    test_join_retry();
    test_message_retry();
    test_motion_fault();
    printf("\nSummary: %u passed, %u failed\n", passed, failures);
    return failures ? 1 : 0;
}
