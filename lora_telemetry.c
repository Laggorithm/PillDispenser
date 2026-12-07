#include "lora_telemetry.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"
#include <stdbool.h>

#define RX_LINE_MAX      160
#define CMD_MAX          128
#define PAYLOAD_MAX       64
#define JOIN_TIMEOUT_MS 25000u  // >= 20s needed for AT+JOIN
#define CMD_TIMEOUT_MS   5000u
#define RETRY_DELAY_MS   5000u

// Required internal state and helpers
static char pending_command[CMD_MAX];
static uint32_t command_deadline_ms = 0;
static uint32_t next_retry_at_ms = 0;
static bool joined = false;
static TelemetryEvent event_queue[TELEMETRY_QUEUE_SIZE];

// Queue and state variables
static int queue_count = 0;
static TelemetryConfig cfg;
static int join_step = 0; // 0=AT, 1=MODE, 2=APPKEY, 3=CLASS, 4=PORT, 5=JOIN, 6=DONE
static bool sending_msg = false;
static bool saw_join_addr = false;
static int fail_count = 0;
static bool had_overflow = false;
static char rx_line[RX_LINE_MAX];
static int rx_pos = 0;
static char diag_msg[TELEMETRY_DIAG_MAX];

static void set_diag(const char *text) {
    snprintf(diag_msg, sizeof(diag_msg), "%s", text ? text : "");

    // Hide APPKEY if it ever appears in diagnostics
    if (cfg.appkey[0] != '\0') {
        char *p = strstr(diag_msg, cfg.appkey);
        size_t len = strlen(cfg.appkey);
        while (p != NULL) {
            for (size_t i = 0; i < len && p[i] != '\0'; i++) {
                p[i] = '*';
            }
            p = strstr(p + len, cfg.appkey);
        }
    }
}

static const char *event_name(EventType type) {
    if (type == EVENT_BOOT) return "BOOT";
    if (type == EVENT_DISPENSED) return "DISPENSED";
    if (type == EVENT_MISSED) return "MISSED";
    if (type == EVENT_EMPTY) return "EMPTY";
    if (type == EVENT_INTERRUPTED_TURN) return "INTERRUPTED_TURN";
    return "INVALID";
}

static bool valid_event_type(EventType type) {
    return (type == EVENT_BOOT ||
            type == EVENT_DISPENSED ||
            type == EVENT_MISSED ||
            type == EVENT_EMPTY ||
            type == EVENT_INTERRUPTED_TURN);
}

// Required internal helper: builds payload "1,<event_id>,<event_type>,<remaining_slots>"
static int encode_event(const TelemetryEvent *event) {
    // UNKNOWN: confirm whether <event_type> on wire is text name or numeric code
    static char out[PAYLOAD_MAX];
    int n = snprintf(out, sizeof(out), "1,%lu,%s,%lu",
                     (unsigned long)event->event_id,
                     event_name(event->event_type),
                     (unsigned long)event->remaining_slots);
    if (n <= 0 || n >= (int)sizeof(out)) {
        return -1;
    }
    if (cfg.max_payload_len > 0 && (size_t)n > cfg.max_payload_len) {
        return -2;
    }
    return n;
}

static bool add_to_queue(TelemetryEvent event) {
    if (queue_count >= TELEMETRY_QUEUE_SIZE) {
        had_overflow = true;
        set_diag("Queue full");
        return false;
    }
    event_queue[queue_count] = event;
    queue_count++;
    return true;
}

static void remove_front_event(void) {
    if (queue_count <= 0) return;
    for (int i = 1; i < queue_count; i++) {
        event_queue[i - 1] = event_queue[i];
    }
    queue_count--;
}

static void write_cmd(const char *cmd, uint32_t now_ms, uint32_t timeout_ms, bool is_msg) {
    snprintf(pending_command, sizeof(pending_command), "%s", cmd);
    command_deadline_ms = now_ms + timeout_ms;
    sending_msg = is_msg;
    saw_join_addr = false;

    if (cfg.uart != NULL) {
        uart_puts(cfg.uart, pending_command);
        uart_puts(cfg.uart, "\r\n");
    }

    if (strncmp(cmd, "AT+KEY=APPKEY", 13) == 0) {
        set_diag("Sent AT+KEY=APPKEY,<REDACTED>");
    } else {
        set_diag("Sent AT command");
    }
}

static void start_retry(uint32_t now_ms, uint32_t delay_ms, const char *reason) {
    pending_command[0] = '\0';
    sending_msg = false;
    next_retry_at_ms = now_ms + delay_ms;
    fail_count++;
    set_diag(reason);
}

static void send_next_setup_cmd(uint32_t now_ms) {
    char cmd[CMD_MAX];
    if (join_step == 0) {
        write_cmd("AT", now_ms, CMD_TIMEOUT_MS, false);
    } else if (join_step == 1) {
        write_cmd("AT+MODE=LWOTAA", now_ms, CMD_TIMEOUT_MS, false);
    } else if (join_step == 2) {
        snprintf(cmd, sizeof(cmd), "AT+KEY=APPKEY,\"%s\"", cfg.appkey);
        write_cmd(cmd, now_ms, CMD_TIMEOUT_MS, false);
    } else if (join_step == 3) {
        write_cmd("AT+CLASS=A", now_ms, CMD_TIMEOUT_MS, false);
    } else if (join_step == 4) {
        write_cmd("AT+PORT=8", now_ms, CMD_TIMEOUT_MS, false);
    } else if (join_step == 5) {
        write_cmd("AT+JOIN", now_ms, JOIN_TIMEOUT_MS, false);
    }
}

static uint32_t get_no_band_ms(const char *line) {
    const char *p = strstr(line, "No band in");
    if (p == NULL) return 0;
    p += strlen("No band in");
    while (*p == ' ') p++;
    return (uint32_t)strtoul(p, NULL, 10);
}

// Required internal helper: handles one received AT line
static void handle_at_line(const char *line, uint32_t now_ms) {
    if (line == NULL || line[0] == '\0') return;

    // Ignore modem echo so echo is never shown in diagnostics
    if (pending_command[0] != '\0' && strcmp(line, pending_command) == 0) {
        return;
    }

    uint32_t band_ms = get_no_band_ms(line);
    if (band_ms > 0) {
        start_retry(now_ms, band_ms + 100u, "No band; waiting");
        return;
    }

    if (strstr(line, "modem is busy") != NULL) {
        start_retry(now_ms, RETRY_DELAY_MS, "Modem busy; retrying");
        return;
    }

    if (strstr(line, "Please join network first") != NULL) {
        joined = false;
        join_step = 5;
        start_retry(now_ms, RETRY_DELAY_MS, "Not joined; retrying JOIN");
        return;
    }

    if (sending_msg) {
        if (strstr(line, "+MSG: Done") != NULL) {
            remove_front_event();
            pending_command[0] = '\0';
            sending_msg = false;
            fail_count = 0;
            set_diag("Message sent (+MSG: Done)");
        } else if (strstr(line, "+MSG: Length error") != NULL || strstr(line, "ERROR") != NULL) {
            // Keep event at front so retry uses the same event_id
            start_retry(now_ms, RETRY_DELAY_MS, "Message error; will retry");
        }
        return;
    }

    if (join_step == 0 && strstr(line, "+AT: OK") != NULL) {
        join_step = 1;
        pending_command[0] = '\0';
    } else if (join_step == 1 && strstr(line, "+MODE: LWOTAA") != NULL) {
        join_step = 2;
        pending_command[0] = '\0';
    } else if (join_step == 2 && strstr(line, "+KEY: APPKEY") != NULL) {
        join_step = 3;
        pending_command[0] = '\0';
    } else if (join_step == 3 && strstr(line, "+CLASS: A") != NULL) {
        join_step = 4;
        pending_command[0] = '\0';
    } else if (join_step == 4 && strstr(line, "+PORT: 8") != NULL) {
        join_step = 5;
        pending_command[0] = '\0';
    } else if (join_step == 5) {
        if (strstr(line, "+JOIN: Joined already") != NULL) {
            joined = true;
            join_step = 6;
            pending_command[0] = '\0';
            fail_count = 0;
            set_diag("Joined already");
        } else if (strstr(line, "NetID") != NULL || strstr(line, "DevAddr") != NULL) {
            saw_join_addr = true;
            set_diag("JOIN address received");
        } else if (strstr(line, "+JOIN: Done") != NULL && saw_join_addr) {
            joined = true;
            join_step = 6;
            pending_command[0] = '\0';
            fail_count = 0;
            set_diag("JOIN complete");
        } else if (strstr(line, "+JOIN: Join failed") != NULL || strstr(line, "ERROR") != NULL) {
            joined = false;
            start_retry(now_ms, RETRY_DELAY_MS, "JOIN failed; retrying");
        }
    }
}

static void read_uart_chars(uint32_t now_ms) {
    if (cfg.uart == NULL) return;

    // Only loops while UART has bytes ready in its hardware FIFO
    while (uart_is_readable(cfg.uart)) {
        char ch = (char)uart_getc(cfg.uart);
        if (ch == '\r') {
            continue;
        }
        if (ch == '\n') {
            rx_line[rx_pos] = '\0';
            handle_at_line(rx_line, now_ms);
            rx_pos = 0;
        } else if (rx_pos < RX_LINE_MAX - 1) {
            rx_line[rx_pos] = ch;
            rx_pos++;
        } else {
            rx_pos = 0;
        }
    }
}

void telemetry_init(const TelemetryConfig *config, uint32_t now_ms) {
    memset(&cfg, 0, sizeof(cfg));
    memset(event_queue, 0, sizeof(event_queue));
    pending_command[0] = '\0';
    command_deadline_ms = 0;
    next_retry_at_ms = now_ms;
    joined = false;
    queue_count = 0;
    join_step = 0;
    sending_msg = false;
    saw_join_addr = false;
    fail_count = 0;
    had_overflow = false;
    rx_pos = 0;

    if (config != NULL) {
        cfg = *config;
    }
    if (cfg.uart == NULL) {
        cfg.uart = uart1;
        cfg.tx_pin = 4;
        cfg.rx_pin = 5;
    }
    if (cfg.baudrate == 0) {
        cfg.baudrate = 9600;
    }
    if (cfg.max_payload_len == 0) {
        // UNKNOWN: check active region/DR max payload size
        cfg.max_payload_len = 51;
    }

    uart_init(cfg.uart, cfg.baudrate);
    gpio_set_function(cfg.tx_pin, GPIO_FUNC_UART);
    gpio_set_function(cfg.rx_pin, GPIO_FUNC_UART);
    uart_set_format(cfg.uart, 8, 1, UART_PARITY_NONE);
    uart_set_fifo_enabled(cfg.uart, true);

    set_diag("Initialized");

    if (cfg.had_interrupted_turn) {
        TelemetryEvent ev;
        // UNKNOWN: check event_id numbering with EEPROM
        ev.event_id = cfg.last_committed_id + 1u;
        ev.cycle_id = cfg.last_committed_cycle;
        ev.event_type = EVENT_INTERRUPTED_TURN;
        ev.completed_moves = cfg.last_committed_moves;
        ev.remaining_slots = cfg.remaining_slots;
        add_to_queue(ev);
    }
}

void telemetry_tick(uint32_t now_ms) {
    read_uart_chars(now_ms);

    // If waiting on a command, check for timeout so late replies don't match next command
    if (pending_command[0] != '\0') {
        if ((int32_t)(now_ms - command_deadline_ms) >= 0) {
            // UNKNOWN: check if timed-out AT+MSG should stay queued or be dropped
            start_retry(now_ms, RETRY_DELAY_MS, "Command timeout; resynced");
        }
        return;
    }

    // Wait until retry timer expires
    if ((int32_t)(now_ms - next_retry_at_ms) < 0) {
        return;
    }

    // Step through JOIN setup first
    if (!joined) {
        send_next_setup_cmd(now_ms);
        return;
    }

    // Send one queued event at a time
    if (queue_count > 0) {
        TelemetryEvent ev = event_queue[0];
        int encoded_len = encode_event(&ev);
        if (encoded_len < 0) {
            remove_front_event();
            fail_count++;
            set_diag("Payload too long; dropped event");
            return;
        }

        char payload[PAYLOAD_MAX];
        snprintf(payload, sizeof(payload), "1,%lu,%s,%lu",
                 (unsigned long)ev.event_id,
                 event_name(ev.event_type),
                 (unsigned long)ev.remaining_slots);

        char cmd[CMD_MAX];
        snprintf(cmd, sizeof(cmd), "AT+MSG=\"%s\"", payload);
        write_cmd(cmd, now_ms, CMD_TIMEOUT_MS, true);
    }
}

EnqueueResult telemetry_enqueue(TelemetryEvent event) {
    if (!valid_event_type(event.event_type)) {
        return ENQUEUE_INVALID_EVENT;
    }
    if (encode_event(&event) == -2) {
        // UNKNOWN: check if oversized payload should return INVALID_EVENT
        return ENQUEUE_INVALID_EVENT;
    }
    if (!add_to_queue(event)) {
        return ENQUEUE_QUEUE_FULL;
    }
    return ENQUEUE_QUEUED;
}

TelemetryStatus telemetry_status(void) {
    if (fail_count >= 3 || had_overflow) {
        // UNKNOWN: confirm exact DEGRADED threshold
        return STATUS_DEGRADED;
    }
    if (!joined) {
        return STATUS_CONNECTING;
    }
    return STATUS_READY;
}

const char *telemetry_get_diag(void) {
    return diag_msg;
}