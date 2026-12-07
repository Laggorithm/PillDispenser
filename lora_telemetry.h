#ifndef LORA_TELEMETRY_H
#define LORA_TELEMETRY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "hardware/uart.h"

#define TELEMETRY_QUEUE_SIZE 16
#define TELEMETRY_APPKEY_MAX 33
#define TELEMETRY_DIAG_MAX   128

typedef enum {
    EVENT_BOOT = 0,
    EVENT_DISPENSED,
    EVENT_MISSED,
    EVENT_EMPTY,
    EVENT_INTERRUPTED_TURN
} EventType;

typedef struct {
    uint32_t event_id;
    uint32_t cycle_id;
    EventType event_type;
    uint32_t completed_moves;
    uint32_t remaining_slots; // UNKNOWN: check if remaining_slots comes from dispenser/EEPROM
} TelemetryEvent;

typedef enum {
    ENQUEUE_QUEUED = 0,
    ENQUEUE_QUEUE_FULL,
    ENQUEUE_INVALID_EVENT
} EnqueueResult;

typedef enum {
    STATUS_CONNECTING = 0,
    STATUS_READY,
    STATUS_DEGRADED
} TelemetryStatus;

typedef struct {
    uart_inst_t *uart;            // uart1: GP4 TX, GP5 RX (J9)
    uint tx_pin;                  // 4
    uint rx_pin;                  // 5
    uint32_t baudrate;            // 9600
    char appkey[TELEMETRY_APPKEY_MAX];
    size_t max_payload_len;       // UNKNOWN: confirm active region/DR max payload (51 for EU868 DR0)
    bool had_interrupted_turn;    // True if reboot happened mid-turn
    uint32_t last_committed_id;   // Last committed event_id from EEPROM
    uint32_t last_committed_cycle;// Last committed cycle_id from EEPROM
    uint32_t last_committed_moves;// Last committed completed_moves from EEPROM
    uint32_t remaining_slots;     // UNKNOWN: initial remaining slot count
} TelemetryConfig;

void telemetry_init(const TelemetryConfig *config, uint32_t now_ms);
void telemetry_tick(uint32_t now_ms);
EnqueueResult telemetry_enqueue(TelemetryEvent event);
TelemetryStatus telemetry_status(void);
const char *telemetry_get_diag(void);

#endif