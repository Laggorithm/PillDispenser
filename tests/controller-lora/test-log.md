# Pills controller and LoRa integration test

**Result:** PASS

**Run time:** 2026-12-08 10:25:43 +02:00

The host build uses the project controller and LoRa source with simulated board and UART. It does not confirm physical wiring, real gateway delivery, or EEPROM behavior.

Run from PowerShell with: `pwsh -File .\tests\controller-lora\run.ps1`

### Compile controller

```text
```

### Link with real LoRa module and simulated hardware

```text
```

### Run integration and fault scenarios

```text

CASE: UART setup and seven-slot controller-to-LoRa flow
[controller] BOOT id=1 cycle=0 remaining=7
[controller] WAIT_CALIBRATION
UART TX: AT
UART TX: AT+MODE=LWOTAA
UART TX: AT+KEY=APPKEY,<redacted>
UART TX: AT+CLASS=A
UART TX: AT+PORT=8
UART TX: AT+JOIN
UART TX: AT+MSG="1,1,BOOT,7"
[controller] CALIBRATING
[controller] READY
[controller] DISPENSING
[controller] DISPENSED id=2 cycle=1 remaining=6
UART TX: AT+MSG="1,2,DISPENSED,6"
[controller] DISPENSED id=3 cycle=1 remaining=5
UART TX: AT+MSG="1,3,DISPENSED,5"
[controller] DISPENSED id=4 cycle=1 remaining=4
UART TX: AT+MSG="1,4,DISPENSED,4"
[controller] DISPENSED id=5 cycle=1 remaining=3
UART TX: AT+MSG="1,5,DISPENSED,3"
[controller] DISPENSED id=6 cycle=1 remaining=2
UART TX: AT+MSG="1,6,DISPENSED,2"
[controller] DISPENSED id=7 cycle=1 remaining=1
UART TX: AT+MSG="1,7,DISPENSED,1"
[controller] MISSED id=8 cycle=1 remaining=0
[controller] EMPTY id=9 cycle=1 remaining=0
UART TX: AT+MSG="1,8,MISSED,0"
UART TX: AT+MSG="1,9,EMPTY,0"
[controller] WAIT_CALIBRATION
PASS: UART setup, BOOT, seven outcomes, EMPTY and LED sequence

CASE: failed JOIN and retry
[controller] BOOT id=1 cycle=0 remaining=7
[controller] WAIT_CALIBRATION
UART TX: AT
UART TX: AT+MODE=LWOTAA
UART TX: AT+KEY=APPKEY,<redacted>
UART TX: AT+CLASS=A
UART TX: AT+PORT=8
UART TX: AT+JOIN
UART TX: AT+JOIN
UART TX: AT+MSG="1,1,BOOT,7"
PASS: JOIN retry preserves the pending boot event

CASE: modem busy during uplink
[controller] BOOT id=1 cycle=0 remaining=7
[controller] WAIT_CALIBRATION
UART TX: AT
UART TX: AT+MODE=LWOTAA
UART TX: AT+KEY=APPKEY,<redacted>
UART TX: AT+CLASS=A
UART TX: AT+PORT=8
UART TX: AT+JOIN
UART TX: AT+MSG="1,1,BOOT,7"
UART TX: AT+MSG="1,1,BOOT,7"
PASS: retry preserves event ID and successful completion drains the queue

CASE: actuator fault with unavailable radio
[controller] BOOT id=1 cycle=0 remaining=7
[controller] WAIT_CALIBRATION
UART TX: AT
[controller] CALIBRATING
[controller] READY
[controller] DISPENSING
[controller] FAULT: dispense motion failed
UART TX: AT
PASS: radio absence does not prevent scheduling; motor fault stops the cycle

Summary: 4 passed, 0 failed
```

