# Pico W controller and LoRa diagnostic

This standalone target builds the project's existing `dispenser_controller.c` and `lora_telemetry.c`. The test adapter uses actual GPIO for SW0/SW1/SW2, LED1, piezo and optical input. Motion and calibration completion are simulated. Motor GPIO is untouched. Use an empty wheel and non-medicinal test objects.

## Build and flash

Use the course CLion CMake/Ninja and Pico SDK. Open this directory as its own CMake project or configure it from the `Pills` root. Supply the provisioned APPKEY only in the local environment. The build directory and ELF contain that key, so keep them local.

```powershell
$env:PICO_SDK_PATH = 'C:\pico\pico-sdk'
# Set PILL_DISPENSER_LORA_APP_KEY in this session before configuring.
$build = Join-Path $env:LOCALAPPDATA 'Temp\pills-on-pico'
cmake -S .\tests\on-pico -B $build -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build $build
$elf = (Join-Path $build 'PillsBoardTester.elf').Replace('\', '/')
& C:\pico\openocd\bin\openocd.exe -s C:\pico\openocd\scripts -f board/pico-debug.cfg -c "program {$elf} verify reset exit"
```

## Capture and verify

Start the lab MQTT listener and the console capture before flashing or resetting the Pico. Use the debug probe's serial COM port or the Pico USB serial port. For Pico USB, connect a data cable, flash first and select the new COM port when it appears. Close any other serial monitor first.

```powershell
pwsh -File .\tests\on-pico\capture.ps1 -Port COM7 -Seconds 240 -Log .\pills-board-test.md
```

1. Verify the console shows `[controller] BOOT` and the LED blinks. Verify a matching `BOOT` message in the MQTT receiver when the radio joins.
2. Press SW0. After the simulated calibration, verify a steady LED. Press SW1 and wait 30 seconds for the first simulated slot.
3. During the five-second test window, tap the piezo sensor using a test object. Check `DISPENSED` on the console and the matching event ID at the receiver. Leave a later window quiet to test `MISSED` and five LED flashes.
4. To check the fault path, reset, then press SW2 during the one-second simulated calibration. Check for the injected fault and motor-stop messages.

The console shows GPIO activity and radio status changes. `+MSG: Done` reflects modem completion. Match the event ID in the MQTT receiver to confirm gateway delivery.
