# AMR control upgrade

## What changed

- `src/uart/command.cpp`: UART input now echoes characters, preserves spaces, edits with Backspace/Delete, accepts LF or CRLF, bounds input to 95 characters, parses finite numeric parameters strictly, and reports malformed arguments. `c` and `s` are immediate feature keys when the command buffer is empty.
- `src/sensors/ultrasonic.cpp` and `include/ultrasonic.h`: non-blocking HC-SR05 measurement using an Echo edge interrupt, periodic Trig pulses, three valid safe samples before enabling motion, a two-sample obstacle trigger below 20 cm, and a 250 ms stale-data timeout. Sensor status prints every 500 ms while display is enabled.
- `src/pid/controller.cpp`: all motion entry points and the 20 ms control loop respect the ultrasonic interlock. Existing PID, wheel control, and motion calculations are unchanged.
- `src/main.cpp`: starts the sensor driver and services it in the existing main loop.
- `include/amr_config.h`: adds keyboard speed and ultrasonic threshold/timing settings plus HC-SR05 pin placeholders.

## Hardware setup required

The board pinout was not present in the project. Set `ULTRASONIC_TRIG_PIN` and `ULTRASONIC_ECHO_PIN` in `include/amr_config.h` to the actual HC-SR05 wiring before using the robot. Both are `-1` by default intentionally: the firmware builds, reports sensor error/timeout, and rejects motion commands until the wiring is configured and three safe samples have arrived. Confirm that the sensor Echo output is safe for the ESP32 3.3 V input; use an appropriate level shifter or divider if required by the sensor module.

An Emergency Stop is latched. A new move command can clear it only after three valid safe readings. Keyboard teleoperation is locked after an emergency until `c` exits and re-enables keyboard mode; this avoids a held/repeating arrow key restarting motion when an obstacle is removed. Any key release is handled by the existing 300 ms velocity watchdog, so the terminal must send arrow-key repeats while a key is held.

## Serial terminal

Use 115200 baud. For ordinary commands, turn terminal local echo off because firmware echoes input, and configure Enter to send LF or CRLF. Example commands remain `g 100 20`, `t 90 15`, `o 50`, `k 1.0 0.1 0.5`, and `b 30`. Backspace may arrive as BS (`0x08`) or DEL (`0x7f`).

Keyboard mode needs a terminal that sends key bytes immediately without waiting for Enter and passes ANSI arrow sequences unchanged: Up `ESC [ A`, Down `ESC [ B`, Right `ESC [ C`, Left `ESC [ D`. Press `c` to enter/exit, Space to stop. Terminals in line mode cannot provide this behavior. Keyboard speed is `KEYBOARD_SPEED_CMS` in `amr_config.h`.

Press `s` at an empty command prompt to toggle ultrasonic display. Status values are SAFE (above warning threshold), WARNING (20–30 cm), DANGER (below 20 cm), and SENSOR ERROR (no valid sample or timeout). WARNING at 25 cm does not inhibit motion.

## Flow

```mermaid
flowchart LR
  U[UART command or arrow key] --> P[Parser / teleop]
  P --> A{Ultrasonic interlock permits motion?}
  A -- yes --> C[Existing motion controller and PID]
  C --> M[Motor PWM]
  S[HC-SR05 periodic sample] --> A
  S -- obstacle or stale data --> E[Latched emergency stop]
  E --> M
  E -->|three safe samples and fresh operator command| A
```

## Build, upload, and run

From `firmware/`:

```powershell
pio run
pio run -t upload --upload-port COMx
pio device monitor --port COMx --baud 115200
```

Replace `COMx` with the ESP32 port. Configure the GPIO macros first, then build and upload. Verify the sensor status at rest before allowing wheel movement.

## Validation record

`platformio run` completed successfully for `esp32dev` (ESP32 Arduino 2.0.14). This validates compilation and linking only; the robot, UART terminal behavior, GPIO wiring, sensor readings, motor stopping distance, and obstacle tests were not available for hardware execution.

| Test | Result |
|---|---|
| T1–T3: parse `g 100 20`, spaces, Backspace | Not run on hardware/terminal |
| T4–T8: keyboard enable, arrows, Space | Not run on hardware/terminal |
| T9: sensor display toggle | Not run; sensor GPIOs are unconfigured |
| T10–T12: 25 cm, 15 cm, obstacle removal | Not run; requires configured sensor and robot |
| T13–T14: sensor timeout and command rejection | Motion rejection is implemented; runtime test not run |

## Processing path

```text
UART bytes -> bounded line parser / arrow decoder -> safety authorization
           -> existing motion command API -> existing controller task/PID -> motor PWM
HC-SR05 sample/timeout ---------------------> latched emergency stop -> motor PWM zero
```
