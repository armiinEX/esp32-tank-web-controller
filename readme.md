# Tank Motor Control — ESP32-S3 + L298N (v2)

A MicroPython-based tank robot controller for the ESP32-S3 with an L298N motor driver. The control interface runs as a web server directly on the board and is used from a mobile browser (touch joystick or phone-tilt control).

## Features in this version

- **Battery voltage monitoring**: Reads voltage via ADC1_CH0 (GPIO1) and reports battery percentage, piggy-backed on the same `/set` response (no separate polling endpoint)
- **Smooth Drive (software slew-rate limiter)**: Smoothly ramps speed changes instead of jumping instantly, with an adjustable ramp time
- **Phone-tilt control**: Uses the browser's `deviceorientation` API to steer by tilting the phone, with adjustable sensitivity
- **Three UI themes**: Cyberpunk Green / Military Amber / Midnight Blue
- **Safety watchdog**: Automatically stops the motors if the connection is lost (500ms timeout)
- **Non-blocking architecture**: All ISR→main-thread handoff goes through `micropython.schedule()` (both the watchdog and the Smooth Drive ramp timer)

## Pin mapping (ESP32-S3)

| Function | Pin |
|---|---|
| IN1 (left motor) | GPIO 15 |
| IN2 (left motor) | GPIO 7 |
| ENA / PWM (left motor) | GPIO 16 |
| IN3 (right motor) | GPIO 6 |
| IN4 (right motor) | GPIO 5 |
| ENB / PWM (right motor) | GPIO 4 |
| Battery sense (ADC1_CH0) | GPIO 1 (via voltage divider) |

> ⚠️ The ENA/ENB jumpers on the L298N module must be removed for PWM control to work.
> ⚠️ Size the battery voltage divider so that `VBAT_MAX / divider_ratio` stays within the ADC's safe range (nominally 3.3V). Since the ESP32-S3 ADC is non-linear near the rails, calibrate the `BATTERY_*` constants against a real multimeter reading.

## Setup

1. Upload and run this file on the ESP32-S3 using Thonny (or a similar tool).
2. The board creates a WiFi access point named `TankCar` with password `12345678`.
3. Connect your phone or laptop to this network.
4. Open a browser and go to:
   ```
   http://192.168.4.1
   ```

## HTTP endpoints

| Route | Description | Parameters |
|---|---|---|
| `GET /` | Loads the control page (HTML+JS) | — |
| `GET /set` | Sets motor speeds + returns battery percentage | `left`, `right` (integers in `[-100, 100]`) |
| `GET /config` | Configures Smooth Drive | `smooth` (`0` or `1`), `ramp` (`0`..`100`, 0 = fast/aggressive, 100 = smooth/gradual) |

Example `/set` response:
```json
{"status":"OK","battery":78}
```

## Battery calibration

Before real use, tune the following constants at the top of the file against a multimeter:

```python
BATTERY_DIVIDER_RATIO = 2.0   # (R1+R2)/R2 ratio of the voltage divider
BATTERY_VOLTAGE_MIN   = 6.0   # voltage treated as 0% battery
BATTERY_VOLTAGE_MAX   = 8.4   # voltage treated as 100% battery (e.g. 2S Li-ion pack)
```

## Code structure

- **Motor layer**: `set_left` / `set_right` / `stop_all` / `set_motors` — direct PWM and direction control
- **Slew-rate layer**: `_slew_check` (minimal IRQ timer callback) + `_slew_apply` (actual ramp logic run via the scheduler)
- **Battery layer**: `_read_battery_percent` — cached read, refreshed at most every 2 seconds
- **Watchdog layer**: automatically stops the motors if no new command arrives within 500ms
- **HTTP layer**: request parsing, input validation, explicit 200/400/404 responses
- **HTML+JS**: single-file control page with joystick, and a settings panel (theme, Smooth Drive, tilt sensitivity)

## Safety notes

- Only the `GET` method is supported; other methods return a 400 error.
- The `left`/`right` inputs must be integers in `[-100, 100]`, otherwise a 400 error is returned.
- The watchdog runs independently of HTTP and stops the motors if the connection drops (e.g. going out of WiFi range).