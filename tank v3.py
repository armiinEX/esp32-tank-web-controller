"""
Tank Motor Control - Web Server (ESP32-S3 + L298N)  --  v2
====================================================
New in this version:
  - Battery voltage monitoring (ADC1_CH0 / GPIO1) piggy-backed on /set responses
  - Software slew-rate limiter (Smooth Drive) with adjustable ramp time
  - Frontend device-tilt control (deviceorientation) with adjustable sensitivity
  - Three selectable UI themes (Cyberpunk Green / Military Amber / Midnight Blue)

Existing architecture patterns are preserved:
  - micropython.schedule() used for every ISR->main-thread handoff (watchdog AND
    the new slew-rate ramp timer both defer to the scheduler, never touch
    PWM/socket state directly from IRQ context)
  - Combined single-request API (battery is folded into the existing /set
    response instead of a separate polling endpoint)
  - Strict input validation, explicit 200/400/404 responses
  - Clear separation: motor layer / battery layer / HTTP layer / HTML+JS

Usage:
1. Upload and run this file with Thonny.
2. ESP32 creates a WiFi Access Point named "TankCar" (password: 12345678).
3. Connect your phone to this WiFi network.
4. Open a browser and go to: http://192.168.4.1

Pin mapping (ESP32-S3):
  IN1 -> GPIO 15   IN2 -> GPIO 7    ENA -> GPIO 16  (left motor)
  IN3 -> GPIO 6    IN4 -> GPIO 5    ENB -> GPIO 4   (right motor)
  Battery sense -> GPIO 1 (ADC1_CH0) via voltage divider

Note: ENA/ENB jumpers on the L298N module must be removed for PWM control.
Note: size the voltage divider so VBAT_MAX / divider_ratio stays under the
ADC's safe input range (nominally 3.3V, though the ESP32-S3 ADC is non-linear
near the rails - calibrate BATTERY_* constants below against a multimeter).
"""

import network
import socket
import time
import micropython
from machine import Pin, PWM, Timer, ADC

micropython.alloc_emergency_exception_buf(100)

# ---------------- Motor pin setup ----------------
IN1 = Pin(15, Pin.OUT)
IN2 = Pin(7, Pin.OUT)
IN3 = Pin(6, Pin.OUT)
IN4 = Pin(5, Pin.OUT)

ENA = PWM(Pin(16), freq=1000)
ENB = PWM(Pin(4), freq=1000)

MAX_DUTY = 1023
SPEED_MIN = -100
SPEED_MAX = 100

# ---------------- Battery monitoring (ADC1_CH0 / GPIO1) ----------------
# Voltage divider assumed: VBAT -> R1 -> ADC_PIN -> R2 -> GND
# Calibrate these three constants against a real multimeter reading.
BATTERY_ADC_PIN = 1
BATTERY_DIVIDER_RATIO = 2.0   # (R1+R2)/R2 - e.g. two equal resistors -> 2.0
BATTERY_VOLTAGE_MIN = 6.0     # volts -> treated as 0%
BATTERY_VOLTAGE_MAX = 8.4     # volts -> treated as 100% (e.g. 2S Li-ion pack)
BATTERY_READ_PERIOD_MS = 2000
ADC_REF_VOLTAGE = 3.3
ADC_MAX_RAW = 4095

try:
    _batt_adc = ADC(Pin(BATTERY_ADC_PIN))
    _batt_adc.atten(ADC.ATTN_11DB)  # allows full 0-3.3V-ish range
    _battery_adc_ok = True
except Exception as exc:  # noqa: BLE001
    print("[battery] ADC init failed:", exc)
    _batt_adc = None
    _battery_adc_ok = False

_last_battery_percent = 0
_last_battery_read_ms = 0


def _read_battery_percent():
    """Read the divider voltage and convert to an estimated percentage.
    Cached and refreshed at most every BATTERY_READ_PERIOD_MS so we don't
    hit the ADC on every single /set request."""
    global _last_battery_percent, _last_battery_read_ms

    if not _battery_adc_ok:
        return _last_battery_percent

    now = time.ticks_ms()
    if time.ticks_diff(now, _last_battery_read_ms) < BATTERY_READ_PERIOD_MS:
        return _last_battery_percent

    try:
        raw = _batt_adc.read()  # 0-4095 on ESP32-S3
        pin_voltage = (raw / ADC_MAX_RAW) * ADC_REF_VOLTAGE
        battery_voltage = pin_voltage * BATTERY_DIVIDER_RATIO
        span = BATTERY_VOLTAGE_MAX - BATTERY_VOLTAGE_MIN
        percent = 0
        if span > 0:
            percent = int((battery_voltage - BATTERY_VOLTAGE_MIN) / span * 100)
        percent = max(0, min(100, percent))
        _last_battery_percent = percent
        _last_battery_read_ms = now
    except Exception as exc:  # noqa: BLE001
        print("[battery] read error:", exc)

    return _last_battery_percent


# ---------------- Slew rate limiter (Smooth Drive) ----------------
# Target speeds come straight from HTTP requests; actual applied speeds
# ramp towards the target on a periodic timer so current spikes / wheel
# spin are avoided. All state mutation happens in the scheduled callback,
# never in the hard-IRQ timer callback itself.
SLEW_TICK_MS = 30            # how often the ramp advances
SLEW_STEP_MIN = 4            # max change per tick in "fast/aggressive" mode
SLEW_STEP_MAX = 40           # max change per tick in "smooth/gradual" mode (unused directly, see below)

_slew_enabled = True
_slew_step = 12              # speed units changed per SLEW_TICK_MS, higher = snappier
_target_left = 0
_target_right = 0
_applied_left = 0
_applied_right = 0


def _clamp_speed(value):
    return max(SPEED_MIN, min(SPEED_MAX, value))


def _ramp_toward(current, target, step):
    if current == target:
        return current
    if current < target:
        return min(target, current + step)
    return max(target, current - step)


# ---------------- Watchdog / fail-safe state ----------------
WATCHDOG_TIMEOUT_MS = 500
WATCHDOG_CHECK_PERIOD_MS = 100
_last_cmd_ms = time.ticks_ms()
_motors_stopped = True  # avoid redundant stop_all() calls once already stopped


def set_left(speed):
    speed = _clamp_speed(speed)
    duty = int(abs(speed) / 100 * MAX_DUTY)
    if speed > 0:
        IN1.value(1); IN2.value(0)
    elif speed < 0:
        IN1.value(0); IN2.value(1)
    else:
        IN1.value(0); IN2.value(0)
    ENA.duty(duty)


def set_right(speed):
    speed = _clamp_speed(speed)
    duty = int(abs(speed) / 100 * MAX_DUTY)
    if speed > 0:
        IN3.value(1); IN4.value(0)
    elif speed < 0:
        IN3.value(0); IN4.value(1)
    else:
        IN3.value(0); IN4.value(0)
    ENB.duty(duty)


def stop_all():
    """Immediately zero both target and applied speeds - used for the
    watchdog and the /stop path where ramping is undesirable."""
    global _motors_stopped, _target_left, _target_right, _applied_left, _applied_right
    _target_left = 0
    _target_right = 0
    _applied_left = 0
    _applied_right = 0
    set_left(0)
    set_right(0)
    _motors_stopped = True


def set_motors(left, right):
    """Record the new target speeds and reset the watchdog clock.
    Called on every valid /set request. If Smooth Drive is disabled the
    change is applied immediately (legacy behavior); otherwise the slew
    timer ramps the applied speed toward this target over time."""
    global _last_cmd_ms, _motors_stopped, _target_left, _target_right
    global _applied_left, _applied_right

    left = _clamp_speed(left)
    right = _clamp_speed(right)

    _target_left = left
    _target_right = right
    _last_cmd_ms = time.ticks_ms()
    _motors_stopped = (left == 0 and right == 0)

    if not _slew_enabled:
        _applied_left = left
        _applied_right = right
        set_left(left)
        set_right(right)


def _slew_check(timer_obj):
    """Hard-IRQ timer callback - keep minimal, defer all real work to the
    scheduler so PWM/state updates never happen in interrupt context."""
    if not _slew_enabled or _motors_stopped:
        return
    if _applied_left != _target_left or _applied_right != _target_right:
        micropython.schedule(_slew_apply, 0)


def _slew_apply(_):
    global _applied_left, _applied_right
    _applied_left = _ramp_toward(_applied_left, _target_left, _slew_step)
    _applied_right = _ramp_toward(_applied_right, _target_right, _slew_step)
    set_left(_applied_left)
    set_right(_applied_right)


def start_slew_timer():
    t = Timer(1)
    t.init(period=SLEW_TICK_MS, mode=Timer.PERIODIC, callback=_slew_check)
    return t


def configure_smoothing(enabled, ramp_percent):
    """Apply new Smooth Drive settings coming from the /config endpoint.
    ramp_percent: 0 = fastest/most aggressive, 100 = smoothest/most gradual.
    Mapped onto a step-per-tick value; higher percent -> smaller step ->
    slower ramp."""
    global _slew_enabled, _slew_step
    _slew_enabled = bool(enabled)
    ramp_percent = max(0, min(100, int(ramp_percent)))
    # Invert: 0% (fast) -> large step, 100% (smooth) -> small step
    span = SLEW_STEP_MAX - SLEW_STEP_MIN
    _slew_step = SLEW_STEP_MAX - int(span * (ramp_percent / 100))
    _slew_step = max(1, _slew_step)


def _watchdog_check(timer_obj):
    """Runs in hard-IRQ context (Timer callback) - keep it minimal and
    defer the actual motor stop to the scheduler queue so we never touch
    PWM/socket state from an interrupt context."""
    if _motors_stopped:
        return
    elapsed = time.ticks_diff(time.ticks_ms(), _last_cmd_ms)
    if elapsed > WATCHDOG_TIMEOUT_MS:
        micropython.schedule(_watchdog_trigger, 0)


def _watchdog_trigger(_):
    print("[watchdog] no command for >{}ms, stopping motors".format(WATCHDOG_TIMEOUT_MS))
    stop_all()


def start_watchdog():
    t = Timer(0)
    t.init(period=WATCHDOG_CHECK_PERIOD_MS, mode=Timer.PERIODIC, callback=_watchdog_check)
    return t


# ---------------- WiFi Access Point ----------------
def start_ap():
    ap = network.WLAN(network.AP_IF)
    ap.active(True)
    ap.config(essid="TankCar", password="12345678", authmode=3)
    while not ap.active():
        time.sleep(0.1)
    print("WiFi AP started. IP address:", ap.ifconfig()[0])
    return ap


# ---------------- Web page (HTML + CSS + JS) ----------------
HTML_PAGE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no">
<title>Tank Control</title>
<style>
  :root {
    --bg-1: #0d1410;
    --bg-2: #141d17;
    --panel: #1b2620;
    --panel-border: #2e4034;
    --accent: #7cfc4d;
    --danger: #ff3b3b;
    --amber: #ffb020;
    --text: #e6f2e6;
    --text-dim: #7c9484;
  }
  /* ---- Theme variants: applied by toggling a class on <body> ---- */
  body.theme-amber {
    --bg-1: #150f08;
    --bg-2: #1d150a;
    --panel: #291d0f;
    --panel-border: #4a3419;
    --accent: #ffb020;
    --danger: #ff3b3b;
    --amber: #ff7a1a;
    --text: #f2e6d6;
    --text-dim: #a08a6c;
  }
  body.theme-blue {
    --bg-1: #060a14;
    --bg-2: #0a1220;
    --panel: #101d33;
    --panel-border: #1f3457;
    --accent: #4db1fc;
    --danger: #ff4d6a;
    --amber: #ffd166;
    --text: #dfeaf9;
    --text-dim: #6c85a8;
  }

  * { box-sizing: border-box; -webkit-tap-highlight-color: transparent; user-select: none; -webkit-user-select: none; }
  html, body {
    margin: 0;
    height: 100%;
    overflow: hidden;
    background: radial-gradient(ellipse at center, var(--bg-2) 0%, var(--bg-1) 100%);
    color: var(--text);
    font-family: "Courier New", Courier, monospace;
  }
  body {
    display: flex;
    flex-direction: column;
    align-items: center;
    justify-content: space-between;
    padding: 12px;
    min-height: 100vh;
  }

  .hud-top {
    width: 100%;
    max-width: 460px;
    display: flex;
    justify-content: space-between;
    align-items: center;
    padding: 8px 14px;
    background: var(--panel);
    border: 1px solid var(--panel-border);
    border-radius: 10px;
    letter-spacing: 1px;
  }
  .hud-title-row { display: flex; align-items: center; gap: 10px; }
  .hud-title { font-weight: bold; font-size: 14px; color: var(--accent); text-shadow: 0 0 8px rgba(124,252,77,0.5); }
  .battery-chip {
    display: flex; align-items: center; gap: 4px;
    font-size: 10px; color: var(--text-dim);
    border: 1px solid var(--panel-border); border-radius: 6px; padding: 2px 6px;
  }
  .battery-chip b { color: var(--text); font-size: 11px; }
  .battery-icon { width: 16px; height: 9px; border: 1px solid var(--text-dim); border-radius: 2px; position: relative; padding: 1px; }
  .battery-icon::after {
    content: ""; position: absolute; right: -3px; top: 2px; width: 2px; height: 3px;
    background: var(--text-dim); border-radius: 0 1px 1px 0;
  }
  .battery-fill { height: 100%; background: var(--accent); border-radius: 1px; width: 0%; transition: width 0.3s, background 0.3s; }
  .hud-right { display: flex; align-items: center; gap: 12px; }
  .status-dot { width: 9px; height: 9px; border-radius: 50%; background: var(--danger); display: inline-block; margin-right: 6px; box-shadow: 0 0 6px var(--danger); }
  .status-dot.ok { background: var(--accent); box-shadow: 0 0 6px var(--accent); }
  .status-text { font-size: 11px; color: var(--text-dim); }
  .gear-btn {
    background: none; border: 1px solid var(--panel-border); color: var(--text-dim);
    width: 30px; height: 30px; border-radius: 8px; font-size: 15px; cursor: pointer;
  }
  .gear-btn:active { background: var(--panel-border); }

  .mode-chip {
    display: inline-block;
    font-size: 10px;
    padding: 2px 8px;
    border-radius: 6px;
    border: 1px solid var(--accent);
    color: var(--accent);
    letter-spacing: 1px;
    margin-top: 6px;
  }

  .hud-bars { width: 100%; max-width: 460px; display: flex; gap: 10px; margin-top: 10px; }
  .bar-block { flex: 1; background: var(--panel); border: 1px solid var(--panel-border); border-radius: 10px; padding: 8px 10px; }
  .bar-label { display: flex; justify-content: space-between; font-size: 10px; color: var(--text-dim); letter-spacing: 1px; margin-bottom: 6px; }
  .bar-label b { color: var(--text); font-size: 13px; }
  .bar-track { position: relative; height: 10px; border-radius: 5px; background: #0d140f; overflow: hidden; border: 1px solid var(--panel-border); }
  .bar-fill { position: absolute; top: 0; bottom: 0; left: 50%; width: 0%; background: var(--accent); transition: width 0.05s linear, background 0.1s linear, left 0.05s linear; }

  .heading-indicator {
    width: 100%; max-width: 460px; display: flex; align-items: center; justify-content: center;
    gap: 8px; margin-top: 10px; font-size: 11px; color: var(--text-dim); letter-spacing: 1px;
  }
  #headingArrow { display: inline-block; font-size: 20px; color: var(--accent); transition: transform 0.08s linear; text-shadow: 0 0 8px rgba(124,252,77,0.6); }

  .joystick-zone { flex: 1; display: flex; align-items: center; justify-content: center; width: 100%; gap: 40px; }

  .stick-base {
    position: relative;
    border-radius: 50%;
    background: radial-gradient(circle at 50% 45%, #1e2b22 0%, #121a15 70%);
    border: 2px solid var(--panel-border);
    box-shadow: inset 0 0 30px rgba(0,0,0,0.6), 0 0 20px rgba(124,252,77,0.06);
    touch-action: none;
  }
  .stick-base::before {
    content: "";
    position: absolute;
    inset: 14px;
    border-radius: 50%;
    border: 1px dashed rgba(124,252,77,0.25);
  }
  .stick-knob {
    position: absolute;
    border-radius: 50%;
    left: 50%; top: 50%;
    transform: translate(-50%, -50%);
    background: radial-gradient(circle at 35% 30%, #4ea52f 0%, #1f4d17 70%);
    border: 2px solid var(--accent);
    box-shadow: 0 0 18px rgba(124,252,77,0.45);
    touch-action: none;
  }

  #singleStickWrap .stick-base { width: 230px; height: 230px; }
  #singleStickWrap .stick-knob { width: 82px; height: 82px; }

  #dualStickWrap { display: none; align-items: center; justify-content: center; gap: 36px; width: 100%; }
  #dualStickWrap .stick-base { width: 100px; height: 210px; border-radius: 50px; }
  #dualStickWrap .stick-knob { width: 76px; height: 76px; }
  .dual-label { text-align: center; font-size: 10px; color: var(--text-dim); letter-spacing: 1px; margin-bottom: 6px; }

  .tilt-indicator {
    display: none;
    flex-direction: column;
    align-items: center;
    justify-content: center;
    gap: 10px;
    width: 100%;
  }
  .tilt-indicator .tilt-label { font-size: 11px; color: var(--text-dim); letter-spacing: 2px; }
  .tilt-dot-field {
    position: relative;
    width: 180px; height: 180px;
    border-radius: 50%;
    border: 2px solid var(--panel-border);
    background: radial-gradient(circle at 50% 45%, #1e2b22 0%, #121a15 70%);
  }
  .tilt-dot {
    position: absolute; width: 26px; height: 26px; border-radius: 50%;
    left: 50%; top: 50%; transform: translate(-50%, -50%);
    background: radial-gradient(circle at 35% 30%, #4ea52f 0%, #1f4d17 70%);
    border: 2px solid var(--accent);
    box-shadow: 0 0 14px rgba(124,252,77,0.5);
    transition: transform 0.05s linear;
  }
  .tilt-hint { font-size: 9px; color: var(--text-dim); letter-spacing: 1px; text-align: center; max-width: 240px; }

  .bottom-row { width: 100%; max-width: 460px; display: flex; gap: 10px; align-items: stretch; }
  .stop-btn, .boost-btn {
    flex: 1; padding: 16px 10px; font-family: inherit; font-weight: bold; font-size: 14px;
    letter-spacing: 1px; border-radius: 12px; border: 2px solid; cursor: pointer;
    transition: transform 0.08s, box-shadow 0.08s;
  }
  .stop-btn { background: rgba(255,59,59,0.12); border-color: var(--danger); color: var(--danger); }
  .stop-btn:active { transform: scale(0.96); background: var(--danger); color: #1a0505; box-shadow: 0 0 20px rgba(255,59,59,0.6); }
  .boost-btn { background: rgba(255,176,32,0.10); border-color: var(--amber); color: var(--amber); }
  .boost-btn.active { background: var(--amber); color: #2a1a00; box-shadow: 0 0 24px rgba(255,176,32,0.7); transform: scale(0.97); }

  /* ---------- Settings overlay ---------- */
  .overlay {
    position: fixed; inset: 0; background: rgba(0,0,0,0.7);
    display: none; align-items: center; justify-content: center; z-index: 50;
  }
  .overlay.open { display: flex; }
  .settings-panel {
    width: 90%; max-width: 380px;
    background: var(--panel);
    border: 1px solid var(--panel-border);
    border-radius: 14px;
    padding: 20px;
    max-height: 85vh;
    overflow-y: auto;
  }
  .settings-panel h2 {
    font-size: 14px; color: var(--accent); letter-spacing: 1px; margin: 0 0 16px;
    text-shadow: 0 0 8px rgba(124,252,77,0.4);
  }
  .settings-group { margin-bottom: 18px; }
  .settings-group-title { font-size: 10px; color: var(--text-dim); letter-spacing: 1px; margin-bottom: 8px; }
  .option-row {
    display: flex; align-items: center; justify-content: space-between;
    padding: 10px 12px; border: 1px solid var(--panel-border); border-radius: 10px;
    margin-bottom: 8px; cursor: pointer; font-size: 12px;
  }
  .option-row.selected { border-color: var(--accent); background: rgba(124,252,77,0.08); color: var(--accent); }
  .option-row small { display: block; color: var(--text-dim); font-size: 10px; margin-top: 2px; }
  .option-row.selected small { color: var(--accent); opacity: 0.7; }
  .check-mark { font-size: 14px; opacity: 0; }
  .option-row.selected .check-mark { opacity: 1; }
  .close-btn {
    width: 100%; padding: 12px; margin-top: 6px; border-radius: 10px; border: 1px solid var(--accent);
    background: transparent; color: var(--accent); font-family: inherit; font-weight: bold;
    font-size: 13px; letter-spacing: 1px; cursor: pointer;
  }
  .close-btn:active { background: var(--accent); color: #0a1a08; }

  /* ---------- Power slider (and other range sliders reuse this) ---------- */
  .power-slider-block {
    border: 1px solid var(--panel-border);
    border-radius: 10px;
    padding: 12px 14px;
  }
  .power-slider-value {
    display: flex; justify-content: space-between; align-items: baseline;
    margin-bottom: 8px;
  }
  .power-slider-value span { font-size: 10px; color: var(--text-dim); letter-spacing: 1px; }
  .power-slider-value b { font-size: 20px; color: var(--accent); text-shadow: 0 0 8px rgba(124,252,77,0.4); }
  input[type="range"] {
    -webkit-appearance: none;
    appearance: none;
    width: 100%;
    height: 8px;
    border-radius: 4px;
    background: #0d140f;
    border: 1px solid var(--panel-border);
    outline: none;
  }
  input[type="range"]::-webkit-slider-thumb {
    -webkit-appearance: none;
    appearance: none;
    width: 24px; height: 24px;
    border-radius: 50%;
    background: radial-gradient(circle at 35% 30%, #4ea52f 0%, #1f4d17 70%);
    border: 2px solid var(--accent);
    box-shadow: 0 0 10px rgba(124,252,77,0.5);
    cursor: pointer;
    margin-top: -1px;
  }
  input[type="range"]::-moz-range-thumb {
    width: 24px; height: 24px;
    border-radius: 50%;
    background: radial-gradient(circle at 35% 30%, #4ea52f 0%, #1f4d17 70%);
    border: 2px solid var(--accent);
    box-shadow: 0 0 10px rgba(124,252,77,0.5);
    cursor: pointer;
  }
  .power-slider-ticks {
    display: flex; justify-content: space-between;
    font-size: 9px; color: var(--text-dim); margin-top: 4px;
  }

  /* ---------- Forward/Reverse toggle (also reused for ON/OFF switches) ---------- */
  .gear-toggle {
    display: flex;
    border: 1px solid var(--panel-border);
    border-radius: 10px;
    overflow: hidden;
  }
  .gear-toggle-opt {
    flex: 1;
    text-align: center;
    padding: 10px 8px;
    font-size: 12px;
    letter-spacing: 1px;
    cursor: pointer;
    color: var(--text-dim);
  }
  .gear-toggle-opt.selected {
    background: rgba(124,252,77,0.10);
    color: var(--accent);
    font-weight: bold;
  }
  .gear-toggle-opt + .gear-toggle-opt {
    border-left: 1px solid var(--panel-border);
  }

  /* ---------- Theme swatches ---------- */
  .theme-row { display: flex; gap: 10px; }
  .theme-swatch {
    flex: 1;
    border: 2px solid var(--panel-border);
    border-radius: 10px;
    padding: 10px 6px;
    text-align: center;
    font-size: 9px;
    letter-spacing: 1px;
    cursor: pointer;
    color: var(--text-dim);
  }
  .theme-swatch.selected { border-color: var(--accent); color: var(--accent); }
  .theme-dot { width: 20px; height: 20px; border-radius: 50%; margin: 0 auto 6px; }
  .theme-dot.green { background: #7cfc4d; }
  .theme-dot.amber { background: #ffb020; }
  .theme-dot.blue { background: #4db1fc; }

  /* ================================================================
     LANDSCAPE LAYOUT
     ================================================================ */
  @media (orientation: landscape) and (max-height: 620px) {
    body { padding: 6px 14px; justify-content: flex-start; }
    .hud-top { max-width: 100%; padding: 5px 12px; }
    .hud-title { font-size: 12px; }
    .mode-chip { font-size: 8px; padding: 1px 6px; margin-top: 3px; }
    .status-text { font-size: 9px; }
    .gear-btn { width: 24px; height: 24px; font-size: 12px; }

    .hud-bars { max-width: 340px; margin-top: 6px; gap: 8px; }
    .bar-block { padding: 5px 8px; }
    .bar-label { font-size: 9px; margin-bottom: 4px; }
    .bar-label b { font-size: 11px; }
    .bar-track { height: 7px; }

    .heading-indicator { margin-top: 5px; font-size: 9px; }
    #headingArrow { font-size: 15px; }

    .joystick-zone { width: 100%; gap: 0; flex: 1; min-height: 0; }

    #singleStickWrap .stick-base { width: clamp(160px, 34vh, 230px); height: clamp(160px, 34vh, 230px); }
    #singleStickWrap .stick-knob { width: clamp(60px, 12vh, 84px); height: clamp(60px, 12vh, 84px); }

    #dualStickWrap { width: 100%; max-width: none; justify-content: space-between; gap: 12px; padding: 0 6px; }
    #dualStickWrap .stick-base { width: clamp(90px, 16vw, 130px); height: clamp(170px, 42vh, 260px); }
    #dualStickWrap .stick-knob { width: clamp(64px, 11vw, 92px); height: clamp(64px, 11vw, 92px); }
    .dual-label { font-size: 9px; margin-bottom: 4px; }

    .tilt-dot-field { width: 140px; height: 140px; }

    .bottom-row { max-width: 360px; margin-top: 6px; }
    .stop-btn, .boost-btn { padding: 10px 8px; font-size: 12px; }

    .settings-panel { max-height: 92vh; }
  }
</style>
</head>
<body>

  <div class="hud-top">
    <div>
      <div class="hud-title-row">
        <span class="hud-title">TANK CTRL</span>
        <span class="battery-chip">
          <span class="battery-icon"><span class="battery-fill" id="batteryFill"></span></span>
          <b id="batteryNum">--</b>%
        </span>
      </div>
      <div class="mode-chip" id="modeChip">POWER 75%</div>
    </div>
    <div class="hud-right">
      <div>
        <span class="status-dot" id="statusDot"></span>
        <span class="status-text" id="statusText">connecting</span>
      </div>
      <button class="gear-btn" id="gearBtn">&#9881;</button>
    </div>
  </div>

  <div class="hud-bars">
    <div class="bar-block">
      <div class="bar-label"><span>LEFT</span><b id="leftNum">0</b></div>
      <div class="bar-track"><div class="bar-fill" id="leftBar"></div></div>
    </div>
    <div class="bar-block">
      <div class="bar-label"><span>RIGHT</span><b id="rightNum">0</b></div>
      <div class="bar-track"><div class="bar-fill" id="rightBar"></div></div>
    </div>
  </div>

  <div class="heading-indicator">
    <span>HEADING</span>
    <span id="headingArrow">&#9650;</span>
  </div>

  <div class="joystick-zone">
    <div id="singleStickWrap">
      <div class="stick-base" id="joyBaseSingle">
        <div class="stick-knob" id="joyKnobSingle"></div>
      </div>
    </div>

    <div id="dualStickWrap">
      <div>
        <div class="dual-label">LEFT</div>
        <div class="stick-base" id="joyBaseLeft">
          <div class="stick-knob" id="joyKnobLeft"></div>
        </div>
      </div>
      <div>
        <div class="dual-label">RIGHT</div>
        <div class="stick-base" id="joyBaseRight">
          <div class="stick-knob" id="joyKnobRight"></div>
        </div>
      </div>
    </div>

    <div class="tilt-indicator" id="tiltIndicator">
      <div class="tilt-label">TILT CONTROL ACTIVE</div>
      <div class="tilt-dot-field">
        <div class="tilt-dot" id="tiltDot"></div>
      </div>
      <div class="tilt-hint">Tilt phone forward/back for speed, left/right to steer</div>
      <button class="close-btn" id="tiltPermBtn" style="display:none;max-width:240px;">ENABLE MOTION SENSORS</button>
    </div>
  </div>

  <div class="bottom-row">
    <button class="stop-btn" id="stopBtn">&#9632; STOP</button>
    <button class="boost-btn" id="boostBtn">&#9650; BOOST</button>
  </div>

  <!-- Settings overlay -->
  <div class="overlay" id="overlay">
    <div class="settings-panel">
      <h2>SETTINGS</h2>

      <div class="settings-group">
        <div class="settings-group-title">CONTROL SCHEME</div>
        <div class="option-row" data-scheme="single">
          <div>SINGLE STICK<small>One stick: forward/back + turn</small></div>
          <span class="check-mark">&#10003;</span>
        </div>
        <div class="option-row" data-scheme="dual">
          <div>DUAL STICK<small>Left stick = left motor, right stick = right motor</small></div>
          <span class="check-mark">&#10003;</span>
        </div>
      </div>

      <div class="settings-group">
        <div class="settings-group-title">DRIVE ORIENTATION</div>
        <div class="gear-toggle">
          <div class="gear-toggle-opt" data-gear="forward">&#9650; FORWARD</div>
          <div class="gear-toggle-opt" data-gear="reverse">&#9660; REVERSE</div>
        </div>
      </div>

      <div class="settings-group">
        <div class="settings-group-title">MOTOR POWER LIMIT</div>
        <div class="power-slider-block">
          <div class="power-slider-value"><span>MAX POWER</span><b id="powerValueLabel">75%</b></div>
          <input type="range" id="powerSlider" min="0" max="100" step="1" value="75">
          <div class="power-slider-ticks"><span>0%</span><span>25%</span><span>50%</span><span>75%</span><span>100%</span></div>
        </div>
      </div>

      <div class="settings-group">
        <div class="settings-group-title">SMOOTH DRIVE (SLEW LIMITER)</div>
        <div class="gear-toggle">
          <div class="gear-toggle-opt" data-smooth="on">ON</div>
          <div class="gear-toggle-opt" data-smooth="off">OFF</div>
        </div>
        <div class="power-slider-block" style="margin-top:8px;">
          <div class="power-slider-value"><span>RAMP SPEED</span><b id="rampValueLabel">50%</b></div>
          <input type="range" id="rampSlider" min="0" max="100" step="1" value="50">
          <div class="power-slider-ticks"><span>FAST</span><span>&nbsp;</span><span>&nbsp;</span><span>&nbsp;</span><span>SMOOTH</span></div>
        </div>
      </div>

      <div class="settings-group">
        <div class="settings-group-title">TILT CONTROL</div>
        <div class="gear-toggle">
          <div class="gear-toggle-opt" data-tilt="on">ON</div>
          <div class="gear-toggle-opt" data-tilt="off">OFF</div>
        </div>
        <div class="power-slider-block" style="margin-top:8px;">
          <div class="power-slider-value"><span>TILT SENSITIVITY</span><b id="tiltSensLabel">50%</b></div>
          <input type="range" id="tiltSensSlider" min="10" max="100" step="1" value="50">
          <div class="power-slider-ticks"><span>SUBTLE</span><span>&nbsp;</span><span>&nbsp;</span><span>&nbsp;</span><span>FULL TILT</span></div>
        </div>
      </div>

      <div class="settings-group">
        <div class="settings-group-title">UI THEME</div>
        <div class="theme-row">
          <div class="theme-swatch" data-theme="green"><div class="theme-dot green"></div>CYBERPUNK<br>GREEN</div>
          <div class="theme-swatch" data-theme="amber"><div class="theme-dot amber"></div>MILITARY<br>AMBER</div>
          <div class="theme-swatch" data-theme="blue"><div class="theme-dot blue"></div>MIDNIGHT<br>BLUE</div>
        </div>
      </div>

      <button class="close-btn" id="closeSettings">DONE</button>
    </div>
  </div>

<script>
(function () {
  var THROTTLE_MS = 70;
  var lastSent = 0;
  var pendingTimer = null;
  var boosting = false;

  var state = {
    scheme: localStorage.getItem("tank_scheme") || "single",
    powerPercent: parseInt(localStorage.getItem("tank_power_percent") || "75", 10),
    gear: localStorage.getItem("tank_gear") || "forward",
    smoothEnabled: (localStorage.getItem("tank_smooth_enabled") || "on") === "on",
    rampPercent: parseInt(localStorage.getItem("tank_ramp_percent") || "50", 10),
    tiltEnabled: (localStorage.getItem("tank_tilt_enabled") || "off") === "on",
    tiltSensitivity: parseInt(localStorage.getItem("tank_tilt_sensitivity") || "50", 10),
    theme: localStorage.getItem("tank_theme") || "green"
  };

  var leftNum = document.getElementById("leftNum");
  var rightNum = document.getElementById("rightNum");
  var leftBar = document.getElementById("leftBar");
  var rightBar = document.getElementById("rightBar");
  var headingArrow = document.getElementById("headingArrow");
  var statusDot = document.getElementById("statusDot");
  var statusText = document.getElementById("statusText");
  var boostBtn = document.getElementById("boostBtn");
  var stopBtn = document.getElementById("stopBtn");
  var gearBtn = document.getElementById("gearBtn");
  var overlay = document.getElementById("overlay");
  var closeSettings = document.getElementById("closeSettings");
  var modeChip = document.getElementById("modeChip");
  var singleStickWrap = document.getElementById("singleStickWrap");
  var dualStickWrap = document.getElementById("dualStickWrap");
  var tiltIndicator = document.getElementById("tiltIndicator");
  var tiltDot = document.getElementById("tiltDot");
  var tiltPermBtn = document.getElementById("tiltPermBtn");
  var powerSlider = document.getElementById("powerSlider");
  var powerValueLabel = document.getElementById("powerValueLabel");
  var rampSlider = document.getElementById("rampSlider");
  var rampValueLabel = document.getElementById("rampValueLabel");
  var tiltSensSlider = document.getElementById("tiltSensSlider");
  var tiltSensLabel = document.getElementById("tiltSensLabel");
  var batteryFill = document.getElementById("batteryFill");
  var batteryNum = document.getElementById("batteryNum");

  function vibrate(ms) { if (navigator.vibrate) navigator.vibrate(ms); }

  function setStatus(ok, text) {
    statusDot.className = "status-dot" + (ok ? " ok" : "");
    statusText.textContent = text;
  }

  function updateBattery(percent) {
    if (percent === undefined || percent === null) return;
    percent = Math.max(0, Math.min(100, percent));
    batteryNum.textContent = percent;
    batteryFill.style.width = percent + "%";
    batteryFill.style.background = percent > 30 ? "var(--accent)" : "var(--danger)";
  }

  function updateHUD(left, right, angleX, angleY) {
    leftNum.textContent = left;
    rightNum.textContent = right;

    leftBar.style.width = (Math.abs(left) / 2) + "%";
    leftBar.style.left = left >= 0 ? "50%" : (50 - Math.abs(left) / 2) + "%";
    leftBar.style.background = left >= 0 ? "var(--accent)" : "var(--danger)";

    rightBar.style.width = (Math.abs(right) / 2) + "%";
    rightBar.style.left = right >= 0 ? "50%" : (50 - Math.abs(right) / 2) + "%";
    rightBar.style.background = right >= 0 ? "var(--accent)" : "var(--danger)";

    var angleDeg = Math.atan2(angleX, -angleY) * (180 / Math.PI);
    if (Math.abs(left) < 2 && Math.abs(right) < 2) angleDeg = 0;
    headingArrow.style.transform = "rotate(" + angleDeg + "deg)";
  }

  // ---- Networking: single combined request per update, battery piggy-backed on the response ----
  var inFlightCtrl = null;

  function sendPairRequest(left, right) {
    if (inFlightCtrl) inFlightCtrl.abort();
    var controller = new AbortController();
    inFlightCtrl = controller;

    fetch("/set?left=" + left + "&right=" + right, { signal: controller.signal })
      .then(function (r) {
        setStatus(r.ok, r.ok ? "connected" : "bad request");
        inFlightCtrl = null;
        if (!r.ok) return null;
        return r.json().catch(function () { return null; });
      })
      .then(function (data) {
        if (data && typeof data.battery === "number") updateBattery(data.battery);
      })
      .catch(function (err) {
        if (err.name !== "AbortError") setStatus(false, "conn error");
        inFlightCtrl = null;
      });
  }

  function applyModeCap(value) {
    var cap = boosting ? 100 : state.powerPercent;
    return Math.max(-cap, Math.min(cap, value));
  }

  function sendPair(left, right, angleX, angleY) {
    left = applyModeCap(Math.round(left));
    right = applyModeCap(Math.round(right));

    if (state.gear === "reverse") {
      // Reverse orientation: the vehicle's physical left/right sides are
      // flipped, so the channels must be swapped as well as inverted,
      // otherwise turning direction would feel backwards to the driver.
      var swapped = -right;
      right = -left;
      left = swapped;
    }

    updateHUD(left, right, angleX, angleY);

    var now = Date.now();
    var elapsed = now - lastSent;

    function doSend() {
      lastSent = Date.now();
      sendPairRequest(left, right);
    }

    if (elapsed >= THROTTLE_MS) {
      doSend();
    } else {
      if (pendingTimer) clearTimeout(pendingTimer);
      pendingTimer = setTimeout(doSend, THROTTLE_MS - elapsed);
    }
  }

  // ---------- Generic joystick handler (true independent multi-touch) ----------
  function makeJoystick(baseEl, knobEl, axisMode, onChange) {
    var radius = 0;
    var activeTouchId = null;
    var mouseDragging = false;

    function initRadius() {
      var rect = baseEl.getBoundingClientRect();
      radius = (axisMode === "y" ? rect.height : rect.width) / 2 - 12;
    }
    window.addEventListener("resize", initRadius);
    setTimeout(initRadius, 50);

    function setKnobPosition(x, y) {
      var px = axisMode === "y" ? 0 : x * radius;
      var py = -y * radius;
      knobEl.style.transform = "translate(calc(-50% + " + px + "px), calc(-50% + " + py + "px))";
    }

    function reset() {
      setKnobPosition(0, 0);
      onChange(0, 0);
    }

    function applyPoint(clientX, clientY) {
      var rect = baseEl.getBoundingClientRect();
      var cx = rect.left + rect.width / 2;
      var cy = rect.top + rect.height / 2;
      var dx = clientX - cx;
      var dy = clientY - cy;

      if (axisMode === "y") {
        dx = 0;
        if (dy > radius) dy = radius;
        if (dy < -radius) dy = -radius;
      } else {
        var dist = Math.sqrt(dx * dx + dy * dy);
        if (dist > radius) {
          dx = dx * (radius / dist);
          dy = dy * (radius / dist);
        }
      }

      var x = radius ? dx / radius : 0;
      var y = radius ? -dy / radius : 0;
      setKnobPosition(x, y);
      onChange(x, y);
    }

    function findTouchById(touchList, id) {
      for (var i = 0; i < touchList.length; i++) {
        if (touchList[i].identifier === id) return touchList[i];
      }
      return null;
    }

    baseEl.addEventListener("touchstart", function (e) {
      if (activeTouchId !== null) return;
      var t = e.changedTouches[0];
      activeTouchId = t.identifier;
      vibrate(15);
      applyPoint(t.clientX, t.clientY);
      e.preventDefault();
    }, { passive: false });

    baseEl.addEventListener("touchmove", function (e) {
      if (activeTouchId === null) return;
      var t = findTouchById(e.touches, activeTouchId);
      if (!t) return;
      applyPoint(t.clientX, t.clientY);
      e.preventDefault();
    }, { passive: false });

    function handleTouchEnd(e) {
      if (activeTouchId === null) return;
      var t = findTouchById(e.changedTouches, activeTouchId);
      if (!t) return;
      activeTouchId = null;
      reset();
      e.preventDefault();
    }
    baseEl.addEventListener("touchend", handleTouchEnd, { passive: false });
    baseEl.addEventListener("touchcancel", handleTouchEnd, { passive: false });

    baseEl.addEventListener("mousedown", function (e) {
      mouseDragging = true;
      applyPoint(e.clientX, e.clientY);
    });
    window.addEventListener("mousemove", function (e) {
      if (!mouseDragging) return;
      applyPoint(e.clientX, e.clientY);
    });
    window.addEventListener("mouseup", function () {
      if (!mouseDragging) return;
      mouseDragging = false;
      reset();
    });

    return { reset: reset, initRadius: initRadius };
  }

  var lastSingle = { x: 0, y: 0 };
  var singleStick = makeJoystick(
    document.getElementById("joyBaseSingle"),
    document.getElementById("joyKnobSingle"),
    "xy",
    function (x, y) {
      lastSingle.x = x; lastSingle.y = y;
      var forward = y * 100;
      var turn = x * 100;
      sendPair(forward + turn, forward - turn, x, y);
    }
  );

  var lastLeftY = 0, lastRightY = 0;
  var leftStick = makeJoystick(
    document.getElementById("joyBaseLeft"),
    document.getElementById("joyKnobLeft"),
    "y",
    function (x, y) {
      lastLeftY = y;
      sendPair(y * 100, lastRightY * 100, 0, (y + lastRightY) / 2);
    }
  );
  var rightStick = makeJoystick(
    document.getElementById("joyBaseRight"),
    document.getElementById("joyKnobRight"),
    "y",
    function (x, y) {
      lastRightY = y;
      sendPair(lastLeftY * 100, y * 100, 0, (lastLeftY + y) / 2);
    }
  );

  function resetAllSticks() {
    singleStick.reset();
    leftStick.reset();
    rightStick.reset();
  }

  // ---------- Boost ----------
  function recomputeCurrent() {
    if (state.tiltEnabled) return; // tilt loop drives sendPair on its own
    if (state.scheme === "single") {
      var forward = lastSingle.y * 100;
      var turn = lastSingle.x * 100;
      sendPair(forward + turn, forward - turn, lastSingle.x, lastSingle.y);
    } else {
      sendPair(lastLeftY * 100, lastRightY * 100, 0, (lastLeftY + lastRightY) / 2);
    }
  }

  boostBtn.addEventListener("touchstart", function (e) {
    boosting = true;
    boostBtn.classList.add("active");
    vibrate(25);
    recomputeCurrent();
    e.preventDefault();
  }, { passive: false });
  boostBtn.addEventListener("touchend", function (e) {
    boosting = false;
    boostBtn.classList.remove("active");
    recomputeCurrent();
    e.preventDefault();
  }, { passive: false });
  boostBtn.addEventListener("mousedown", function () {
    boosting = true;
    boostBtn.classList.add("active");
    recomputeCurrent();
  });
  boostBtn.addEventListener("mouseup", function () {
    boosting = false;
    boostBtn.classList.remove("active");
    recomputeCurrent();
  });

  stopBtn.addEventListener("click", function () {
    vibrate([20, 30, 20]);
    boosting = false;
    boostBtn.classList.remove("active");
    lastSingle = { x: 0, y: 0 };
    lastLeftY = 0; lastRightY = 0;
    resetAllSticks();
    sendPair(0, 0, 0, 0);
  });

  // ---------- Config sync to ESP32 (Smooth Drive settings) ----------
  var configSyncTimer = null;
  function syncConfigToDevice() {
    if (configSyncTimer) clearTimeout(configSyncTimer);
    configSyncTimer = setTimeout(function () {
      var url = "/config?smooth=" + (state.smoothEnabled ? "1" : "0") +
                 "&ramp=" + state.rampPercent;
      fetch(url).catch(function () { /* best effort - watchdog/timers keep device safe regardless */ });
    }, 150);
  }

  // ---------- Settings panel: control scheme ----------
  function applyScheme(scheme) {
    state.scheme = scheme;
    localStorage.setItem("tank_scheme", scheme);
    updateInputModeVisibility();

    document.querySelectorAll("[data-scheme]").forEach(function (el) {
      el.classList.toggle("selected", el.getAttribute("data-scheme") === scheme);
    });

    lastSingle = { x: 0, y: 0 };
    lastLeftY = 0; lastRightY = 0;
    resetAllSticks();
  }

  function updateInputModeVisibility() {
    if (state.tiltEnabled) {
      singleStickWrap.style.display = "none";
      dualStickWrap.style.display = "none";
      tiltIndicator.style.display = "flex";
    } else if (state.scheme === "single") {
      singleStickWrap.style.display = "";
      dualStickWrap.style.display = "none";
      tiltIndicator.style.display = "none";
    } else {
      singleStickWrap.style.display = "none";
      dualStickWrap.style.display = "flex";
      tiltIndicator.style.display = "none";
    }
    setTimeout(function () {
      singleStick.initRadius();
      leftStick.initRadius();
      rightStick.initRadius();
    }, 50);
  }

  function updateModeChip() {
    var gearLabel = state.gear === "reverse" ? "REV" : "FWD";
    var smoothLabel = state.smoothEnabled ? "SMOOTH" : "SNAP";
    modeChip.textContent = gearLabel + " · " + smoothLabel + " · POWER " + state.powerPercent + "%";
  }

  function applyPower(percent) {
    percent = Math.max(0, Math.min(100, Math.round(percent)));
    state.powerPercent = percent;
    localStorage.setItem("tank_power_percent", String(percent));
    powerSlider.value = percent;
    powerValueLabel.textContent = percent + "%";
    updateModeChip();
  }

  function applyGearState(gear) {
    state.gear = gear;
    localStorage.setItem("tank_gear", gear);
    document.querySelectorAll("[data-gear]").forEach(function (el) {
      el.classList.toggle("selected", el.getAttribute("data-gear") === gear);
    });
    updateModeChip();
    recomputeCurrent();
  }

  // ---------- Settings panel: smooth drive ----------
  function applySmoothEnabled(enabled) {
    state.smoothEnabled = enabled;
    localStorage.setItem("tank_smooth_enabled", enabled ? "on" : "off");
    document.querySelectorAll("[data-smooth]").forEach(function (el) {
      el.classList.toggle("selected", (el.getAttribute("data-smooth") === "on") === enabled);
    });
    updateModeChip();
    syncConfigToDevice();
  }

  function applyRampPercent(percent) {
    percent = Math.max(0, Math.min(100, Math.round(percent)));
    state.rampPercent = percent;
    localStorage.setItem("tank_ramp_percent", String(percent));
    rampSlider.value = percent;
    rampValueLabel.textContent = percent + "%";
    syncConfigToDevice();
  }

  // ---------- Settings panel: tilt control ----------
  var tiltLoopHandle = null;
  var tiltBaseBeta = null;   // calibrated "flat/neutral" forward-back reading
  var tiltBaseGamma = null;  // calibrated "flat/neutral" left-right reading

  function handleOrientation(e) {
    if (!state.tiltEnabled) return;
    if (e.beta === null || e.gamma === null) return;

    if (tiltBaseBeta === null) { tiltBaseBeta = e.beta; tiltBaseGamma = e.gamma; }

    var maxTiltDeg = 10 + (90 - 10) * (1 - state.tiltSensitivity / 100);
    // Higher sensitivity -> smaller maxTiltDeg needed to reach 100%.

    var forwardTilt = (e.beta - tiltBaseBeta);
    var steerTilt = (e.gamma - tiltBaseGamma);

    var y = Math.max(-1, Math.min(1, -forwardTilt / maxTiltDeg));
    var x = Math.max(-1, Math.min(1, steerTilt / maxTiltDeg));

    var dotX = x * 70, dotY = -y * 70;
    tiltDot.style.transform = "translate(calc(-50% + " + dotX + "px), calc(-50% + " + dotY + "px))";

    var forward = y * 100;
    var turn = x * 100;
    sendPair(forward + turn, forward - turn, x, y);
  }

  function startTiltLoop() {
    tiltBaseBeta = null;
    tiltBaseGamma = null;
    if (window.DeviceOrientationEvent && typeof DeviceOrientationEvent.requestPermission === "function") {
      tiltPermBtn.style.display = "inline-block";
      tiltPermBtn.onclick = function () {
        DeviceOrientationEvent.requestPermission().then(function (resp) {
          if (resp === "granted") {
            tiltPermBtn.style.display = "none";
            window.addEventListener("deviceorientation", handleOrientation);
          }
        }).catch(function () { /* permission denied - user stays on joystick */ });
      };
    } else {
      window.addEventListener("deviceorientation", handleOrientation);
    }
  }

  function stopTiltLoop() {
    window.removeEventListener("deviceorientation", handleOrientation);
    tiltPermBtn.style.display = "none";
    tiltDot.style.transform = "translate(-50%, -50%)";
  }

  function applyTiltEnabled(enabled) {
    state.tiltEnabled = enabled;
    localStorage.setItem("tank_tilt_enabled", enabled ? "on" : "off");
    document.querySelectorAll("[data-tilt]").forEach(function (el) {
      el.classList.toggle("selected", (el.getAttribute("data-tilt") === "on") === enabled);
    });
    updateInputModeVisibility();

    lastSingle = { x: 0, y: 0 };
    lastLeftY = 0; lastRightY = 0;
    resetAllSticks();

    if (enabled) {
      startTiltLoop();
    } else {
      stopTiltLoop();
      sendPair(0, 0, 0, 0);
    }
  }

  function applyTiltSensitivity(percent) {
    percent = Math.max(10, Math.min(100, Math.round(percent)));
    state.tiltSensitivity = percent;
    localStorage.setItem("tank_tilt_sensitivity", String(percent));
    tiltSensSlider.value = percent;
    tiltSensLabel.textContent = percent + "%";
  }

  // ---------- Settings panel: theme ----------
  function applyTheme(theme) {
    state.theme = theme;
    localStorage.setItem("tank_theme", theme);
    document.body.classList.remove("theme-amber", "theme-blue");
    if (theme === "amber") document.body.classList.add("theme-amber");
    if (theme === "blue") document.body.classList.add("theme-blue");
    document.querySelectorAll("[data-theme]").forEach(function (el) {
      el.classList.toggle("selected", el.getAttribute("data-theme") === theme);
    });
  }

  document.querySelectorAll("[data-scheme]").forEach(function (el) {
    el.addEventListener("click", function () { applyScheme(el.getAttribute("data-scheme")); });
  });
  document.querySelectorAll("[data-gear]").forEach(function (el) {
    el.addEventListener("click", function () { vibrate(20); applyGearState(el.getAttribute("data-gear")); });
  });
  document.querySelectorAll("[data-smooth]").forEach(function (el) {
    el.addEventListener("click", function () { vibrate(20); applySmoothEnabled(el.getAttribute("data-smooth") === "on"); });
  });
  document.querySelectorAll("[data-tilt]").forEach(function (el) {
    el.addEventListener("click", function () { vibrate(20); applyTiltEnabled(el.getAttribute("data-tilt") === "on"); });
  });
  document.querySelectorAll("[data-theme]").forEach(function (el) {
    el.addEventListener("click", function () { vibrate(15); applyTheme(el.getAttribute("data-theme")); });
  });

  powerSlider.addEventListener("input", function () { applyPower(parseInt(powerSlider.value, 10)); });
  powerSlider.addEventListener("change", function () { recomputeCurrent(); });
  rampSlider.addEventListener("input", function () { applyRampPercent(parseInt(rampSlider.value, 10)); });
  tiltSensSlider.addEventListener("input", function () { applyTiltSensitivity(parseInt(tiltSensSlider.value, 10)); });

  gearBtn.addEventListener("click", function () { overlay.classList.add("open"); });
  closeSettings.addEventListener("click", function () { overlay.classList.remove("open"); });
  overlay.addEventListener("click", function (e) { if (e.target === overlay) overlay.classList.remove("open"); });

  window.addEventListener("orientationchange", function () {
    setTimeout(function () {
      singleStick.initRadius();
      leftStick.initRadius();
      rightStick.initRadius();
    }, 100);
  });

  // ---------- Periodic battery refresh even when idle (piggybacks on a 0,0 keepalive) ----------
  setInterval(function () {
    if (!state.tiltEnabled) {
      // A neutral keepalive: harmless if sticks are centered, and it's how
      // we naturally pick up a fresh battery reading without a second
      // dedicated endpoint.
      if (Math.abs(lastSingle.x) < 0.02 && Math.abs(lastSingle.y) < 0.02 &&
          Math.abs(lastLeftY) < 0.02 && Math.abs(lastRightY) < 0.02) {
        sendPairRequest(0, 0);
      }
    }
  }, 4000);

  // ---------- Init ----------
  applyTheme(state.theme);
  applyScheme(state.scheme);
  applyPower(state.powerPercent);
  applyGearState(state.gear);
  applySmoothEnabled(state.smoothEnabled);
  applyRampPercent(state.rampPercent);
  applyTiltSensitivity(state.tiltSensitivity);
  if (state.tiltEnabled) applyTiltEnabled(true);
  else {
    document.querySelectorAll("[data-tilt]").forEach(function (el) {
      el.classList.toggle("selected", el.getAttribute("data-tilt") === "off");
    });
  }
  setStatus(true, "ready");
})();
</script>
</body>
</html>
"""

HTML_BYTES = HTML_PAGE.encode("utf-8")
HTML_CONTENT_LENGTH = len(HTML_BYTES)


# ---------------- HTTP helpers ----------------
def parse_query(path):
    params = {}
    if "?" in path:
        query = path.split("?", 1)[1]
        for pair in query.split("&"):
            if "=" in pair:
                k, v = pair.split("=", 1)
                params[k] = v
    return params


def _parse_speed(raw):
    if raw is None:
        return 0, False
    try:
        value = int(raw)
    except ValueError:
        return 0, False
    if value < SPEED_MIN or value > SPEED_MAX:
        return 0, False
    return value, True


def send_response(cl, status_code, status_text, content_type, body_bytes):
    header = (
        "HTTP/1.1 {} {}\r\n"
        "Content-Type: {}\r\n"
        "Content-Length: {}\r\n"
        "Connection: close\r\n"
        "\r\n"
    ).format(status_code, status_text, content_type, len(body_bytes))
    cl.sendall(header.encode("utf-8"))
    if body_bytes:
        cl.sendall(body_bytes)


def send_text(cl, status_code, status_text, message):
    send_response(cl, status_code, status_text, "text/plain", message.encode("utf-8"))


def send_json(cl, status_code, status_text, obj):
    # Minimal manual JSON encoding (no external deps needed on MicroPython
    # for such a small, fixed-shape payload) - keeps the response tiny.
    parts = []
    for key, value in obj.items():
        if isinstance(value, str):
            parts.append('"{}":"{}"'.format(key, value))
        elif isinstance(value, bool):
            parts.append('"{}":{}'.format(key, "true" if value else "false"))
        else:
            parts.append('"{}":{}'.format(key, value))
    body = "{" + ",".join(parts) + "}"
    send_response(cl, status_code, status_text, "application/json", body.encode("utf-8"))


def send_html(cl):
    send_response(cl, 200, "OK", "text/html; charset=utf-8", HTML_BYTES)


# ---------------- Request handling ----------------
def handle_set(cl, params):
    left_raw = params.get("left")
    right_raw = params.get("right")

    if left_raw is None or right_raw is None:
        send_text(cl, 400, "Bad Request", "missing 'left' or 'right' parameter")
        return

    left, left_ok = _parse_speed(left_raw)
    right, right_ok = _parse_speed(right_raw)

    if not left_ok or not right_ok:
        send_text(cl, 400, "Bad Request", "'left'/'right' must be integers in [-100, 100]")
        return

    set_motors(left, right)
    battery_percent = _read_battery_percent()
    # Battery is folded into this same response instead of a dedicated
    # polling endpoint, per the single-request networking pattern.
    send_json(cl, 200, "OK", {"status": "OK", "battery": battery_percent})


def handle_config(cl, params):
    """Applies Smooth Drive settings pushed from the frontend settings panel.
    smooth=1|0, ramp=0..100 (0 = fast/aggressive, 100 = smooth/gradual)."""
    smooth_raw = params.get("smooth")
    ramp_raw = params.get("ramp")

    if smooth_raw not in ("0", "1"):
        send_text(cl, 400, "Bad Request", "'smooth' must be 0 or 1")
        return

    try:
        ramp_percent = int(ramp_raw) if ramp_raw is not None else 50
    except ValueError:
        send_text(cl, 400, "Bad Request", "'ramp' must be an integer in [0, 100]")
        return

    if ramp_percent < 0 or ramp_percent > 100:
        send_text(cl, 400, "Bad Request", "'ramp' must be an integer in [0, 100]")
        return

    configure_smoothing(smooth_raw == "1", ramp_percent)
    send_json(cl, 200, "OK", {"status": "OK", "smooth": smooth_raw == "1", "ramp": ramp_percent})


def handle_request(cl):
    cl.settimeout(2.0)
    try:
        request = cl.recv(1024)
        if not request:
            return

        try:
            request_text = request.decode()
        except UnicodeError:
            send_text(cl, 400, "Bad Request", "invalid encoding")
            return

        first_line = request_text.split("\r\n", 1)[0]
        parts = first_line.split(" ")
        if len(parts) < 2:
            send_text(cl, 400, "Bad Request", "malformed request line")
            return

        method, path = parts[0], parts[1]
        if method != "GET":
            send_text(cl, 400, "Bad Request", "only GET is supported")
            return

        route = path.split("?", 1)[0]

        if route == "/set":
            handle_set(cl, parse_query(path))
        elif route == "/config":
            handle_config(cl, parse_query(path))
        elif route == "/":
            send_html(cl)
        else:
            send_text(cl, 404, "Not Found", "unknown route: {}".format(route))

    except OSError as exc:
        print("[http] connection error:", exc)
    except Exception as exc:  # noqa: BLE001
        print("[http] unexpected error while handling request:", exc)
        try:
            send_text(cl, 500, "Internal Server Error", "unexpected server error")
        except OSError:
            pass
    finally:
        try:
            cl.close()
        except OSError:
            pass


def start_server():
    addr = socket.getaddrinfo("0.0.0.0", 80)[0][-1]
    s = socket.socket()
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(addr)
    s.listen(2)
    s.settimeout(1.0)
    print("Web server started on port 80")

    while True:
        try:
            cl, cl_addr = s.accept()
        except OSError:
            continue
        handle_request(cl)


# ---------------- Main ----------------
if __name__ == "__main__":
    stop_all()
    start_ap()
    watchdog_timer = start_watchdog()
    slew_timer = start_slew_timer()
    try:
        start_server()
    except KeyboardInterrupt:
        print("Stopped by user")
    finally:
        watchdog_timer.deinit()
        slew_timer.deinit()
        stop_all()