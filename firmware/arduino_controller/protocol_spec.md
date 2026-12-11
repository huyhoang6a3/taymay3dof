# Serial Communication Protocol Specification (Python <-> Arduino Uno R3)

## 1. Transport Layer

- **Interface:** USB Serial (UART)
- **Baud Rate:** `115200` (8N1)
- **Framing:** JSON Lines (UTF-8, single JSON object per line, terminated by `\n`)
- **Maximum Packet Size:** `256` bytes including trailing `\n` (`MAX_PACKET_BYTES = 256`)
- **Number Policy:** Strict JSON only; `NaN`, `Infinity`, and `-Infinity` are forbidden on both ends.
- **Buffer Policy (Arduino Uno 2 KB SRAM):** Firmware uses a static `char rxBuffer[256]` and C-string parsing with zero heap-allocated `String` objects.

---

## 2. Command Reference (Host -> Arduino)

Every command packet must include:
- `id`: positive integer (`1 .. 2147483647`)
- `command`: one of the supported command strings below

### 2.1 `PING`
Health check and link verification (safe when disarmed or estopped).
```json
{"id":1,"command":"PING"}
```

### 2.2 `GET_STATUS`
Queries firmware motion state, watchdog flag, and PWM frequency.
```json
{"id":2,"command":"GET_STATUS"}
```

### 2.3 `MOVE_JOINT`
Commands non-blocking interpolated joint motion.
- `angles`: non-empty object mapping joint names (`base`, `shoulder`, `elbow`, `gripper`, or configured joint names) to finite angles in degrees (`[-360.0, 360.0]` protocol bound, further constrained by per-channel configured limits on Arduino).
- `speed`: finite number in `(0.0, 1000.0]`.
- `source`: one of `"JOINT"`, `"CARTESIAN"`, `"PRESET"`, `"CALIBRATION"`.

```json
{"id":3,"command":"MOVE_JOINT","source":"JOINT","angles":{"base":90.0,"shoulder":75.0,"elbow":120.0,"gripper":30.0},"speed":30.0}
```

### 2.4 `SET_SERVO_PULSE`
Direct microsecond PWM command for servo calibration.
- `channel`: integer `0 .. 15`
- `pulse_us`: integer `500 .. 2500` (hard safety bounds)

```json
{"id":4,"command":"SET_SERVO_PULSE","channel":0,"pulse_us":1500}
```

### 2.5 `STOP`
High-priority immediate motion halt.
- Interrupts active interpolation immediately.
- **Holds current PWM** on active channels so the arm does not drop under gravity.
```json
{"id":5,"command":"STOP"}
```

### 2.6 `DISABLE_PWM`
Explicit opt-in command to turn off PCA9685 PWM outputs (`setPWM(ch, 0, 4096)`).
- Optional `channel` (`0 .. 15`). If omitted, disables all 16 channels.
- Never triggered automatically by `STOP`; only sent upon explicit user/calibration action.
```json
{"id":6,"command":"DISABLE_PWM"}
```
```json
{"id":7,"command":"DISABLE_PWM","channel":3}
```

### 2.7 `CONFIG_SERVO`
Updates per-channel servo calibration and mapping on Arduino.
- Required: `channel` (`0 .. 15`)
- Optional (at least one required):
  - `min_pulse_us` (`500 .. 2500`, `< max_pulse_us`)
  - `max_pulse_us` (`500 .. 2500`, `> min_pulse_us`)
  - `neutral_pulse_us` (`min_pulse_us .. max_pulse_us`)
  - `min_angle_deg` (`-360.0 .. 360.0`, `< max_angle_deg`)
  - `max_angle_deg` (`-360.0 .. 360.0`, `> min_angle_deg`)
  - `direction` (`1` or `-1`)
  - `pwm_freq_hz` (`40 .. 400`)
  - `joint` (non-empty joint name string)

```json
{"id":8,"command":"CONFIG_SERVO","channel":0,"joint":"base","min_pulse_us":550,"max_pulse_us":2450,"min_angle_deg":0,"max_angle_deg":180,"direction":1,"pwm_freq_hz":50}
```

---

## 3. Response Reference (Arduino -> Host)

Every response packet contains:
- `id`: matching command `id` (`0` for unsolicited firmware errors/watchdog notifications)
- `status`: one of `ACCEPTED`, `RUNNING`, `COMPLETED`, `REJECTED`, `ERROR`, `STOPPED`
- `message`: human-readable status message

| Status | Meaning |
|---|---|
| `ACCEPTED` | Command validated and motion interpolation started |
| `RUNNING` | Motion in progress |
| `COMPLETED` | Command or motion interpolation finished |
| `REJECTED` | Command rejected due to invalid/out-of-range fields or unknown command |
| `ERROR` | Malformed JSON, buffer overflow (`> 256` bytes), or communication error |
| `STOPPED` | Motion halted by `STOP` or watchdog timeout; current PWM held |

Examples:
```json
{"id":3,"status":"ACCEPTED","message":"Move accepted"}
{"id":3,"status":"COMPLETED","message":"Move completed"}
{"id":5,"status":"STOPPED","message":"Motion stopped, PWM held"}
{"id":0,"status":"STOPPED","message":"Watchdog timeout: motion halted, PWM held"}
```

---

## 4. Safety & Watchdog Policy

1. **No Auto-Home on Boot:** `setup()` initializes I2C/PCA9685 only and does not write servo pulses until commanded.
2. **Hard PWM Clamping:** Firmware clamps all output pulses to `[500, 2500]` µs regardless of configuration.
3. **STOP vs DISABLE_PWM:** `STOP` holds the last commanded PWM to prevent mechanical drop under gravity; `DISABLE_PWM` is strictly opt-in.
4. **Watchdog Timeout:** If `motionActive` is true and no valid host command/ping is received within `5000 ms`, firmware halts interpolation, holds current PWM, sets `watchdog=true`, and emits an unsolicited `STOPPED` response (`id=0`).
5. **No Auto-Replay on Reconnect:** Host `SerialManager` clears pending/queued commands immediately on disconnect and never replays stale commands after reconnecting.
