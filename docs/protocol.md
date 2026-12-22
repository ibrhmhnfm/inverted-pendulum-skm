# Control, Telemetry & Serial Protocol Contract

Single source of truth for coordinate conventions, real-time FSM behavior, serial CLI commands, and CSV telemetry logging for ITB EL4031 Inverted Pendulum Rig #2.

---

## 1. State, Input, Output & Sign Conventions

### State Vector (`SI` units)
$$x = \begin{bmatrix} x_m \\ \dot{x}_{mps} \\ \theta_{rad} \\ \dot{\theta}_{radps} \end{bmatrix}$$

| Symbol | Description | Units | Positive Direction |
| :--- | :--- | :--- | :--- |
| `x` | Cart linear position from rail center | `m` | Right (`+x`) |
| `xd` | Cart linear velocity | `m/s` | Right (`+x_dot`) |
| `theta` | Pole angle from upright vertical (`0` rad = upright), wrapped to `[-\pi, \pi]` | `rad` | Clockwise (`+theta`) |
| `thetad` | Pole angular velocity | `rad/s` | Clockwise (`+theta_dot`) |
| `u` | Applied motor terminal voltage (`u_cmd` before clamp, `u_sat` after clamp) | `V` | Pushes cart right (`+u` -> `x_ddot > 0`, `theta_ddot < 0` at `theta = 0`) |

### Output Matrix
$$y = C x, \quad C = \begin{bmatrix} 1 & 0 & 0 & 0 \\ 0 & 0 & 1 & 0 \end{bmatrix}, \quad D = \begin{bmatrix} 0 \\ 0 \end{bmatrix}$$

### Reflected Cart Dynamics Parameters
With $R_{\text{tot}} = R_{\text{motor}} + R_{\text{ext}}$:
- $M_{\text{eff}} = M + \left(\frac{n}{r}\right)^2 J_m$
- $b_{\text{eff}} = \left(\frac{n}{r}\right)^2 \left(\frac{K_m^2}{R_{\text{tot}}} + b_m\right) + b_{\text{rail}}$
- $\alpha = \frac{n K_m}{r R_{\text{tot}}}$

---

## 2. Real-Time Execution & Control Modes (FSM)

- **Sample Period**: `Ts = 0.005 s` (`200 Hz`), pinned to **Core 1** (`priority = 5`) via `vTaskDelayUntil` (`configTICK_RATE_HZ == 1000`).
- **Telemetry Task**: pinned to **Core 0** (`priority = 1`), reading a 64-entry FreeRTOS queue fed non-blockingly (`xQueueSend(..., 0)`) from Core 1.

| Mode ID | Name | Motor Behavior | Safety Fault Triggers | Notes |
| :---: | :--- | :--- | :--- | :--- |
| `0` | `IDLE` | `0 V` (`ENA=0, IN1=IN2=LOW`) | None | Safe startup and post-stop state. Allows `z` and `zd` zeroing. |
| `1` | `OPEN_LOOP` | Clamped constant voltage `V` | Limit switch active OR `|x| > X_LIM` | Does **NOT** fault on `|theta| > THETA_MAX_RAD` so free-swing and open-loop fall SysID runs work (`m1 0`). |
| `2` | `CLOSED_LOOP_CTRL` | `u = -K * x_meas_fd` | Limit switch active OR `|x| > X_LIM` OR `|theta| > THETA_MAX_RAD` | Standalone DLQR with low-pass filtered finite-difference velocities. |
| `3` | `CLOSED_LOOP_OBS` | `u = -K * x_hat` | Limit switch active OR `|x| > X_LIM` OR `|theta| > THETA_MAX_RAD` | DLQR + Discrete Observer (`L_LUEN` default or `L_KALMAN`). Observer updates strictly with clamped `u_sat`. |
| `4` | `BENCH` | `0 V` (or `j <V>` jog clamped to `<= 2.0 V`) | Limit switch active stops jog | Prints `# BENCH ...` diagnostics (raw counts, SI values, limit switch states). Allows `z` and `zd`. |
| `5` | `FAULT` | Latched `0 V` (`actuator.stop()`) | Latched until `r` command | Entered immediately on safety trip; motor disabled before exiting tick. |

### Startup Bumpless Initialization
Upon transitioning from `IDLE` to `CLOSED_LOOP_CTRL` or `CLOSED_LOOP_OBS`:
1. `x_hat` is initialized to `[x_meas, 0.0f, theta_meas, 0.0f]`.
2. Filtered finite-difference states are reset to `[x_meas, theta_meas]` with zero initial velocity (`xd = 0`, `thetad = 0`) to prevent derivative kick.

---

## 3. Serial CLI Protocol

- **Port Settings**: `460800` baud, `8N1`, newline-terminated (`\n` or `\r\n`).
- **Comment / Diagnostic Lines**: All non-CSV messages emitted by the ESP32 start with `# ` so log parsers cleanly ignore them.

| Command | Arguments | Valid States | Action |
| :--- | :--- | :--- | :--- |
| `m0` | — | Any (except requires `r` if `FAULT`) | Transition to `IDLE` (`0 V`). |
| `m1 <V>` | Float voltage `V` | `IDLE`, `OPEN_LOOP` | Enter `OPEN_LOOP` and apply `V` clamped to `[-V_MAX, +V_MAX]`. Use `m1 0` for free-swing / open-loop fall SysID. |
| `m2` | — | `IDLE` | Enter `CLOSED_LOOP_CTRL` (DLQR + filtered finite-difference). |
| `m3` | — | `IDLE` | Enter `CLOSED_LOOP_OBS` (DLQR + active observer). |
| `m4` | — | `IDLE`, `BENCH` | Enter `BENCH` mode (prints raw counts, SI readings, limit switches). |
| `j <V>` | Float voltage `V` | `BENCH` only | Apply safe bench jog voltage clamped to `[-2.0, +2.0] V`. |
| `o0` | — | Any | Select Discrete Luenberger observer gain `L_LUEN` (default). |
| `o1` | — | Any | Select Discrete Steady-State Kalman observer gain `L_KALMAN`. |
| `z` | — | `IDLE`, `BENCH` only | Zero cart at center (`x = 0`) and pole upright (`theta = 0`). |
| `zd` | — | `IDLE`, `BENCH` only | Zero cart at center (`x = 0`) and pole hanging straight down (`theta = pi` rad, wrapped to `[-pi, pi]`). |
| `r` | — | `FAULT` (or any) | Clear latched `FAULT` and return to `IDLE`. |
| `s` | — | Any | Emergency software stop -> immediate `IDLE` (`0 V`). |
| `d` | — | Any | Print `# DIAG ...` status line (last loop exec us, max exec us, overrun count, dropped telemetry frames, active observer, `PINS_VERIFIED`). |

---

## 4. CSV Telemetry Schema

### Exact Header
```csv
t_ms,mode,x,xd,theta,thetad,x_hat,xd_hat,th_hat,thd_hat,u_cmd,u_sat,lim_l,lim_r,overrun
```

### Column Definitions
| Column | Type | Units / Range | Description |
| :--- | :--- | :--- | :--- |
| `t_ms` | `uint32` | `ms` | Timestamp since boot (`esp_timer_get_time() / 1000`) |
| `mode` | `uint8` | `0..5` | Active FSM mode ID (`0=IDLE, 1=OPEN_LOOP, 2=CTRL, 3=OBS, 4=BENCH, 5=FAULT`) |
| `x` | `float` | `m` | Measured cart position |
| `xd` | `float` | `m/s` | Filtered finite-difference cart velocity |
| `theta` | `float` | `rad` | Measured upright-referenced pole angle in `[-pi, pi]` |
| `thetad` | `float` | `rad/s` | Filtered finite-difference pole angular velocity |
| `x_hat` | `float` | `m` | Observer estimate of `x` |
| `xd_hat` | `float` | `m/s` | Observer estimate of `xd` |
| `th_hat` | `float` | `rad` | Observer estimate of `theta` |
| `thd_hat` | `float` | `rad/s` | Observer estimate of `thetad` |
| `u_cmd` | `float` | `V` | Unclamped controller voltage command |
| `u_sat` | `float` | `V` | Clamped voltage applied to motor driver (and fed to observer) |
| `lim_l` | `uint8` | `0` or `1` | Left limit switch active (`1` = triggered) |
| `lim_r` | `uint8` | `0` or `1` | Right limit switch active (`1` = triggered) |
| `overrun` | `uint8` | `0` or `1` | `1` if control loop execution exceeded `5000 us` on this tick |

---

## 5. Serial Baud Bandwidth Analysis

- Typical formatted CSV row (10 floats at 4 decimal places + 5 integers + 14 commas + `\n`):
  - Worst-case line length: ~120 bytes (typical ~105 bytes).
- Telemetry rate: `200 Hz` (`Ts = 0.005 s`).
- Required throughput (UART 8N1 = 10 bits/byte):
  $$120\ \text{bytes/tick} \times 200\ \text{ticks/s} \times 10\ \text{bits/byte} = 240{,}000\ \text{bps} \approx 240\ \text{kbps}$$
- Selected baud rate: **`460800` bps**:
  - Link utilization: `240 / 460.8 ≈ 52.1%` (nearly 2x headroom for `# DIAG` / `# BENCH` lines and bursts).
  - Significantly more reliable on CH340/CP2102 USB-UART bridges than `921600` bps while comfortably exceeding `115200` bps (which would saturate at ~57 bytes/tick).
