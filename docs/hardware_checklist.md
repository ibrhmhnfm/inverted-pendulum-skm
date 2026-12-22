# Lab Hardware Verification & Measurement Checklist (Rig #2)

Assigned to **Person 2** during lab access. Complete every item and record exact measured values before updating `simulation/params.py` and setting `#define PINS_VERIFIED 1` in `firmware/include/pins.h`.

> **Safety First:** Keep motor 12V supply **disconnected** during continuity tracing and initial GPIO verification.

---

## 1. Mechanical & Inertial Parameters (`simulation/params.py`)

| Status | Parameter | Pre-Lab Placeholder | Measured Value (Rig #2) | Method / Notes |
| :---: | :--- | :--- | :--- | :--- |
| `[ ]` | Cart mass `M` (`m1`) | `0.32` kg *(prior `0.141`)* | `TBD` kg | Weigh cart assembly + pole encoder hub (note belt tension effect). |
| `[ ]` | Pendulum mass `m` (`m2`) | `0.175` kg *(prior `0.031`)* | `TBD` kg | Weigh pendulum rod + mounting clamp detached from encoder shaft. |
| `[ ]` | Pendulum length `2*l` (`L`) & COM `l` | `2*l = 0.32` m, `l = 0.16` m | `TBD` m | Measure full rod length and balance point from pivot axis to COM. |
| `[ ]` | Rod diameter `2*R_rod` | `0.006` m (`R_rod = 0.003` m) | `TBD` mm | Measure solid cylinder diameter with caliper; confirm solid vs hollow. |
| `[ ]` | Pulley pitch radius `r` | `0.0175` m | `TBD` m | Measure belt pulley pitch diameter / travel per full motor shaft turn. |
| `[ ]` | Gearbox ratio `n` | `9.0` | `TBD` | Verify gearbox label or count motor turns per 1 pulley revolution. |
| `[ ]` | Usable rail total length & `x_lim` | `x_lim = 0.20` m | `TBD` m | Measure travel between left & right limit switches; set `x_lim = (L_usable / 2) - 0.04` m. |

---

## 2. Electrical, Power & L298N Characterization

| Status | Check / Parameter | Pre-Lab Assumption | Measured Value (Rig #2) | Method / Notes |
| :---: | :--- | :--- | :--- | :--- |
| `[ ]` | Underside `10W1RJ` (1 ohm, 10W) continuity | `R_ext = 0.0` ohm (`TBD`) | `TBD` | Multimeter continuity check: is `10W1RJ` wired in series with motor `OUT1`/`OUT2`? If yes, set `R_ext = 1.0`. |
| `[ ]` | Motor terminal resistance `R_motor` | `2.61` ohm | `TBD` ohm | Measure across disconnected motor leads at 3 rotor positions and average. |
| `[ ]` | L298N power rail voltage (blue terminal near `L7805`) | ~`12.0` V (`TBD`) | `TBD` V | Confirm L298N `VMS` terminal receives **12V** (not 5V from L7805). Check common GND between ESP32 carrier & L298N. |
| `[ ]` | L298N voltage drop & `V_max` under load | `V_max = 9.5` V (`TBD`) | `TBD` V | Command steady jog (`BENCH` / `OPEN_LOOP`) and measure `V_motor` across `OUT1`/`OUT2` vs duty cycle. |
| `[ ]` | PWM deadzone (`PWM_DEADZONE_DUTY`) | `0` counts (`TBD`) | `TBD` / 1023 | In `BENCH` mode (`m4`), ramp `j <V>` up from `0.0` V until cart just breaks static friction (both + and - directions). |

---

## 3. ESP32 GPIO Pinout & Polarity (`firmware/include/pins.h`)

Trace from the 30-pin DOIT ESP32 DEVKIT V1 header through the custom red carrier PCB (including the two DIP buffer/level-shifter ICs) to each peripheral.

> **ESP32 Pin Rules:** Avoid `GPIO 6–11` (SPI flash), `GPIO 1/3` (UART0), and strapping pins `GPIO 0/2/12/15`. Note `GPIO 34/35/36/39` are **input-only** and have **no internal pull-ups** (require external pull-ups on the carrier PCB).

| Status | Signal | Placeholder GPIO | Verified GPIO | Active Level / Polarity Notes |
| :---: | :--- | :---: | :---: | :--- |
| `[ ]` | L298N `ENA` (PWM) | `GPIO 25` (`TBD`) | `TBD` | Confirm reaches L298N `ENA` jumper-removed pin. |
| `[ ]` | L298N `IN1` | `GPIO 26` (`TBD`) | `TBD` | Confirm `IN1=HIGH, IN2=LOW` direction (`MOTOR_DIR_SIGN`). |
| `[ ]` | L298N `IN2` | `GPIO 27` (`TBD`) | `TBD` | Confirm `+u` pushes cart **right** (`+x`). |
| `[ ]` | Cart Encoder `A` | `GPIO 32` (`TBD`) | `TBD` | Check voltage level (3.3V after DIP shifter). |
| `[ ]` | Cart Encoder `B` | `GPIO 33` (`TBD`) | `TBD` | Verify pushing cart **right** increases count (`CART_ENC_SIGN`). |
| `[ ]` | Pole Encoder `A` | `GPIO 18` (`TBD`) | `TBD` | Check voltage level (3.3V after DIP shifter). |
| `[ ]` | Pole Encoder `B` | `GPIO 19` (`TBD`) | `TBD` | Verify tilting pole **clockwise** from upright increases count (`POLE_ENC_SIGN`). |
| `[ ]` | Left Limit Switch | `GPIO 34` (`TBD`) | `TBD` | Check external pull-up/pull-down on PCB; record `LIMIT_ACTIVE_LOW` (`1` or `0`). |
| `[ ]` | Right Limit Switch | `GPIO 35` (`TBD`) | `TBD` | Press manually in `BENCH` mode (`m4`) and confirm `lim_r == 1`. |

---

## 4. Encoder Calibration & System Identification Tests

| Status | Test | Procedure | Data / Target Output |
| :---: | :--- | :--- | :--- |
| `[ ]` | Cart encoder CPR (`CART_COUNTS_PER_M`) | Enter `m4` (`BENCH`), zero (`z`), move cart by known ruler distance (e.g., `200 mm`), read raw counts. | `counts / 0.200 m` -> save in `pins.h`. |
| `[ ]` | Pole encoder CPR (`POLE_COUNTS_PER_RAD`) | Enter `m4` (`BENCH`), zero (`z`), rotate pole exactly 1 full turn (`360 deg` = `2*pi` rad), read raw counts. | `counts / (2*pi)` -> save in `pins.h`. |
| `[ ]` | Gravity-aligned zeroing test (`zd`) | Let pole hang freely at rest, send `zd`, gently raise pole upright and check `theta ≈ 0.000 rad`. | Confirms CPR & `[-pi, pi]` wrapping. |
| `[ ]` | Pole free-swing decay test (`I` & `c_pivot`) | Hold cart fixed, send `m1 0`, release pole from ~20–30 deg hanging down, log CSV to `hardware/sysid/`. | Fit period -> verify `I`; fit log-decrement -> `c_pivot`. |
| `[ ]` | Cart open-loop step & coast-down (`b_rail`, `alpha`) | With pole removed or taped, apply short safe step voltages via `m1 <V>` (watch limits!), log CSV to `hardware/sysid/`. | Fit steady-state velocity & deceleration -> verify `b_rail`, `b_eff`, `alpha`. |
| `[ ]` | Sign sanity check | In `m4` (`BENCH`), send `j 1.5` briefly: confirm cart moves **right**, `x` increases (`+`), and upright pole tips **counter-clockwise** (`theta` decreases, `-`). | Matches `u > 0 => x_ddot > 0, theta_ddot < 0`. |
