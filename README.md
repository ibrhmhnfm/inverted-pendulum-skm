# Inverted Pendulum Control — ITB EL4031 (Rig #2, ESP32)

Real-time multivariable state-feedback (`DLQR`) and observer-based (`DLQR` + Discrete Luenberger / Discrete Kalman) control of laboratory belt-driven inverted pendulum rig #2 on a DOIT ESP32 DEVKIT V1.

## Hardware Summary
- **MCU**: 30-pin DOIT ESP32 DEVKIT V1 (`esp32doit-devkit-v1`, dual-core 240 MHz with 32-bit FPU) on custom red carrier PCB (L7805 5V regulator, 12V input, DIP level-shifter/buffer ICs)
- **Motor Driver**: Red L298N dual H-bridge (`ENA`, `IN1`, `IN2` -> `OUT1`/`OUT2`)
- **Motor**: Japan Servo `DME25B6HPA` (12V DC, 5800 RPM)
- **Sensors**: Cart rotary encoder, pole rotary encoder, left & right rail limit switches

## Repository Layout
- `docs/protocol.md` — Coordinate conventions, FSM specification, serial CLI, CSV schema, baud analysis
- `docs/hardware_checklist.md` — Lab verification and measurement checklist (Person 2)
- `simulation/` — Nonlinear & linearized models, DLQR/Luenberger/Kalman design, pytest suite, and C++ header codegen
- `firmware/` — PlatformIO ESP32 real-time control firmware (Core 1: 200 Hz control, Core 0: 460800 baud CSV logging) and `tools/log_capture.py`
- `hardware/` — Schematics, lab photos, and system identification datasets
- `logs/` — Experiment CSV logs (`open_loop/`, `closed_loop_ctrl/`, `closed_loop_obs/`, `bench_tests/`)
- `analysis/` — Post-experiment plotting and identification scripts
- `report/` — IEEEtran LaTeX report skeleton and figures

## Quickstart (Windows PowerShell)

### 1. Run Simulation, Stability Checks & Regenerate `config_generated.h`
```powershell
.venv\Scripts\python.exe simulation/design_and_sim.py
.venv\Scripts\python.exe -m pytest simulation/test_model.py
```

### 2. Build ESP32 Firmware
```powershell
pio run -d firmware
```
*(If `pio` is not in `PATH`, use `& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -d firmware`.)*

### 3. Capture Live Telemetry & Send Serial Commands
```powershell
.venv\Scripts\python.exe firmware/tools/log_capture.py --port COM3 --baud 460800 --out-dir logs/bench_tests --label bench_check
```

> **Safety Notice:** Before flashing or energizing the motor, verify all `TBD` items in [docs/hardware_checklist.md](docs/hardware_checklist.md) and update `firmware/include/pins.h` (`#define PINS_VERIFIED 1`).

## Test Demonstration Videos
- Open-loop & bench verification: *[YouTube link TBD]*
- Closed-loop `DLQR` (filtered finite-difference): *[YouTube link TBD]*
- Closed-loop `DLQR + Observer` (Luenberger / Kalman): *[YouTube link TBD]*
