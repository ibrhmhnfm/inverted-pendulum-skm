"""Rig #2 system identification from ESP32 CSV logs.

Supports two lab calibration experiments:
  1. Free-swing mode (`m1 0`): extracts damped period T_d and logarithmic
     decrement from theta(t) to verify effective l / I and fit pivot viscous
     damping c_pivot.
  2. Open-loop step/ramp mode (`m1 <V>` or `m4` jog): estimates motor deadzone
     voltage (and 10-bit PWM_DEADZONE_DUTY) and fits steady-state cart velocity
     vs. voltage to refine b_rail / motor velocity gain.

Usage examples (Windows PowerShell):
  .venv\\Scripts\\python.exe analysis/identify_rig.py --free-swing hardware/sysid/free_swing.csv --out-dir analysis/out
  .venv\\Scripts\\python.exe analysis/identify_rig.py --step hardware/sysid/step_3v.csv hardware/sysid/step_5v.csv --out-dir analysis/out
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path
from typing import Dict, List, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import find_peaks

REPO_ROOT = Path(__file__).resolve().parent.parent
SIM_DIR = REPO_ROOT / "simulation"
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

from params import DEFAULT_PARAMS, PlantParams  # noqa: E402


def load_esp32_csv(path: Path) -> Dict[str, np.ndarray]:
    """Load an ESP32 telemetry CSV file, skipping `#` diagnostic lines."""
    rows: List[Dict[str, float]] = []
    with path.open("r", encoding="utf-8", errors="replace") as f:
        filtered = (line for line in f if line.strip() and not line.lstrip().startswith("#"))
        reader = csv.DictReader(filtered)
        if reader.fieldnames is None:
            raise ValueError(f"Empty or headerless CSV file: {path}")
        for r in reader:
            try:
                rows.append({k.strip(): float(v) for k, v in r.items() if k is not None and v is not None})
            except ValueError:
                continue

    if not rows:
        raise ValueError(f"No valid numeric rows found in {path}")

    keys = list(rows[0].keys())
    return {k: np.array([row[k] for row in rows], dtype=float) for k in keys}


def _wrap_pi(angle: np.ndarray) -> np.ndarray:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def identify_free_swing(
    csv_path: Path,
    p: PlantParams = DEFAULT_PARAMS,
    use_all_modes: bool = False,
    out_dir: Path | None = None,
) -> Dict[str, float]:
    """Identify damped period T_d, effective l/I, and c_pivot from a free-swing CSV log."""
    data = load_esp32_csv(csv_path)
    if not use_all_modes and "mode" in data:
        mask = np.isclose(data["mode"], 1.0)  # Mode 1 = OPEN_LOOP (m1 0)
        if np.sum(mask) >= 50:
            data = {k: v[mask] for k, v in data.items()}

    t = (data["t_ms"] - data["t_ms"][0]) / 1000.0
    theta = data["theta"]
    if len(t) < 20:
        raise ValueError("Free-swing log too short (< 20 samples).")

    dt_med = float(np.median(np.diff(t)))
    if dt_med <= 0.0:
        dt_med = p.Ts

    # Express hanging-down angle phi(t) around 0 rad (handles both upright-zeroed ~+/-pi and bottom-zeroed ~0)
    if float(np.median(np.abs(theta))) > 0.5 * math.pi:
        phi_raw = np.unwrap(_wrap_pi(theta - math.pi))
    else:
        phi_raw = np.unwrap(_wrap_pi(theta))

    # Coarse centering purely for peak detection
    phi_centered = phi_raw - float(np.mean(phi_raw))

    # Expected period ~ 2*pi*sqrt(l_eff / g) ~ 0.92 s -> enforce min spacing >= 0.55 * T_expected
    J_p_model = p.I + p.m * (p.l ** 2)
    l_eff_model = J_p_model / (p.m * p.l)
    T_model = 2.0 * math.pi * math.sqrt(l_eff_model / p.g)
    min_dist = max(5, int(round(0.55 * T_model / dt_med)))
    amp_max = float(np.max(np.abs(phi_centered)))
    prom = max(0.015, 0.04 * amp_max)

    pos_idx, _ = find_peaks(phi_centered, distance=min_dist, prominence=prom)
    neg_idx, _ = find_peaks(-phi_centered, distance=min_dist, prominence=prom)

    # Pick whichever polarity has more clean peaks (prefer positive if tied)
    peak_idx = pos_idx if len(pos_idx) >= len(neg_idx) else neg_idx
    if len(peak_idx) < 3:
        raise ValueError(
            f"Found only {len(peak_idx)} oscillation peaks in {csv_path}; need at least 3 cycles for reliable fit."
        )

    t_peaks = t[peak_idx]
    periods = np.diff(t_peaks)
    T_d = float(np.mean(periods))
    T_d_std = float(np.std(periods))
    omega_d = 2.0 * math.pi / T_d

    # Exact offset-invariant logarithmic decrement via consecutive peak-to-peak swings:
    #   phi(t_k+) - phi(t_k-) = A0 * (1 + exp(-sigma * T_d / 2)) * exp(-sigma * t_k+)
    # Static equilibrium bias cancels identically regardless of record length.
    n_pairs = min(len(pos_idx), len(neg_idx))
    if n_pairs >= 3:
        t_pair = 0.5 * (t[pos_idx[:n_pairs]] + t[neg_idx[:n_pairs]])
        amp_pair = 0.5 * np.abs(phi_raw[pos_idx[:n_pairs]] - phi_raw[neg_idx[:n_pairs]])
        phi_eq = float(0.5 * (phi_raw[pos_idx[n_pairs - 1]] + phi_raw[neg_idx[n_pairs - 1]]))
        phi = phi_raw - phi_eq
        t_fit = t_pair - t_pair[0]
        a_fit = amp_pair
        t_env0 = float(t_pair[0])
    else:
        phi = phi_centered
        t_fit = t_peaks - t_peaks[0]
        a_fit = np.abs(phi[peak_idx])
        t_env0 = float(t_peaks[0])

    valid = a_fit > 1e-4
    slope, intercept = np.polyfit(t_fit[valid], np.log(a_fit[valid]), 1)
    sigma = max(0.0, float(-slope))
    delta = sigma * T_d
    zeta = delta / math.sqrt((2.0 * math.pi) ** 2 + delta ** 2)
    omega_n = omega_d / math.sqrt(max(1e-9, 1.0 - zeta ** 2))

    # Effective pendulum length and inertia verification
    l_eff_meas = p.g / (omega_n ** 2)
    J_p_meas = (p.m * p.g * p.l) / (omega_n ** 2)
    I_meas = J_p_meas - p.m * (p.l ** 2)
    c_pivot_est = 2.0 * zeta * omega_n * J_p_meas

    results = {
        "n_peaks": float(len(peak_idx)),
        "T_d_s": T_d,
        "T_d_std_s": T_d_std,
        "T_model_s": T_model,
        "omega_d_radps": omega_d,
        "omega_n_radps": omega_n,
        "log_decrement": delta,
        "zeta": zeta,
        "l_eff_meas_m": l_eff_meas,
        "l_eff_model_m": l_eff_model,
        "I_meas_kgm2": I_meas,
        "I_model_kgm2": p.I,
        "c_pivot_est_Nms_rad": c_pivot_est,
    }

    print("\n=== Free-Swing System Identification ===")
    print(f"File                 : {csv_path}")
    print(f"Peaks used           : {int(results['n_peaks'])}")
    print(f"Damped period T_d    : {T_d:.4f} +/- {T_d_std:.4f} s  (model T_n = {T_model:.4f} s)")
    print(f"Natural freq omega_n : {omega_n:.4f} rad/s")
    print(f"Log decrement delta  : {delta:.5f}  (zeta = {zeta:.5f})")
    print(f"Effective l_eff      : {l_eff_meas:.5f} m  (model = {l_eff_model:.5f} m, err = {100.0*(l_eff_meas-l_eff_model)/l_eff_model:+.2f}%)")
    print(f"Inferred COM I       : {I_meas:.6e} kg*m^2  (model = {p.I:.6e} kg*m^2)")
    print(f"Fitted c_pivot       : {c_pivot_est:.6e} N*m*s/rad")
    print(f"  -> Suggested params.py update: c_pivot: float = {c_pivot_est:.6e}")

    if out_dir is not None:
        out_dir.mkdir(parents=True, exist_ok=True)
        fig, ax = plt.subplots(figsize=(7.0, 3.6))
        ax.plot(t, np.degrees(phi), color="#1f77b4", linewidth=1.2, label="Measured $\\phi(t)$")
        ax.scatter(t_peaks, np.degrees(phi[peak_idx]), color="#d62728", s=28, zorder=5, label="Detected peaks")
        env = np.degrees(math.exp(intercept) * np.exp(-sigma * np.maximum(0.0, t - t_env0)))
        ax.plot(t[t >= t_env0], env[t >= t_env0], "k--", linewidth=1.1, label=f"Decay envelope ($\\zeta={zeta:.4f}$)")
        ax.plot(t[t >= t_env0], -env[t >= t_env0], "k--", linewidth=1.1)
        ax.set_xlabel("Time [s]")
        ax.set_ylabel("Hanging Angle $\\phi$ [deg]")
        ax.set_title(f"Free-Swing Identification ($T_d={T_d:.3f}$ s, $c_{{\\mathrm{{pivot}}}}={c_pivot_est:.2e}$ N$\\cdot$m$\\cdot$s/rad)")
        ax.grid(True, alpha=0.35)
        ax.legend(loc="upper right", fontsize=8)
        fig.tight_layout()
        fig.savefig(out_dir / "sysid_free_swing.png", dpi=300)
        fig.savefig(out_dir / "sysid_free_swing.pdf")
        plt.close(fig)

    return results


def identify_open_loop_motor(
    csv_paths: List[Path],
    p: PlantParams = DEFAULT_PARAMS,
    vel_move_thresh: float = 0.015,
    out_dir: Path | None = None,
) -> Dict[str, float]:
    """Estimate motor deadzone voltage and steady-state velocity vs. voltage from open-loop logs."""
    u_pts: List[float] = []
    v_pts: List[float] = []
    ramp_breakaway_v: List[float] = []

    for path in csv_paths:
        data = load_esp32_csv(path)
        if "mode" in data:
            mask = np.isin(np.round(data["mode"]).astype(int), [1, 4])  # OPEN_LOOP or BENCH jog
            if np.sum(mask) >= 10:
                data = {k: v[mask] for k, v in data.items()}

        t = (data["t_ms"] - data["t_ms"][0]) / 1000.0
        u = data["u_sat"]
        xd = data["xd"]
        if len(t) < 10:
            continue

        # Detect contiguous constant-voltage plateaus (|du| < 0.08 V)
        du = np.abs(np.diff(u, prepend=u[0]))
        cuts = np.where(du > 0.08)[0]
        bounds = np.concatenate(([0], cuts, [len(u)]))

        found_plateau = False
        for i0, i1 in zip(bounds[:-1], bounds[1:]):
            dur = t[i1 - 1] - t[i0]
            if dur < 0.12 or (i1 - i0) < 10:
                continue
            u_seg = u[i0:i1]
            v_seg = xd[i0:i1]
            u_mean = float(np.mean(u_seg))
            if abs(u_mean) < 0.05:
                continue
            # Use steady-state window (50%..90% of segment) to avoid startup transient & end stop
            s0 = int(0.50 * len(v_seg))
            s1 = max(s0 + 2, int(0.90 * len(v_seg)))
            v_ss = float(np.median(v_seg[s0:s1]))
            u_pts.append(u_mean)
            v_pts.append(v_ss)
            found_plateau = True

        # Also check slow ramp breakaway if no clean plateaus or monotonic voltage increase
        if not found_plateau:
            moved = np.where(np.abs(xd) > vel_move_thresh)[0]
            if len(moved) > 0:
                ramp_breakaway_v.append(float(abs(u[moved[0]])))
            # Sample active ramp points in moving regime
            active = np.abs(xd) > vel_move_thresh
            if np.sum(active) >= 10:
                u_pts.extend(u[active].tolist())
                v_pts.extend(xd[active].tolist())

    if len(u_pts) < 2:
        raise ValueError("Insufficient open-loop voltage/velocity points extracted for motor identification.")

    u_arr = np.array(u_pts, dtype=float)
    v_arr = np.array(v_pts, dtype=float)
    abs_u = np.abs(u_arr)
    abs_v = np.abs(v_arr)

    moving_mask = abs_v >= vel_move_thresh
    stalled_mask = ~moving_mask

    if np.sum(moving_mask) < 2:
        raise ValueError("Need at least 2 moving operating points (|xd| >= threshold) to fit velocity slope.")

    # Linear fit on moving points: |v_ss| = slope * |u| + intercept
    slope, intercept = np.polyfit(abs_u[moving_mask], abs_v[moving_mask], 1)
    slope = float(slope)
    intercept = float(intercept)

    v_dz_fit = max(0.0, -intercept / slope) if slope > 1e-6 else 0.0
    if ramp_breakaway_v:
        v_dz_est = float(np.mean(ramp_breakaway_v))
    elif np.any(stalled_mask):
        max_stalled = float(np.max(abs_u[stalled_mask]))
        min_moving = float(np.min(abs_u[moving_mask]))
        v_dz_est = 0.5 * (max_stalled + min_moving) if min_moving >= max_stalled else v_dz_fit
    else:
        v_dz_est = v_dz_fit

    pwm_deadzone_10bit = int(round(np.clip(v_dz_est / p.V_max, 0.0, 0.5) * 1023.0))

    # Model comparison: steady-state v_ss = (alpha / b_eff) * u
    b_eff_elec = ((p.n / p.r) ** 2) * ((p.K_t * p.K_e) / p.R_tot + p.b_m)
    slope_model = p.alpha / p.b_eff
    b_eff_meas = (p.alpha / slope) if slope > 1e-6 else float("nan")
    b_rail_est = max(0.0, b_eff_meas - b_eff_elec) if math.isfinite(b_eff_meas) else 0.0

    results = {
        "n_points": float(len(u_arr)),
        "v_deadzone_est_V": v_dz_est,
        "v_deadzone_fit_V": v_dz_fit,
        "pwm_deadzone_duty_10bit": float(pwm_deadzone_10bit),
        "vel_slope_meas_mps_per_V": slope,
        "vel_slope_model_mps_per_V": slope_model,
        "b_eff_meas_Ns_m": b_eff_meas,
        "b_eff_elec_Ns_m": b_eff_elec,
        "b_rail_est_Ns_m": b_rail_est,
    }

    print("\n=== Open-Loop Motor & Rail Friction Identification ===")
    print(f"Operating points     : {len(u_arr)} ({int(np.sum(moving_mask))} moving, {int(np.sum(stalled_mask))} stalled)")
    print(f"Deadzone voltage     : {v_dz_est:.3f} V (linear x-intercept = {v_dz_fit:.3f} V)")
    print(f"  -> Suggested pins.h update  : PWM_DEADZONE_DUTY = {pwm_deadzone_10bit}  (10-bit @ V_max={p.V_max:.1f} V)")
    print(f"Steady-state slope   : {slope:.5f} (m/s)/V  (model alpha/b_eff = {slope_model:.5f} (m/s)/V)")
    print(f"Effective b_eff      : {b_eff_meas:.4f} N*s/m  (electrical+motor b_eff = {b_eff_elec:.4f} N*s/m)")
    print(f"Estimated b_rail     : {b_rail_est:.4f} N*s/m")
    print(f"  -> Suggested params.py update: b_rail: float = {b_rail_est:.4f}")

    if out_dir is not None:
        out_dir.mkdir(parents=True, exist_ok=True)
        fig, ax = plt.subplots(figsize=(6.8, 3.8))
        ax.scatter(abs_u[moving_mask], abs_v[moving_mask], color="#1f77b4", s=36, label="Measured moving points", zorder=5)
        if np.any(stalled_mask):
            ax.scatter(abs_u[stalled_mask], abs_v[stalled_mask], color="#7f7f7f", marker="x", s=40, label="Stalled (deadzone)", zorder=5)
        u_grid = np.linspace(0.0, max(float(np.max(abs_u)) * 1.05, 1.0), 100)
        v_fit_line = np.maximum(0.0, slope * u_grid + intercept)
        ax.plot(u_grid, v_fit_line, color="#d62728", linewidth=1.6, label=f"Fit: slope={slope:.4f} (m/s)/V, $V_{{dz}}$={v_dz_fit:.2f} V")
        ax.plot(u_grid, slope_model * u_grid, color="#2ca02c", linestyle="--", linewidth=1.3, label=f"Pre-lab model: $\\alpha/b_{{eff}}$={slope_model:.4f}")
        ax.axvspan(0.0, v_dz_est, color="#cccccc", alpha=0.35, label=f"Deadzone ($\\leq {v_dz_est:.2f}$ V)")
        ax.set_xlabel("Applied Motor Voltage $|u_{\\mathrm{sat}}|$ [V]")
        ax.set_ylabel("Steady-State Cart Speed $|\\dot{x}_{ss}|$ [m/s]")
        ax.set_title("Open-Loop Motor Deadzone & Rail Damping Identification")
        ax.grid(True, alpha=0.35)
        ax.legend(loc="upper left", fontsize=8)
        fig.tight_layout()
        fig.savefig(out_dir / "sysid_step_response.png", dpi=300)
        fig.savefig(out_dir / "sysid_step_response.pdf")
        plt.close(fig)

    return results


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Identify Rig #2 pendulum & motor parameters from ESP32 CSV logs.")
    parser.add_argument("--free-swing", type=Path, help="CSV log from free-swing experiment (`m1 0`)")
    parser.add_argument("--step", type=Path, nargs="+", help="One or more CSV logs from open-loop step/ramp (`m1 <V>`)")
    parser.add_argument("--all-modes", action="store_true", help="Do not filter free-swing log by mode==1")
    parser.add_argument("--out-dir", type=Path, default=None, help="Directory to save diagnostic PNG/PDF plots")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.free_swing is None and not args.step:
        print("Error: specify at least one of --free-swing <csv> or --step <csv ...>", file=sys.stderr)
        return 2

    if args.free_swing is not None:
        identify_free_swing(args.free_swing, DEFAULT_PARAMS, use_all_modes=args.all_modes, out_dir=args.out_dir)

    if args.step:
        identify_open_loop_motor(args.step, DEFAULT_PARAMS, out_dir=args.out_dir)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
