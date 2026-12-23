"""End-to-end synthetic smoke tests for analysis/identify_rig.py and analysis/plot_experiments.py."""

from __future__ import annotations

import csv
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp

REPO_ROOT = Path(__file__).resolve().parent.parent
SIM_DIR = REPO_ROOT / "simulation"
ANALYSIS_DIR = REPO_ROOT / "analysis"
for p_dir in (SIM_DIR, ANALYSIS_DIR):
    if str(p_dir) not in sys.path:
        sys.path.insert(0, str(p_dir))

from design_and_sim import design_controllers_and_observers, simulate_nonlinear
from identify_rig import identify_free_swing, identify_open_loop_motor
from model import wrap_angle
from params import DEFAULT_PARAMS, DEFAULT_WEIGHTS

CSV_HEADER = [
    "t_ms", "mode", "x", "xd", "theta", "thetad",
    "x_hat", "xd_hat", "th_hat", "thd_hat",
    "u_cmd", "u_sat", "lim_l", "lim_r", "overrun",
]


def _write_csv(path: Path, rows: list[list[float | int]]) -> None:
    with path.open("w", encoding="utf-8", newline="") as f:
        f.write("# SYNTHETIC TEST LOG\n")
        writer = csv.writer(f)
        writer.writerow(CSV_HEADER)
        writer.writerows(rows)


def test_identify_free_swing_recovers_period_and_damping(tmp_path: Path) -> None:
    """Synthetic fixed-cart free swing with known c_pivot should be accurately recovered."""
    p = DEFAULT_PARAMS
    c_true = 4.0e-4  # [N*m*s/rad]
    J_p = p.I + p.m * (p.l ** 2)

    def swing_ode(_t: float, y: np.ndarray) -> np.ndarray:
        phi, phid = float(y[0]), float(y[1])
        phidd = -(p.m * p.g * p.l * math.sin(phi) + c_true * phid) / J_p
        return np.array([phid, phidd])

    t_eval = np.arange(0.0, 8.0, p.Ts)
    sol = solve_ivp(swing_ode, (0.0, 8.0), [math.radians(20.0), 0.0], t_eval=t_eval, rtol=1e-9, atol=1e-11)

    rows = []
    for k, tk in enumerate(t_eval):
        th = wrap_angle(math.pi + float(sol.y[0, k]))  # upright-referenced hanging angle
        thd = float(sol.y[1, k])
        rows.append([int(round(tk * 1000.0)), 1, 0.0, 0.0, th, thd, 0.0, 0.0, th, thd, 0.0, 0.0, 0, 0, 0])

    csv_path = tmp_path / "free_swing.csv"
    _write_csv(csv_path, rows)

    out_dir = tmp_path / "sysid_plots"
    res = identify_free_swing(csv_path, p=p, out_dir=out_dir)

    assert abs(res["l_eff_meas_m"] - res["l_eff_model_m"]) / res["l_eff_model_m"] < 0.03
    assert abs(res["c_pivot_est_Nms_rad"] - c_true) / c_true < 0.12
    assert (out_dir / "sysid_free_swing.png").exists()
    assert (out_dir / "sysid_free_swing.pdf").exists()


def test_identify_open_loop_motor_recovers_deadzone_and_brail(tmp_path: Path) -> None:
    """Synthetic multi-step open-loop log with known deadzone and b_rail should be recovered."""
    p = DEFAULT_PARAMS
    v_dz_true = 1.2
    b_rail_true = 8.0
    b_eff_elec = p.b_eff - p.b_rail
    b_eff_true = b_eff_elec + b_rail_true
    slope_true = p.alpha / b_eff_true

    rows = []
    t_ms = 0
    x = 0.0
    for u_step in (0.5, 1.0, 2.5, 4.0, 6.0):
        v_target = slope_true * max(0.0, u_step - v_dz_true)
        for step_k in range(120):  # 0.6 s per plateau
            # Simple exponential rise toward steady-state velocity
            v = v_target * (1.0 - math.exp(-step_k * p.Ts / 0.03))
            x += v * p.Ts
            rows.append([t_ms, 1, x, v, math.pi, 0.0, x, v, math.pi, 0.0, u_step, u_step, 0, 0, 0])
            t_ms += int(round(p.Ts * 1000.0))

    csv_path = tmp_path / "open_loop_steps.csv"
    _write_csv(csv_path, rows)

    out_dir = tmp_path / "motor_plots"
    res = identify_open_loop_motor([csv_path], p=p, out_dir=out_dir)

    assert abs(res["v_deadzone_fit_V"] - v_dz_true) < 0.15
    assert abs(res["b_rail_est_Ns_m"] - b_rail_true) < 1.5
    assert (out_dir / "sysid_step_response.png").exists()
    assert (out_dir / "sysid_step_response.pdf").exists()


def test_plot_experiments_cli_end_to_end(tmp_path: Path) -> None:
    """Run plot_experiments.py CLI on synthetic FD, Luenberger, and Kalman CSVs."""
    p = DEFAULT_PARAMS
    design = design_controllers_and_observers(p, DEFAULT_WEIGHTS)
    x0 = np.array([0.0, 0.0, math.radians(7.0), 0.0])

    paths: dict[str, Path] = {}
    for mode_key, mode_id in (("fd", 2), ("luen", 3), ("kalman", 3)):
        sim = simulate_nonlinear(
            mode=mode_key,
            design=design,
            p=p,
            x0=x0,
            x_hat0=x0,
            t_end=3.0,
            disturbance_t=None,
            quantize=True,
        )
        rows = []
        for k in range(len(sim["u_sat"])):
            t_ms = int(round(sim["t"][k] * 1000.0))
            xf = sim["x_fd"][k]
            xh = sim["x_hat"][k]
            rows.append([
                t_ms, mode_id,
                xf[0], xf[1], xf[2], xf[3],
                xh[0], xh[1], xh[2], xh[3],
                sim["u_cmd"][k], sim["u_sat"][k],
                0, 0, 0,
            ])
        csv_path = tmp_path / f"{mode_key}.csv"
        _write_csv(csv_path, rows)
        paths[mode_key] = csv_path

    out_dir = tmp_path / "exp_out"
    cmd = [
        sys.executable,
        str(ANALYSIS_DIR / "plot_experiments.py"),
        "--fd", str(paths["fd"]),
        "--luen", str(paths["luen"]),
        "--kalman", str(paths["kalman"]),
        "--out-dir", str(out_dir),
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
    assert proc.returncode == 0, f"plot_experiments.py failed:\nSTDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
    assert "DLQR + Filtered FD" in proc.stdout
    assert "DLQR + Luenberger" in proc.stdout
    assert "DLQR + Kalman" in proc.stdout

    for fname in (
        "exp_tracking.png",
        "exp_tracking.pdf",
        "exp_sim_vs_real.png",
        "exp_sim_vs_real.pdf",
        "summary_table.md",
        "summary_table.csv",
    ):
        assert (out_dir / fname).exists(), f"Missing expected output: {fname}"
