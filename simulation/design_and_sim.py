"""DLQR + Observer design, stability proofs, nonlinear simulation, and ESP32 C++ codegen.

Run from repository root:
    .venv\\Scripts\\python.exe simulation/design_and_sim.py
"""

from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Dict, Tuple

import matplotlib
matplotlib.use("Agg")  # Non-interactive backend so script never blocks on GUI windows
import matplotlib.pyplot as plt
import numpy as np
from scipy.integrate import solve_ivp
from scipy.linalg import eigvals, solve_discrete_are
from scipy.signal import place_poles

# Ensure local imports work regardless of current working directory
SIM_DIR = Path(__file__).resolve().parent
REPO_ROOT = SIM_DIR.parent
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

from model import discretize_zoh, linearize_upright, nonlinear_ode, wrap_angle
from params import DEFAULT_PARAMS, DEFAULT_WEIGHTS, DesignWeights, PlantParams


def controllability_matrix(A: np.ndarray, B: np.ndarray) -> np.ndarray:
    n = A.shape[0]
    blocks = [np.linalg.matrix_power(A, k) @ B for k in range(n)]
    return np.hstack(blocks)


def observability_matrix(A: np.ndarray, C: np.ndarray) -> np.ndarray:
    n = A.shape[0]
    blocks = [C @ np.linalg.matrix_power(A, k) for k in range(n)]
    return np.vstack(blocks)


def design_controllers_and_observers(
    p: PlantParams = DEFAULT_PARAMS,
    w: DesignWeights = DEFAULT_WEIGHTS,
) -> Dict[str, np.ndarray | float | int]:
    """Compute DLQR K, Luenberger L_LUEN, predictor Kalman L_KALMAN, and stability metrics."""
    A, B, C, D = linearize_upright(p)
    Ad, Bd, Cd, Dd = discretize_zoh(p)

    # Open-loop stability, controllability, observability
    eig_ol_c = eigvals(A)
    eig_ol_d = eigvals(Ad)
    rank_ctrb_c = int(np.linalg.matrix_rank(controllability_matrix(A, B)))
    rank_obsv_c = int(np.linalg.matrix_rank(observability_matrix(A, C)))
    rank_ctrb_d = int(np.linalg.matrix_rank(controllability_matrix(Ad, Bd)))
    rank_obsv_d = int(np.linalg.matrix_rank(observability_matrix(Ad, Cd)))

    # Discrete LQR via DARE
    P = solve_discrete_are(Ad, Bd, w.Q, w.R_lqr)
    K = np.linalg.solve(w.R_lqr + Bd.T @ P @ Bd, Bd.T @ P @ Ad)  # shape (1, 4)

    # Check P positive definite and discrete Lyapunov equation residual
    P_eig_min = float(np.min(np.linalg.eigvalsh(0.5 * (P + P.T))))
    A_cl = Ad - Bd @ K
    lyap_mat = A_cl.T @ P @ A_cl - P + w.Q + K.T @ w.R_lqr @ K
    lyap_residual = float(np.linalg.norm(lyap_mat, ord="fro"))
    eig_cl_d = eigvals(A_cl)

    # Discrete Luenberger observer via pole placement (predictor form: Ad - L*Cd)
    z_obs_target = np.exp(w.luen_s_poles * p.Ts)
    L_luen = place_poles(Ad.T, Cd.T, z_obs_target).gain_matrix.T  # shape (4, 2)
    A_obs_luen = Ad - L_luen @ Cd
    eig_obs_luen = eigvals(A_obs_luen)

    # Steady-state Discrete Kalman predictor gain via dual DARE
    P_kf = solve_discrete_are(Ad.T, Cd.T, w.Qn, w.Rn)
    S_kf = Cd @ P_kf @ Cd.T + w.Rn
    L_kalman = (Ad @ P_kf @ Cd.T) @ np.linalg.inv(S_kf)  # shape (4, 2)
    A_obs_kalman = Ad - L_kalman @ Cd
    eig_obs_kalman = eigvals(A_obs_kalman)

    # 8x8 Separation Principle matrices for [x; e] where e = x - x_hat
    Z4 = np.zeros((4, 4))
    A_sep_luen = np.block([[A_cl, Bd @ K], [Z4, A_obs_luen]])
    A_sep_kalman = np.block([[A_cl, Bd @ K], [Z4, A_obs_kalman]])
    eig_sep_luen = eigvals(A_sep_luen)
    eig_sep_kalman = eigvals(A_sep_kalman)

    return {
        "A": A,
        "B": B,
        "C": C,
        "D": D,
        "Ad": Ad,
        "Bd": Bd,
        "Cd": Cd,
        "Dd": Dd,
        "P": P,
        "K": K,
        "L_luen": L_luen,
        "L_kalman": L_kalman,
        "P_eig_min": P_eig_min,
        "lyap_residual": lyap_residual,
        "eig_ol_c": eig_ol_c,
        "eig_ol_d": eig_ol_d,
        "eig_cl_d": eig_cl_d,
        "eig_obs_luen": eig_obs_luen,
        "eig_obs_kalman": eig_obs_kalman,
        "eig_sep_luen": eig_sep_luen,
        "eig_sep_kalman": eig_sep_kalman,
        "rank_ctrb_c": rank_ctrb_c,
        "rank_obsv_c": rank_obsv_c,
        "rank_ctrb_d": rank_ctrb_d,
        "rank_obsv_d": rank_obsv_d,
    }


def quantize_measurements(x_true: float, th_true: float, p: PlantParams) -> Tuple[float, float]:
    """Quantize continuous (x, theta) to simulated quadrature encoder steps."""
    x_q = round(x_true * p.sim_cart_counts_per_m) / p.sim_cart_counts_per_m
    th_q = round(th_true * p.sim_pole_counts_per_rad) / p.sim_pole_counts_per_rad
    return x_q, wrap_angle(th_q)


def simulate_nonlinear(
    mode: str,
    design: Dict[str, np.ndarray | float | int],
    p: PlantParams = DEFAULT_PARAMS,
    x0: np.ndarray | None = None,
    x_hat0: np.ndarray | None = None,
    t_end: float = 5.0,
    disturbance_t: float | None = 2.0,
    disturbance_dtheta_dot: float = 0.65,
    quantize: bool = True,
) -> Dict[str, np.ndarray | bool]:
    """Simulate nonlinear plant with ZOH controller at Ts using RK45 per step.

    Modes:
      - 'fd'       : DLQR with measured (x, theta) + LPF finite-diff velocities
      - 'luen'     : DLQR with Discrete Luenberger observer (updated with clamped u_sat)
      - 'kalman'   : DLQR with Discrete Kalman observer (updated with clamped u_sat)
    """
    Ad = design["Ad"]
    Bd = design["Bd"].reshape(4)
    Cd = design["Cd"]
    K = design["K"].reshape(4)
    L = design["L_luen"] if mode == "luen" else design["L_kalman"]

    n_steps = int(round(t_end / p.Ts))
    t_arr = np.arange(n_steps + 1) * p.Ts
    x_hist = np.zeros((n_steps + 1, 4))
    x_hat_hist = np.zeros((n_steps + 1, 4))
    x_fd_hist = np.zeros((n_steps + 1, 4))
    u_cmd_hist = np.zeros(n_steps)
    u_sat_hist = np.zeros(n_steps)

    state = np.array([0.0, 0.0, math.radians(8.0), 0.0], dtype=float) if x0 is None else np.array(x0, dtype=float)
    x_hist[0] = state

    x_m0, th_m0 = quantize_measurements(state[0], state[2], p) if quantize else (state[0], wrap_angle(state[2]))
    x_prev, th_prev = x_m0, th_m0
    xd_filt, thd_filt = 0.0, 0.0

    if x_hat0 is None:
        x_hat = np.array([x_m0, 0.0, th_m0, 0.0], dtype=float)
    else:
        x_hat = np.array(x_hat0, dtype=float)

    x_hat_hist[0] = x_hat
    x_fd_hist[0] = np.array([x_m0, 0.0, th_m0, 0.0])

    dist_step = int(round(disturbance_t / p.Ts)) if disturbance_t is not None else -1
    failed = False

    for k in range(n_steps):
        if k == dist_step:
            state = state.copy()
            state[3] += disturbance_dtheta_dot

        # 1. Sample sensors & filtered finite-diff velocities
        if quantize:
            x_meas, th_meas = quantize_measurements(state[0], state[2], p)
        else:
            x_meas, th_meas = float(state[0]), wrap_angle(float(state[2]))

        if k == 0:
            xd_filt = 0.0
            thd_filt = 0.0
        else:
            raw_xd = (x_meas - x_prev) / p.Ts
            raw_thd = wrap_angle(th_meas - th_prev) / p.Ts
            xd_filt = p.filt_alpha * raw_xd + (1.0 - p.filt_alpha) * xd_filt
            thd_filt = p.filt_alpha * raw_thd + (1.0 - p.filt_alpha) * thd_filt

        x_prev, th_prev = x_meas, th_meas
        x_fd = np.array([x_meas, xd_filt, th_meas, thd_filt], dtype=float)
        x_fd_hist[k] = x_fd

        # 2. Control law
        if mode == "fd":
            u_cmd = float(-K @ x_fd)
        elif mode in ("luen", "kalman"):
            u_cmd = float(-K @ x_hat)
        else:
            raise ValueError(f"Unknown simulation mode: {mode}")

        # 3. Voltage saturation
        u_sat = float(np.clip(u_cmd, -p.V_max, p.V_max))
        u_cmd_hist[k] = u_cmd
        u_sat_hist[k] = u_sat

        # 4. Observer predictor update using clamped u_sat (never unclamped u_cmd)
        y_meas = np.array([x_meas, th_meas], dtype=float)
        y_hat = Cd @ x_hat
        innov = np.array([y_meas[0] - y_hat[0], wrap_angle(y_meas[1] - y_hat[1])], dtype=float)
        x_hat = Ad @ x_hat + Bd * u_sat + L @ innov
        x_hat_hist[k + 1] = x_hat

        # 5. Propagate nonlinear plant over [t_k, t_k + Ts] with ZOH u_sat
        sol = solve_ivp(
            nonlinear_ode,
            (t_arr[k], t_arr[k + 1]),
            state,
            args=(u_sat, p),
            method="RK45",
            rtol=1e-7,
            atol=1e-9,
        )
        state = sol.y[:, -1]
        x_hist[k + 1] = state

        if abs(state[0]) > p.x_lim or abs(wrap_angle(state[2])) > p.theta_max_rad:
            failed = True

    x_fd_hist[-1] = x_fd_hist[-2]
    return {
        "t": t_arr,
        "x": x_hist,
        "x_hat": x_hat_hist,
        "x_fd": x_fd_hist,
        "u_cmd": u_cmd_hist,
        "u_sat": u_sat_hist,
        "failed": failed,
        "max_abs_x": float(np.max(np.abs(x_hist[:, 0]))),
        "max_abs_theta_deg": float(np.degrees(np.max(np.abs(x_hist[:, 2])))),
        "max_abs_u_cmd": float(np.max(np.abs(u_cmd_hist))),
        "max_abs_u_sat": float(np.max(np.abs(u_sat_hist))),
    }


def sweep_max_recoverable_angle(
    design: Dict[str, np.ndarray | float | int],
    p: PlantParams = DEFAULT_PARAMS,
    mode: str = "luen",
    max_deg: float = 28.0,
    step_deg: float = 1.0,
) -> float:
    """Sweep initial tilt theta0_deg (x0=0) to find max angle recovered within |x|<=x_lim and |theta|<=theta_max."""
    best_deg = 0.0
    deg = step_deg
    while deg <= max_deg + 1e-9:
        x0 = np.array([0.0, 0.0, math.radians(deg), 0.0], dtype=float)
        res = simulate_nonlinear(
            mode=mode,
            design=design,
            p=p,
            x0=x0,
            x_hat0=x0.copy(),
            t_end=4.0,
            disturbance_t=None,
            quantize=True,
        )
        final_x = abs(float(res["x"][-1, 0]))
        final_th_deg = abs(math.degrees(float(res["x"][-1, 2])))
        if (not res["failed"]) and final_x < 0.02 and final_th_deg < 1.0:
            best_deg = deg
        else:
            break
        deg += step_deg
    return best_deg


def _format_float(val: float) -> str:
    return f"{float(val):.8e}f"


def _format_1d(arr: np.ndarray) -> str:
    vals = ", ".join(_format_float(v) for v in arr.ravel())
    return "{ " + vals + " }"


def _format_2d(mat: np.ndarray) -> str:
    rows = []
    for row in mat:
        rows.append("    " + _format_1d(row))
    return "{\n" + ",\n".join(rows) + "\n}"


def generate_cpp_header(
    out_path: Path,
    design: Dict[str, np.ndarray | float | int],
    p: PlantParams = DEFAULT_PARAMS,
    w: DesignWeights = DEFAULT_WEIGHTS,
) -> None:
    """Auto-generate firmware/include/config_generated.h from Python design."""
    Ad = design["Ad"]
    Bd = design["Bd"].reshape(4)
    Cd = design["Cd"]
    K = design["K"].reshape(4)
    L_luen = design["L_luen"]
    L_kalman = design["L_kalman"]

    q_diag = np.diag(w.Q)
    r_val = float(w.R_lqr[0, 0])

    content = f"""#pragma once
// ============================================================================
// AUTO-GENERATED FILE — DO NOT EDIT MANUALLY
// Generated by: simulation/design_and_sim.py
// Source params: simulation/params.py
//
// Plant summary (pre-lab placeholders flagged TBD in simulation/params.py):
//   M = {p.M:.4f} kg, m = {p.m:.4f} kg, l = {p.l:.4f} m, R_rod = {p.R_rod:.4f} m
//   I = {p.I:.6e} kg*m^2, M_eff = {p.M_eff:.6f} kg, b_eff = {p.b_eff:.6f} N*s/m
//   alpha = {p.alpha:.6f} N/V, R_tot = {p.R_tot:.4f} ohm, g = {p.g:.2f} m/s^2
//   Q = diag([{q_diag[0]:.2f}, {q_diag[1]:.2f}, {q_diag[2]:.2f}, {q_diag[3]:.2f}]), R = {r_val:.4f}
// ============================================================================

namespace cfg {{

constexpr float TS_SEC        = {_format_float(p.Ts)};
constexpr float V_MAX         = {_format_float(p.V_max)};
constexpr float X_LIM         = {_format_float(p.x_lim)};
constexpr float THETA_MAX_RAD = {_format_float(p.theta_max_rad)};
constexpr float FILT_ALPHA    = {_format_float(p.filt_alpha)};

constexpr float Ad[4][4] = {_format_2d(Ad)};

constexpr float Bd[4] = {_format_1d(Bd)};

constexpr float Cd[2][4] = {_format_2d(Cd)};

constexpr float K_LQR[4] = {_format_1d(K)};

constexpr float L_LUEN[4][2] = {_format_2d(L_luen)};

constexpr float L_KALMAN[4][2] = {_format_2d(L_kalman)};

}}  // namespace cfg
"""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(content, encoding="utf-8")


def save_plots(
    out_dir: Path,
    design: Dict[str, np.ndarray | float | int],
    sims: Dict[str, Dict[str, np.ndarray | bool]],
    p: PlantParams,
) -> None:
    """Save sim_comparison.png and pole_zero_map.png using non-interactive Agg backend."""
    out_dir.mkdir(parents=True, exist_ok=True)

    # 1. Nonlinear comparison plot
    fig, axes = plt.subplots(4, 1, figsize=(10, 10), sharex=True)
    styles = {
        "fd": ("DLQR + Filtered FD", "#1f77b4", "-"),
        "luen": ("DLQR + Luenberger", "#d62728", "--"),
        "kalman": ("DLQR + Kalman", "#2ca02c", "-."),
    }

    for key, (label, color, ls) in styles.items():
        s = sims[key]
        t = s["t"]
        axes[0].plot(t, s["x"][:, 0], label=label, color=color, linestyle=ls, linewidth=1.6)
        axes[1].plot(t, np.degrees(s["x"][:, 2]), label=label, color=color, linestyle=ls, linewidth=1.6)
        axes[2].step(t[:-1], s["u_sat"], where="post", label=label, color=color, linestyle=ls, linewidth=1.4)
        if key in ("luen", "kalman"):
            est_err_deg = np.degrees(s["x"][:, 2] - s["x_hat"][:, 2])
            axes[3].plot(t, est_err_deg, label=f"{label} (theta - th_hat)", color=color, linestyle=ls, linewidth=1.4)

    axes[0].axhline(p.x_lim, color="k", linestyle=":", linewidth=1.0, label="±x_lim")
    axes[0].axhline(-p.x_lim, color="k", linestyle=":", linewidth=1.0)
    axes[0].set_ylabel("Cart x [m]")
    axes[0].grid(True, alpha=0.35)
    axes[0].legend(loc="upper right", fontsize=8)
    axes[0].set_title("Nonlinear Plant Simulation (8 deg initial tilt, observer mismatch, 2.0 s pole nudge)")

    axes[1].axhline(p.theta_max_deg, color="k", linestyle=":", linewidth=1.0, label="±theta_max")
    axes[1].axhline(-p.theta_max_deg, color="k", linestyle=":", linewidth=1.0)
    axes[1].set_ylabel("Pole theta [deg]")
    axes[1].grid(True, alpha=0.35)
    axes[1].legend(loc="upper right", fontsize=8)

    axes[2].axhline(p.V_max, color="k", linestyle=":", linewidth=1.0, label="±V_max")
    axes[2].axhline(-p.V_max, color="k", linestyle=":", linewidth=1.0)
    axes[2].set_ylabel("Voltage u_sat [V]")
    axes[2].grid(True, alpha=0.35)
    axes[2].legend(loc="upper right", fontsize=8)

    axes[3].set_ylabel("Est. err [deg]")
    axes[3].set_xlabel("Time [s]")
    axes[3].grid(True, alpha=0.35)
    axes[3].legend(loc="upper right", fontsize=8)

    fig.tight_layout()
    fig.savefig(out_dir / "sim_comparison.png", dpi=160)
    plt.close(fig)

    # 2. Discrete z-plane pole map with zoomed inset near z = 1 (IEEE two-column ready)
    fig, ax = plt.subplots(figsize=(6.8, 6.2))
    ang = np.linspace(0.0, 2.0 * math.pi, 600)
    ax.plot(np.cos(ang), np.sin(ang), "k--", linewidth=1.0, label="Unit circle |z|=1")

    ol = design["eig_ol_d"]
    cl = design["eig_cl_d"]
    obs_l = design["eig_obs_luen"]
    obs_k = design["eig_obs_kalman"]

    ax.scatter(ol.real, ol.imag, marker="x", s=80, linewidths=1.8, color="#555555", label="Open-loop Ad", zorder=4)
    ax.scatter(cl.real, cl.imag, marker="o", s=65, color="#1f77b4", label="Closed-loop (Ad - Bd*K)", zorder=5)
    ax.scatter(obs_l.real, obs_l.imag, marker="^", s=70, color="#d62728", label="Luenberger (Ad - L_LUEN*Cd)", zorder=5)
    ax.scatter(obs_k.real, obs_k.imag, marker="s", s=55, color="#2ca02c", label="Kalman (Ad - L_KALMAN*Cd)", zorder=5)

    ax.axhline(0.0, color="k", linewidth=0.5, alpha=0.4)
    ax.axvline(0.0, color="k", linewidth=0.5, alpha=0.4)
    ax.set_aspect("equal", "box")
    ax.set_xlim(-0.20, 1.12)
    ax.set_ylim(-0.66, 0.66)
    ax.set_xlabel("Re(z)")
    ax.set_ylabel("Im(z)")
    ax.set_title("Discrete-Time Eigenvalues (Ts = 5 ms)")
    ax.grid(True, alpha=0.35)
    ax.legend(loc="upper left", fontsize=8, framealpha=0.92)

    # Zoomed inset around Re(z) in [0.94, 1.06], Im(z) in [-0.06, 0.06]
    axins = ax.inset_axes([0.09, 0.06, 0.42, 0.36])
    axins.plot(np.cos(ang), np.sin(ang), "k--", linewidth=1.0)
    axins.scatter(ol.real, ol.imag, marker="x", s=75, linewidths=1.8, color="#555555", zorder=4)
    axins.scatter(cl.real, cl.imag, marker="o", s=60, color="#1f77b4", zorder=5)
    axins.scatter(obs_l.real, obs_l.imag, marker="^", s=60, color="#d62728", zorder=5)
    axins.scatter(obs_k.real, obs_k.imag, marker="s", s=50, color="#2ca02c", zorder=5)
    axins.axhline(0.0, color="k", linewidth=0.5, alpha=0.4)
    axins.axvline(1.0, color="k", linewidth=0.5, linestyle=":", alpha=0.45)
    axins.set_xlim(0.94, 1.06)
    axins.set_ylim(-0.06, 0.06)
    axins.set_aspect("equal", "box")
    axins.grid(True, alpha=0.35)
    axins.tick_params(labelsize=7.5)
    axins.set_title("Zoom near z = 1", fontsize=8.5, pad=3)
    ax.indicate_inset_zoom(axins, edgecolor="0.35", linewidth=0.9)

    fig.tight_layout()
    fig.savefig(out_dir / "pole_zero_map.png", dpi=300)
    plt.close(fig)


def main() -> None:
    p = DEFAULT_PARAMS
    w = DEFAULT_WEIGHTS
    design = design_controllers_and_observers(p, w)

    # Nominal nonlinear scenario: 8 deg initial tilt, initial observer mismatch, pole nudge at t = 2.0 s
    x0 = np.array([0.0, 0.0, math.radians(8.0), 0.0], dtype=float)
    x_hat0_mismatch = np.array([0.015, 0.0, math.radians(5.0), 0.0], dtype=float)

    sims = {
        "fd": simulate_nonlinear("fd", design, p, x0=x0, x_hat0=x0, t_end=5.0, disturbance_t=2.0, disturbance_dtheta_dot=0.65),
        "luen": simulate_nonlinear("luen", design, p, x0=x0, x_hat0=x_hat0_mismatch, t_end=5.0, disturbance_t=2.0, disturbance_dtheta_dot=0.65),
        "kalman": simulate_nonlinear("kalman", design, p, x0=x0, x_hat0=x_hat0_mismatch, t_end=5.0, disturbance_t=2.0, disturbance_dtheta_dot=0.65),
    }

    max_rec_fd = sweep_max_recoverable_angle(design, p, mode="fd")
    max_rec_luen = sweep_max_recoverable_angle(design, p, mode="luen")
    max_rec_kalman = sweep_max_recoverable_angle(design, p, mode="kalman")

    out_dir = SIM_DIR / "outputs"
    save_plots(out_dir, design, sims, p)

    header_path = REPO_ROOT / "firmware" / "include" / "config_generated.h"
    generate_cpp_header(header_path, design, p, w)

    lines = [
        "=== ITB EL4031 Inverted Pendulum Rig #2 — Design & Simulation Metrics ===",
        "",
        "--- Derived Physical Parameters ---",
        f"M = {p.M:.4f} kg, m = {p.m:.4f} kg, l = {p.l:.4f} m, R_rod = {p.R_rod:.4f} m, g = {p.g:.2f} m/s^2",
        f"I       = {p.I:.6e} kg*m^2",
        f"R_tot   = {p.R_tot:.4f} ohm",
        f"M_eff   = {p.M_eff:.6f} kg",
        f"b_eff   = {p.b_eff:.6f} N*s/m",
        f"alpha   = {p.alpha:.6f} N/V",
        f"Ts      = {p.Ts:.4f} s ({1.0/p.Ts:.0f} Hz), V_max = {p.V_max:.2f} V, x_lim = {p.x_lim:.2f} m, theta_max = {p.theta_max_deg:.1f} deg",
        "",
        "--- Weights ---",
        f"Q_diag  = {np.diag(w.Q).tolist()}",
        f"R_lqr   = {w.R_lqr.tolist()}",
        f"Luen s  = {w.luen_s_poles.tolist()}",
        "",
        "--- Structural & Stability Verification ---",
        f"rank(ctrb_c) = {design['rank_ctrb_c']}/4, rank(obsv_c) = {design['rank_obsv_c']}/4",
        f"rank(ctrb_d) = {design['rank_ctrb_d']}/4, rank(obsv_d) = {design['rank_obsv_d']}/4",
        f"Open-loop continuous max Re(s) = {np.max(design['eig_ol_c'].real):.6f} (> 0 confirms unstable upright)",
        f"Open-loop discrete   max |z|   = {np.max(np.abs(design['eig_ol_d'])):.6f} (> 1 confirms unstable upright)",
        f"DARE P min eigenvalue          = {design['P_eig_min']:.6e} (> 0 confirms P positive definite)",
        f"Discrete Lyapunov residual     = {design['lyap_residual']:.6e}",
        f"Closed-loop (Ad-Bd*K)  max |z| = {np.max(np.abs(design['eig_cl_d'])):.6f}",
        f"Luenberger (Ad-L*Cd)   max |z| = {np.max(np.abs(design['eig_obs_luen'])):.6f}",
        f"Kalman (Ad-L_K*Cd)     max |z| = {np.max(np.abs(design['eig_obs_kalman'])):.6f}",
        f"8x8 Sep. Princ. (Luen) max |z| = {np.max(np.abs(design['eig_sep_luen'])):.6f}",
        f"8x8 Sep. Princ. (Kalm) max |z| = {np.max(np.abs(design['eig_sep_kalman'])):.6f}",
        "",
        "--- Gains ---",
        f"K_LQR    = {np.array2string(design['K'].ravel(), precision=6, suppress_small=False)}",
        f"L_LUEN   =\n{np.array2string(design['L_luen'], precision=6, suppress_small=False)}",
        f"L_KALMAN =\n{np.array2string(design['L_kalman'], precision=6, suppress_small=False)}",
        "",
        "--- Nonlinear Simulation (theta0 = 8 deg, observer mismatch, pole nudge @ 2.0 s) ---",
    ]
    for name in ("fd", "luen", "kalman"):
        s = sims[name]
        lines.append(
            f"  {name:6s}: failed={str(s['failed']):5s} | peak |x|={s['max_abs_x']:.4f} m | "
            f"peak |theta|={s['max_abs_theta_deg']:.2f} deg | peak |u_cmd|={s['max_abs_u_cmd']:.2f} V | "
            f"peak |u_sat|={s['max_abs_u_sat']:.2f} V"
        )

    lines.extend(
        [
            "",
            "--- Max Recoverable Initial Tilt Angle (x0 = 0, within |x| <= x_lim) ---",
            f"  DLQR + Filtered FD : {max_rec_fd:.1f} deg",
            f"  DLQR + Luenberger  : {max_rec_luen:.1f} deg",
            f"  DLQR + Kalman      : {max_rec_kalman:.1f} deg",
            "",
            f"Generated C++ header: {header_path}",
            f"Saved plots: {out_dir / 'sim_comparison.png'}, {out_dir / 'pole_zero_map.png'}",
        ]
    )

    report_text = "\n".join(lines) + "\n"
    (out_dir / "metrics.txt").write_text(report_text, encoding="utf-8")
    print(report_text)


if __name__ == "__main__":
    main()
