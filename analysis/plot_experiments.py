"""Closed-loop experiment plotter, metrics table generator, and sim-vs-real overlay.

Consumes ESP32 CSV logs from `m2` (DLQR + Filtered FD), `m3` (DLQR + Luenberger),
and optionally `m3` with `o1` (DLQR + Kalman), producing IEEE two-column-ready
300 DPI PNG + PDF figures and quantitative Markdown/CSV tables.

Usage example (Windows PowerShell):
  .venv\\Scripts\\python.exe analysis/plot_experiments.py ^
      --fd logs/closed_loop_ctrl/fd_run.csv ^
      --luen logs/closed_loop_obs/luen_run.csv ^
      --kalman logs/closed_loop_obs/kalman_run.csv ^
      --out-dir report/figures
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

REPO_ROOT = Path(__file__).resolve().parent.parent
SIM_DIR = REPO_ROOT / "simulation"
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

from design_and_sim import design_controllers_and_observers, simulate_nonlinear  # noqa: E402
from params import DEFAULT_PARAMS, DEFAULT_WEIGHTS, PlantParams  # noqa: E402


# IEEE two-column publication styling
plt.rcParams.update(
    {
        "font.size": 8.5,
        "axes.titlesize": 9.5,
        "axes.labelsize": 8.5,
        "legend.fontsize": 7.5,
        "xtick.labelsize": 8.0,
        "ytick.labelsize": 8.0,
        "lines.linewidth": 1.25,
        "grid.alpha": 0.35,
    }
)


def _trapezoid(y: np.ndarray, x: np.ndarray) -> float:
    if hasattr(np, "trapezoid"):
        return float(np.trapezoid(y, x))
    return float(np.trapz(y, x))


def _wrap_pi(rad: np.ndarray) -> np.ndarray:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def load_closed_loop_csv(
    path: Path,
    t_start: float | None = None,
    t_end: float | None = None,
) -> Dict[str, np.ndarray]:
    """Load an ESP32 CSV log and extract the active closed-loop segment (mode 2 or 3)."""
    rows: List[Dict[str, float]] = []
    with path.open("r", encoding="utf-8", errors="replace") as f:
        filtered = (line for line in f if line.strip() and not line.lstrip().startswith("#"))
        reader = csv.DictReader(filtered)
        if reader.fieldnames is None:
            raise ValueError(f"Empty or headerless CSV: {path}")
        for r in reader:
            try:
                rows.append({k.strip(): float(v) for k, v in r.items() if k is not None and v is not None})
            except ValueError:
                continue

    if not rows:
        raise ValueError(f"No valid numeric rows in {path}")

    keys = list(rows[0].keys())
    data = {k: np.array([row[k] for row in rows], dtype=float) for k in keys}

    # Trim to contiguous closed-loop run if mode column contains IDLE/FAULT padding
    if "mode" in data:
        cl_mask = np.isin(np.round(data["mode"]).astype(int), [2, 3])
        if np.any(cl_mask):
            idx = np.where(cl_mask)[0]
            data = {k: v[idx[0] : idx[-1] + 1] for k, v in data.items()}

    t = (data["t_ms"] - data["t_ms"][0]) / 1000.0
    data["t"] = t

    if t_start is not None or t_end is not None:
        lo = -math.inf if t_start is None else t_start
        hi = math.inf if t_end is None else t_end
        mask = (t >= lo) & (t <= hi)
        if np.sum(mask) < 5:
            raise ValueError(f"Time window [{lo}, {hi}] left fewer than 5 samples for {path}")
        data = {k: v[mask] for k, v in data.items()}
        data["t"] = data["t"] - data["t"][0]

    return data


def compute_metrics(
    label: str,
    data: Dict[str, np.ndarray],
    settle_deg: float = 1.0,
) -> Dict[str, float | str]:
    """Compute quantitative tracking, effort, and chatter metrics for one run."""
    t = data["t"]
    x = data["x"]
    th_deg = np.degrees(data["theta"])
    u = data["u_sat"]

    # Settling time: first time after which |theta| stays <= settle_deg until end
    outside = np.where(np.abs(th_deg) > settle_deg)[0]
    if len(outside) == 0:
        settling_time = 0.0
    elif outside[-1] + 1 < len(t):
        settling_time = float(t[outside[-1] + 1])
    else:
        settling_time = float("nan")

    # Steady-state RMS theta (after settling if settled, otherwise final 30% of run)
    if math.isfinite(settling_time) and settling_time < float(t[-1]) * 0.85:
        ss_mask = t >= settling_time
    else:
        ss_start = int(0.70 * len(t))
        ss_mask = np.zeros(len(t), dtype=bool)
        ss_mask[ss_start:] = True

    ss_rms_theta = float(np.sqrt(np.mean(th_deg[ss_mask] ** 2)))
    peak_theta = float(np.max(np.abs(th_deg)))
    peak_x = float(np.max(np.abs(x)))
    rms_u = float(np.sqrt(np.mean(u ** 2)))
    effort = _trapezoid(u ** 2, t) if len(t) >= 2 else 0.0

    dt = np.diff(t)
    du = np.diff(u)
    valid_dt = dt > 1e-6
    chatter = float(np.sqrt(np.mean((du[valid_dt] / dt[valid_dt]) ** 2))) if np.any(valid_dt) else 0.0

    obs_err_deg = np.degrees(_wrap_pi(data["theta"] - data["th_hat"])) if "th_hat" in data else np.zeros_like(th_deg)
    obs_rms_err = float(np.sqrt(np.mean(obs_err_deg ** 2)))

    return {
        "controller": label,
        "settling_time_s": settling_time,
        "peak_abs_theta_deg": peak_theta,
        "peak_abs_x_m": peak_x,
        "ss_rms_theta_deg": ss_rms_theta,
        "rms_u_V": rms_u,
        "effort_V2s": effort,
        "chatter_rms_Vps": chatter,
        "obs_rms_err_deg": obs_rms_err,
    }


def save_summary_tables(metrics_list: List[Dict[str, float | str]], out_dir: Path) -> str:
    """Save quantitative summary table as CSV and Markdown, and return Markdown text."""
    out_dir.mkdir(parents=True, exist_ok=True)

    fieldnames = [
        "controller",
        "settling_time_s",
        "peak_abs_theta_deg",
        "peak_abs_x_m",
        "ss_rms_theta_deg",
        "rms_u_V",
        "effort_V2s",
        "chatter_rms_Vps",
        "obs_rms_err_deg",
    ]
    with (out_dir / "summary_table.csv").open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for row in metrics_list:
            writer.writerow(row)

    header = (
        "| Controller | $T_s$ [s] | Peak $|\\theta|$ [deg] | Peak $|x|$ [m] | "
        "SS RMS $\\theta$ [deg] | RMS $u$ [V] | $\\int u^2 dt$ [V$^2\\cdot$s] | "
        "Chatter RMS $du/dt$ [V/s] | Obs RMS Err [deg] |"
    )
    sep = "| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |"
    md_lines = [header, sep]
    for m in metrics_list:
        ts_val = m["settling_time_s"]
        ts_str = f"{ts_val:.3f}" if isinstance(ts_val, float) and math.isfinite(ts_val) else "N/A"
        md_lines.append(
            f"| {m['controller']} | {ts_str} | {m['peak_abs_theta_deg']:.2f} | "
            f"{m['peak_abs_x_m']:.4f} | {m['ss_rms_theta_deg']:.3f} | "
            f"{m['rms_u_V']:.3f} | {m['effort_V2s']:.3f} | "
            f"{m['chatter_rms_Vps']:.2f} | {m['obs_rms_err_deg']:.3f} |"
        )
    md_text = "\n".join(md_lines) + "\n"
    (out_dir / "summary_table.md").write_text(md_text, encoding="utf-8")
    return md_text


def plot_tracking_figure(
    runs: List[Tuple[str, str, Dict[str, np.ndarray]]],
    out_dir: Path,
    p: PlantParams = DEFAULT_PARAMS,
) -> None:
    """Create IEEE two-column time-domain tracking figure (300 DPI PNG + PDF)."""
    out_dir.mkdir(parents=True, exist_ok=True)
    # IEEE double-column width is ~7.16 in
    fig, axes = plt.subplots(4, 1, figsize=(7.16, 7.2), sharex=True)

    palette = [
        ("#1f77b4", "-"),
        ("#d62728", "--"),
        ("#2ca02c", "-."),
        ("#9467bd", ":"),
    ]

    has_obs_trace = False
    for idx, (key, label, data) in enumerate(runs):
        color, ls = palette[idx % len(palette)]
        t = data["t"]
        axes[0].plot(t, data["x"], label=label, color=color, linestyle=ls)
        axes[1].plot(t, np.degrees(data["theta"]), label=label, color=color, linestyle=ls)
        axes[2].step(t, data["u_sat"], where="post", label=label, color=color, linestyle=ls)

        if "th_hat" in data and key != "fd":
            err_deg = np.degrees(_wrap_pi(data["theta"] - data["th_hat"]))
            axes[3].plot(t, err_deg, label=f"{label}", color=color, linestyle=ls)
            has_obs_trace = True

    if not has_obs_trace:
        # Fallback: plot observer trace from first run if only FD was passed
        _, label, data = runs[0]
        if "th_hat" in data:
            err_deg = np.degrees(_wrap_pi(data["theta"] - data["th_hat"]))
            axes[3].plot(data["t"], err_deg, label=f"{label} (background obs)", color="#1f77b4")

    axes[0].axhline(p.x_lim, color="k", linestyle=":", linewidth=0.9, label="$\\pm x_{\\lim}$")
    axes[0].axhline(-p.x_lim, color="k", linestyle=":", linewidth=0.9)
    axes[0].set_ylabel("Cart $x$ [m]")
    axes[0].grid(True)
    axes[0].legend(loc="upper right", ncol=2)
    axes[0].set_title("Closed-Loop Experimental Response Comparison (Rig #2)")

    axes[1].axhline(p.theta_max_deg, color="k", linestyle=":", linewidth=0.9, label="$\\pm\\theta_{\\max}$")
    axes[1].axhline(-p.theta_max_deg, color="k", linestyle=":", linewidth=0.9)
    axes[1].set_ylabel("Pole $\\theta$ [deg]")
    axes[1].grid(True)
    axes[1].legend(loc="upper right", ncol=2)

    axes[2].axhline(p.V_max, color="k", linestyle=":", linewidth=0.9, label="$\\pm V_{\\max}$")
    axes[2].axhline(-p.V_max, color="k", linestyle=":", linewidth=0.9)
    axes[2].set_ylabel("Voltage $u_{\\mathrm{sat}}$ [V]")
    axes[2].grid(True)
    axes[2].legend(loc="upper right", ncol=2)

    axes[3].axhline(0.0, color="k", linewidth=0.6, alpha=0.5)
    axes[3].set_ylabel("$\\theta - \\hat{\\theta}$ [deg]")
    axes[3].set_xlabel("Time [s]")
    axes[3].grid(True)
    axes[3].legend(loc="upper right", ncol=2)

    fig.tight_layout()
    fig.savefig(out_dir / "exp_tracking.png", dpi=300)
    fig.savefig(out_dir / "exp_tracking.pdf")
    plt.close(fig)


def plot_sim_vs_real(
    sim_mode: str,
    label: str,
    data: Dict[str, np.ndarray],
    out_dir: Path,
    p: PlantParams = DEFAULT_PARAMS,
) -> None:
    """Compare recorded hardware trajectory against nonlinear simulation from identical initial state."""
    out_dir.mkdir(parents=True, exist_ok=True)
    design = design_controllers_and_observers(p, DEFAULT_WEIGHTS)

    t_hw = data["t"]
    t_end = max(p.Ts * 10, float(t_hw[-1]))
    x0 = np.array([data["x"][0], data["xd"][0], data["theta"][0], data["thetad"][0]], dtype=float)
    if all(k in data for k in ("x_hat", "xd_hat", "th_hat", "thd_hat")):
        x_hat0 = np.array([data["x_hat"][0], data["xd_hat"][0], data["th_hat"][0], data["thd_hat"][0]], dtype=float)
    else:
        x_hat0 = np.array([x0[0], 0.0, x0[2], 0.0], dtype=float)

    sim = simulate_nonlinear(
        mode=sim_mode,
        design=design,
        p=p,
        x0=x0,
        x_hat0=x_hat0,
        t_end=t_end,
        disturbance_t=None,
        quantize=True,
    )

    fig, axes = plt.subplots(3, 1, figsize=(7.16, 5.8), sharex=True)
    axes[0].plot(t_hw, data["x"], color="#1f77b4", linewidth=1.35, label=f"Hardware ({label})")
    axes[0].plot(sim["t"], sim["x"][:, 0], color="#d62728", linestyle="--", linewidth=1.25, label=f"Nonlinear Sim ({sim_mode})")
    axes[0].axhline(p.x_lim, color="k", linestyle=":", linewidth=0.9)
    axes[0].axhline(-p.x_lim, color="k", linestyle=":", linewidth=0.9)
    axes[0].set_ylabel("Cart $x$ [m]")
    axes[0].set_title(f"Simulation vs. Hardware Overlay — {label}")
    axes[0].grid(True)
    axes[0].legend(loc="upper right")

    axes[1].plot(t_hw, np.degrees(data["theta"]), color="#1f77b4", linewidth=1.35, label="Hardware")
    axes[1].plot(sim["t"], np.degrees(sim["x"][:, 2]), color="#d62728", linestyle="--", linewidth=1.25, label="Nonlinear Sim")
    axes[1].set_ylabel("Pole $\\theta$ [deg]")
    axes[1].grid(True)
    axes[1].legend(loc="upper right")

    axes[2].step(t_hw, data["u_sat"], where="post", color="#1f77b4", linewidth=1.25, label="Hardware")
    axes[2].step(sim["t"][:-1], sim["u_sat"], where="post", color="#d62728", linestyle="--", linewidth=1.15, label="Nonlinear Sim")
    axes[2].axhline(p.V_max, color="k", linestyle=":", linewidth=0.9)
    axes[2].axhline(-p.V_max, color="k", linestyle=":", linewidth=0.9)
    axes[2].set_ylabel("Voltage $u_{\\mathrm{sat}}$ [V]")
    axes[2].set_xlabel("Time [s]")
    axes[2].grid(True)
    axes[2].legend(loc="upper right")

    fig.tight_layout()
    fig.savefig(out_dir / "exp_sim_vs_real.png", dpi=300)
    fig.savefig(out_dir / "exp_sim_vs_real.pdf")
    plt.close(fig)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Plot closed-loop ESP32 experiments (IEEE 300 DPI PNG+PDF) and compute quantitative summary metrics."
    )
    parser.add_argument("--fd", type=Path, help="CSV log for m2 (DLQR + Filtered FD)")
    parser.add_argument("--luen", type=Path, help="CSV log for m3 + o0 (DLQR + Luenberger)")
    parser.add_argument("--kalman", type=Path, help="CSV log for m3 + o1 (DLQR + Kalman)")
    parser.add_argument("--log", action="append", default=[], help="Additional labeled log as LABEL=PATH")
    parser.add_argument("--out-dir", type=Path, default=REPO_ROOT / "report" / "figures", help="Output directory for figures and tables")
    parser.add_argument("--settle-deg", type=float, default=1.0, help="Settling band for |theta| in degrees (default: 1.0)")
    parser.add_argument("--sim-overlay", choices=["fd", "luen", "kalman"], default=None, help="Which run to overlay against nonlinear simulation")
    parser.add_argument("--t-start", type=float, default=None, help="Optional crop start time [s]")
    parser.add_argument("--t-end", type=float, default=None, help="Optional crop end time [s]")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    runs: List[Tuple[str, str, Dict[str, np.ndarray]]] = []

    if args.fd is not None:
        runs.append(("fd", "DLQR + Filtered FD", load_closed_loop_csv(args.fd, args.t_start, args.t_end)))
    if args.luen is not None:
        runs.append(("luen", "DLQR + Luenberger", load_closed_loop_csv(args.luen, args.t_start, args.t_end)))
    if args.kalman is not None:
        runs.append(("kalman", "DLQR + Kalman", load_closed_loop_csv(args.kalman, args.t_start, args.t_end)))

    for spec in args.log:
        if "=" not in spec:
            print(f"Error: --log must be LABEL=PATH, got '{spec}'", file=sys.stderr)
            return 2
        label, path_str = spec.split("=", 1)
        runs.append(("luen", label.strip(), load_closed_loop_csv(Path(path_str.strip()), args.t_start, args.t_end)))

    if not runs:
        print("Error: supply at least one CSV via --fd, --luen, --kalman, or --log LABEL=PATH", file=sys.stderr)
        return 2

    metrics_list = [compute_metrics(label, data, settle_deg=args.settle_deg) for _, label, data in runs]
    md_table = save_summary_tables(metrics_list, args.out_dir)

    print("\n=== Closed-Loop Experimental Summary ===")
    print(md_table)

    plot_tracking_figure(runs, args.out_dir, DEFAULT_PARAMS)

    # Pick overlay target
    overlay_entry = None
    if args.sim_overlay is not None:
        for entry in runs:
            if entry[0] == args.sim_overlay:
                overlay_entry = entry
                break
    if overlay_entry is None:
        for preferred in ("luen", "kalman", "fd"):
            for entry in runs:
                if entry[0] == preferred:
                    overlay_entry = entry
                    break
            if overlay_entry is not None:
                break
    if overlay_entry is None:
        overlay_entry = runs[0]

    plot_sim_vs_real(overlay_entry[0], overlay_entry[1], overlay_entry[2], args.out_dir, DEFAULT_PARAMS)
    print(f"Saved figures and summary tables to: {args.out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
