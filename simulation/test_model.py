"""Unit & verification tests for the inverted pendulum model, controller, and observer."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

SIM_DIR = Path(__file__).resolve().parent
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

from design_and_sim import design_controllers_and_observers, simulate_nonlinear
from model import linearize_upright, nonlinear_ode
from params import DEFAULT_PARAMS, DEFAULT_WEIGHTS


def test_controllability_and_observability_full_rank() -> None:
    d = design_controllers_and_observers(DEFAULT_PARAMS, DEFAULT_WEIGHTS)
    assert d["rank_ctrb_c"] == 4
    assert d["rank_obsv_c"] == 4
    assert d["rank_ctrb_d"] == 4
    assert d["rank_obsv_d"] == 4


def test_open_loop_is_unstable() -> None:
    d = design_controllers_and_observers(DEFAULT_PARAMS, DEFAULT_WEIGHTS)
    assert np.max(d["eig_ol_c"].real) > 0.0
    assert np.max(np.abs(d["eig_ol_d"])) > 1.0


def test_input_sign_convention() -> None:
    """Positive voltage u > 0 at theta = 0 must produce x_ddot > 0 and theta_ddot < 0."""
    x_zero = np.zeros(4)
    u_pos = 5.0
    xdot_nl = nonlinear_ode(0.0, x_zero, u_pos, DEFAULT_PARAMS)
    assert xdot_nl[1] > 0.0, f"Expected x_ddot > 0, got {xdot_nl[1]}"
    assert xdot_nl[3] < 0.0, f"Expected theta_ddot < 0, got {xdot_nl[3]}"

    _, B, _, _ = linearize_upright(DEFAULT_PARAMS)
    xdot_lin = (B * u_pos).ravel()
    assert xdot_lin[1] > 0.0
    assert xdot_lin[3] < 0.0
    assert np.allclose(xdot_nl, xdot_lin, atol=1e-12)


def test_closed_loop_observer_and_separation_stability() -> None:
    d = design_controllers_and_observers(DEFAULT_PARAMS, DEFAULT_WEIGHTS)
    assert d["P_eig_min"] > 0.0
    assert d["lyap_residual"] < 1e-8
    assert np.max(np.abs(d["eig_cl_d"])) < 1.0
    assert np.max(np.abs(d["eig_obs_luen"])) < 1.0
    assert np.max(np.abs(d["eig_obs_kalman"])) < 1.0
    assert np.max(np.abs(d["eig_sep_luen"])) < 1.0
    assert np.max(np.abs(d["eig_sep_kalman"])) < 1.0


def test_nonlinear_disturbance_recovery_within_limits() -> None:
    p = DEFAULT_PARAMS
    d = design_controllers_and_observers(p, DEFAULT_WEIGHTS)
    x0 = np.array([0.0, 0.0, math.radians(8.0), 0.0])
    x_hat0 = np.array([0.015, 0.0, math.radians(5.0), 0.0])

    for mode in ("fd", "luen", "kalman"):
        res = simulate_nonlinear(
            mode=mode,
            design=d,
            p=p,
            x0=x0,
            x_hat0=x0 if mode == "fd" else x_hat0,
            t_end=5.0,
            disturbance_t=2.0,
            disturbance_dtheta_dot=0.65,
            quantize=True,
        )
        assert not res["failed"], f"Mode {mode} exceeded safety limits"
        assert res["max_abs_x"] <= p.x_lim
        assert res["max_abs_u_sat"] <= p.V_max + 1e-9
        # Settled near upright at t = 5.0 s
        assert abs(res["x"][-1, 0]) < 0.02
        assert abs(math.degrees(res["x"][-1, 2])) < 1.0
