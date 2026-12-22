"""Nonlinear Euler-Lagrange dynamics, upright linearization, and ZOH discretization.

Conventions (Single Source of Truth):
  State: x = [x_m, x_dot_mps, theta_rad, theta_dot_radps]^T
  Input: u = V [Volts]
  Output: y = [x_m, theta_rad]^T
  Signs:
    +x     : cart right
    +theta : pole clockwise from upright vertical (0 rad = upright)
    +u     : pushes cart right (at theta = 0: x_ddot > 0, theta_ddot < 0)
"""

from __future__ import annotations

import math
from typing import Tuple
import numpy as np
from scipy.signal import cont2discrete

from params import DEFAULT_PARAMS, PlantParams


def wrap_angle(theta: float) -> float:
    """Wrap angle in radians to [-pi, pi]."""
    return (theta + math.pi) % (2.0 * math.pi) - math.pi


def nonlinear_ode(t: float, state: np.ndarray, u: float, p: PlantParams = DEFAULT_PARAMS) -> np.ndarray:
    """Full nonlinear Euler-Lagrange ODE for the belt-driven cart-pole.

    Equations:
      (M_eff + m) * x_ddot + m*l*cos(theta) * theta_ddot = alpha*u - b_eff*x_dot + m*l*sin(theta)*theta_dot^2
      m*l*cos(theta) * x_ddot + (I + m*l^2) * theta_ddot = m*g*l*sin(theta) - c_pivot*theta_dot
    """
    _ = t
    x, xd, th, thd = float(state[0]), float(state[1]), float(state[2]), float(state[3])

    sin_th = math.sin(th)
    cos_th = math.cos(th)

    M_tot = p.M_eff + p.m
    J_p = p.I + p.m * (p.l ** 2)
    ml = p.m * p.l

    f1 = p.alpha * u - p.b_eff * xd + ml * sin_th * (thd ** 2)
    f2 = ml * p.g * sin_th - p.c_pivot * thd

    det = M_tot * J_p - (ml * cos_th) ** 2
    x_ddot = (J_p * f1 - (ml * cos_th) * f2) / det
    th_ddot = (-(ml * cos_th) * f1 + M_tot * f2) / det

    return np.array([xd, x_ddot, thd, th_ddot], dtype=float)


def linearize_upright(p: PlantParams = DEFAULT_PARAMS) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Return continuous-time linearized state-space matrices (A, B, C, D) about x=0, u=0."""
    M_tot = p.M_eff + p.m
    J_p = p.I + p.m * (p.l ** 2)
    ml = p.m * p.l
    det0 = M_tot * J_p - (ml ** 2)

    A = np.array(
        [
            [0.0, 1.0, 0.0, 0.0],
            [0.0, -(J_p * p.b_eff) / det0, -(ml * ml * p.g) / det0, (ml * p.c_pivot) / det0],
            [0.0, 0.0, 0.0, 1.0],
            [0.0, (ml * p.b_eff) / det0, (M_tot * ml * p.g) / det0, -(M_tot * p.c_pivot) / det0],
        ],
        dtype=float,
    )

    B = np.array(
        [
            [0.0],
            [(J_p * p.alpha) / det0],
            [0.0],
            [-(ml * p.alpha) / det0],
        ],
        dtype=float,
    )

    C = np.array(
        [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
        ],
        dtype=float,
    )

    D = np.zeros((2, 1), dtype=float)
    return A, B, C, D


def discretize_zoh(
    p: PlantParams = DEFAULT_PARAMS,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Return zero-order-hold (ZOH) discretized matrices (Ad, Bd, Cd, Dd) at sample period Ts."""
    A, B, C, D = linearize_upright(p)
    Ad, Bd, Cd, Dd, _ = cont2discrete((A, B, C, D), p.Ts, method="zoh")
    return Ad, Bd, Cd, Dd
