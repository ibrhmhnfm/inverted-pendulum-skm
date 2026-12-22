"""Single source of truth for ITB EL4031 Inverted Pendulum Rig #2 parameters.

NOTE: Many physical parameters below are pre-lab placeholders derived from the
senior solid-cylinder reference and the Japan Servo DME25B6HPA motor table.
All items marked TBD must be verified on Rig #2 (see docs/hardware_checklist.md)
before flashing closed-loop firmware.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
import numpy as np


@dataclass(frozen=True)
class PlantParams:
    # ------------------------------------------------------------------
    # Mechanical & Inertial Parameters (TBD: verify on Rig #2)
    # ------------------------------------------------------------------
    M: float = 0.32            # [kg] Cart mass m1 (senior ref; prior placeholder: 0.141 kg; TBD weigh rig #2)
    m: float = 0.175           # [kg] Pendulum mass m2 (senior ref; prior placeholder: 0.031 kg; TBD weigh rig #2)
    l: float = 0.16            # [m] Half pendulum length L/2, pivot to COM (2*l = 0.32 m; prior placeholder: 0.157 m)
    R_rod: float = 0.003       # [m] Solid-cylinder rod radius placeholder (TBD measure diameter 2*R_rod with caliper)
    g: float = 9.8             # [m/s^2] Gravitational acceleration
    b_rail: float = 0.0        # [N*s/m] Cart-rail viscous friction z (added to b_eff; TBD fit from coast-down test)
    c_pivot: float = 0.0       # [N*m*s/rad] Pendulum pivot viscous damping (TBD fit from free-swing decay test)

    # ------------------------------------------------------------------
    # Drivetrain & Motor Parameters (Japan Servo DME25B6HPA + L298N)
    # ------------------------------------------------------------------
    r: float = 0.0175          # [m] Belt pulley radius
    n: float = 9.0             # [-] Gearbox ratio
    R_motor: float = 2.61      # [ohm] Armature resistance
    R_ext: float = 0.0         # [ohm] TBD: set to 1.0 if underside 10W1RJ (1 ohm, 10W) resistor is in series with motor
    K_m: float = 0.0197        # [V*s/rad or N*m/A] Motor torque / back-EMF constant
    b_m: float = 8.87e-6       # [N*m*s/rad] Motor viscous friction
    J_m: float = 1.0e-6        # [kg*m^2] Rotor moment of inertia (NOTE: original motor table mislabeled this "Armature inductance")

    # ------------------------------------------------------------------
    # Timing, Actuator & Safety Limits (TBD: verify on Rig #2)
    # ------------------------------------------------------------------
    Ts: float = 0.005          # [s] Control sample period (200 Hz)
    V_max: float = 9.5         # [V] TBD: ~12V supply minus ~2.5V L298N drop; verify actual L298N rail & drop under load
    x_lim: float = 0.20        # [m] TBD: half usable rail length minus 3-5 cm safety margin
    theta_max_deg: float = 30.0  # [deg] TBD: closed-loop software e-stop cutoff

    # ------------------------------------------------------------------
    # Filtered Finite-Difference Velocity Parameter (shared with firmware)
    # xd_filt[k] = filt_alpha * ((x[k] - x[k-1]) / Ts) + (1 - filt_alpha) * xd_filt[k-1]
    # ------------------------------------------------------------------
    filt_alpha: float = 0.30   # [-] First-order LPF alpha at 200 Hz (~11.4 Hz cutoff)

    # ------------------------------------------------------------------
    # Simulation Encoder Quantization Defaults (TBD: replace with measured CPR)
    # ------------------------------------------------------------------
    sim_cart_counts_per_m: float = 14550.0  # [counts/m] ~1600 CPR (4x) on 17.5 mm pulley
    sim_pole_counts_per_rev: int = 2400     # [counts/rev] ~600 PPR * 4x quadrature

    # ------------------------------------------------------------------
    # Derived Properties
    # ------------------------------------------------------------------
    @property
    def I(self) -> float:
        """Transverse COM moment of inertia of a solid cylinder of length 2*l and radius R_rod.

        NOTE: Do NOT add m*l^2 here; the Euler-Lagrange dynamics apply the
        parallel-axis theorem via (I + m*l^2).
        """
        return (1.0 / 3.0) * self.m * (self.l ** 2) + 0.25 * self.m * (self.R_rod ** 2)

    @property
    def R_tot(self) -> float:
        return self.R_motor + self.R_ext

    @property
    def M_eff(self) -> float:
        return self.M + ((self.n / self.r) ** 2) * self.J_m

    @property
    def b_eff(self) -> float:
        return ((self.n / self.r) ** 2) * ((self.K_m ** 2) / self.R_tot + self.b_m) + self.b_rail

    @property
    def alpha(self) -> float:
        return (self.n * self.K_m) / (self.r * self.R_tot)

    @property
    def theta_max_rad(self) -> float:
        return math.radians(self.theta_max_deg)

    @property
    def sim_pole_counts_per_rad(self) -> float:
        return self.sim_pole_counts_per_rev / (2.0 * math.pi)


@dataclass(frozen=True)
class DesignWeights:
    # DLQR cost matrices (state = [x, x_dot, theta, theta_dot], input = [V])
    # Adjusted R_lqr from starting 0.05 -> 0.10 for the heavier 0.495 kg moving mass
    # to prevent V_max saturation on an 8 deg tilt while retaining wide recovery margin.
    Q: np.ndarray = field(default_factory=lambda: np.diag([100.0, 4.0, 150.0, 2.0]))
    R_lqr: np.ndarray = field(default_factory=lambda: np.array([[0.10]]))

    # Luenberger observer desired continuous-time poles (mapped via z = exp(s * Ts))
    luen_s_poles: np.ndarray = field(default_factory=lambda: np.array([-28.0, -32.0, -36.0, -40.0]))

    # Steady-state Discrete Kalman filter covariances (process Qn, measurement Rn)
    Qn: np.ndarray = field(default_factory=lambda: np.diag([1e-6, 1e-3, 1e-6, 2e-3]))
    Rn: np.ndarray = field(default_factory=lambda: np.diag([1e-5, 1e-4]))


DEFAULT_PARAMS = PlantParams()
DEFAULT_WEIGHTS = DesignWeights()
