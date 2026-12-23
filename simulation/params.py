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
    # Mechanical & Inertial Parameters (Measured on Rig #2)
    # ------------------------------------------------------------------
    M: float = 0.141           # [kg] Measured cart mass m1 (Rig #2)
    m: float = 0.031           # [kg] Measured pendulum rod mass m2 (Rig #2)
    l: float = 0.1575          # [m] Half pendulum length L/2, pivot to COM (2*l = 0.315 m)
    R_rod: float = 0.001945    # [m] Measured solid-cylinder rod radius (diameter 3.89 mm)
    g: float = 9.8             # [m/s^2] Gravitational acceleration
    b_rail: float = 3.0        # [N*s/m] Linear rail viscous damping (b_eff = 10.62 N*s/m; Coulomb stiction handled by deadzone ramp)
    c_pivot: float = 0.0       # [N*m*s/rad] Pendulum pivot viscous damping (fit from free-swing via identify_rig.py)

    # ------------------------------------------------------------------
    # Drivetrain & Motor Parameters (Nidec / Japan Servo DME25B6HPA 12 V 3 W + 6DG9 9:1)
    # Datasheet: rated 4.9 mN*m @ 0.47 A, 5800 rpm; no-load 0.07 A, 8000 rpm;
    # stall torque 17.7 mN*m -> K_t ~ 0.01225 N*m/A, K_e ~ 0.0135 V*s/rad,
    # R_a ~ 7.9 ohm (+ ~0.4 ohm wiring/driver -> R_tot = 8.3 ohm).
    # ------------------------------------------------------------------
    r: float = 0.0175          # [m] Belt pulley radius
    n: float = 9.0             # [-] 6DG9 gearbox ratio (9:1)
    R_motor: float = 7.9       # [ohm] Armature resistance R_a (DME25B6HPA datasheet)
    R_ext: float = 0.4         # [ohm] Wiring / L298N series resistance (R_tot = 8.3 ohm)
    K_t: float = 0.01225       # [N*m/A] Motor torque constant (4.9 mN*m / (0.47 - 0.07 A))
    K_e: float = 0.0135        # [V*s/rad] Motor back-EMF constant (8000 rpm @ 12 V no-load)
    b_m: float = 8.87e-6       # [N*m*s/rad] Motor viscous friction
    J_m: float = 1.0e-6        # [kg*m^2] Rotor moment of inertia

    # ------------------------------------------------------------------
    # Timing, Actuator & Safety Limits (Measured Rig #2 effective limits)
    # ------------------------------------------------------------------
    Ts: float = 0.005          # [s] Control sample period (200 Hz)
    V_max: float = 9.5         # [V] Effective L298N voltage ceiling (~12V supply minus ~2.5V drop)
    x_lim: float = 0.14        # [m] Software cart travel safety limit (+/-0.14 m)
    theta_max_deg: float = 30.0  # [deg] Closed-loop software e-stop cutoff

    # ------------------------------------------------------------------
    # Filtered Finite-Difference Velocity Parameter (shared with firmware)
    # xd_filt[k] = filt_alpha * ((x[k] - x[k-1]) / Ts) + (1 - filt_alpha) * xd_filt[k-1]
    # ------------------------------------------------------------------
    filt_alpha: float = 0.20   # [-] First-order LPF alpha at 200 Hz (~7.1 Hz cutoff; reduces thetad quantization spikes)

    # ------------------------------------------------------------------
    # Simulation Encoder Quantization (Lab-verified Rig #2 CPR)
    # ------------------------------------------------------------------
    sim_cart_counts_per_m: float = 24440.0  # [counts/m] Lab-verified: 4888 counts / 0.20 m
    sim_pole_counts_per_rev: int = 4000     # [counts/rev] Lab-verified: 4000 CPR (4x quadrature)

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
    def K_m(self) -> float:
        """Geometric mean motor constant (legacy alias for sqrt(K_t * K_e))."""
        return math.sqrt(self.K_t * self.K_e)

    @property
    def b_eff(self) -> float:
        return ((self.n / self.r) ** 2) * ((self.K_t * self.K_e) / self.R_tot + self.b_m) + self.b_rail

    @property
    def alpha(self) -> float:
        return (self.n * self.K_t) / (self.r * self.R_tot)

    @property
    def theta_max_rad(self) -> float:
        return math.radians(self.theta_max_deg)

    @property
    def sim_pole_counts_per_rad(self) -> float:
        return self.sim_pole_counts_per_rev / (2.0 * math.pi)


@dataclass(frozen=True)
class DesignWeights:
    # DLQR cost matrices (state = [x, x_dot, theta, theta_dot], input = [V])
    # Tuned on DME25B6HPA 12 V 3 W + b_rail = 3.0 N*s/m (b_eff = 10.62 N*s/m):
    # |K_x| ~ 14.7, |K_xd| ~ 35.6, |K_theta| ~ 113.7, |K_thetad| ~ 13.7 (|K_theta / K_xd| = 3.20 >= 3.0).
    Q: np.ndarray = field(default_factory=lambda: np.diag([60.0, 0.05, 1800.0, 14.0]))
    R_lqr: np.ndarray = field(default_factory=lambda: np.array([[0.20]]))

    # Luenberger observer desired continuous-time poles (mapped via z = exp(s * Ts))
    luen_s_poles: np.ndarray = field(default_factory=lambda: np.array([-28.0, -32.0, -36.0, -40.0]))

    # Steady-state Discrete Kalman filter covariances (process Qn, measurement Rn)
    Qn: np.ndarray = field(default_factory=lambda: np.diag([1e-6, 1e-3, 1e-6, 2e-3]))
    Rn: np.ndarray = field(default_factory=lambda: np.diag([1e-5, 1e-4]))


DEFAULT_PARAMS = PlantParams()
DEFAULT_WEIGHTS = DesignWeights()
