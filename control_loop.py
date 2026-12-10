"""Shared multi-rate control loop for the planar quadrotor."""

import math

import numpy as np

from attitude_controller import AttitudeController
from cartesian_controller import CartesianController


class ControlLoop:
    """Cartesian force update and fast attitude substeps for a given configuration."""

    def __init__(self, settings):
        self.settings = settings
        self.position = CartesianController(
            settings.MASS, settings.POSITION_KP, settings.POSITION_KD
        )
        self.attitude = AttitudeController(
            settings.MASS, settings.GRAVITY, settings.INERTIA,
            settings.ANGLE_KP, settings.ANGLE_KD,
        )

    def cartesian_command(self, state, reference_offset, t):
        """Differentiate the force command along the nominal, unsaturated plant."""
        cfg = self.settings
        q, dq = state[:2], state[2:4]
        theta, dtheta = state[4:6]
        q_d = cfg.q_d(t) + reference_offset
        dq_d, ddq_d, dddq_d = cfg.dq_d(t), cfg.ddq_d(t), cfg.dddq_d(t)
        f_d = self.position.f_d(q, dq, q_d, dq_d, cfg.ddq_d, t)

        F = self.attitude.thrust_vector(f_d)
        T = math.hypot(*F)
        b = np.array([-math.sin(theta), math.cos(theta)])
        db = dtheta * np.array([-math.cos(theta), -math.sin(theta)])

        ddq = (T / cfg.MASS) * b - [0, cfg.GRAVITY]
        dde = ddq - ddq_d
        dF = self.position.df_d(dq - dq_d, dde, dddq_d)

        dT = (F / T) @ dF if T > 0 else 0.0
        dddq = (dT * b + T * db) / cfg.MASS
        ddF = self.position.ddf_d(dde, dddq - dddq_d, cfg.ddddq_d(t))
        return F, dF, ddF


    def advance_cartesian_step(self, sim, force_command):
        """Run the fast attitude and physics steps for one Cartesian interval."""
        cfg = self.settings
        F, dF, ddF = force_command
        substeps = cfg.ATTITUDE_STEPS_PER_CARTESIAN
        dt = cfg.DT / substeps
        for i in range(substeps):
            h = i * dt
            # Predict the force and its first derivative since the last Cartesian update.
            force = F + h * (dF + 0.5 * h * ddF)
            force_rate = dF + h * ddF
            theta, dtheta = sim.state[4:6]
            _, torque, thrust = self.attitude.command(force, force_rate, ddF, theta, dtheta)
            sim.step(thrust, torque, dt)
        return thrust, torque
