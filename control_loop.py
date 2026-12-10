"""Shared multi-rate control loop for the planar quadrotor."""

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
            settings.MASS, settings.GRAVITY,
            settings.ANGLE_KP, settings.ANGLE_KD,
        )

    def cartesian_command(self, state, reference_offset, t):
        """Compute the desired thrust vector for this Cartesian interval."""
        cfg = self.settings
        q, dq = state[:2], state[2:4]
        q_d = cfg.q_d(t) + reference_offset
        f_d = self.position.f_d(q, dq, q_d, cfg.dq_d(t), cfg.ddq_d, t)
        return self.attitude.thrust_vector(f_d)

    def advance_cartesian_step(self, sim, force_command):
        """Run the fast attitude and physics steps for one Cartesian interval."""
        cfg = self.settings
        substeps = cfg.ATTITUDE_STEPS_PER_CARTESIAN
        dt = cfg.DT / substeps
        for _ in range(substeps):
            theta, dtheta = sim.state[4:6]
            _, torque, thrust = self.attitude.command(force_command, theta, dtheta)
            sim.step(thrust, torque, dt)
        return thrust, torque
