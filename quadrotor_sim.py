import math

import numpy as np

class QuadrotorSim:
    """Planar plant with two bounded rotors and fixed-step RK4 integration."""

    def __init__(self, settings=None):
        if settings is None:
            import config as settings

        self.settings = settings
        self.state = np.array(settings.INITIAL_STATE, dtype=float)
        self.applied_thrust = 0.0
        self.applied_torque = 0.0

    def dynamics(self, state, thrust, torque):
        cfg = self.settings
        _, _, vx, vy, theta, omega = state
        return np.array([
            vx, vy,
            -thrust * math.sin(theta) / cfg.MASS,
            thrust * math.cos(theta) / cfg.MASS - cfg.GRAVITY,
            omega, torque / cfg.INERTIA,
        ])

    def step(self, thrust_command, torque_command, dt=None):
        cfg = self.settings
        differential_thrust = torque_command / cfg.ARM
        rotor_1 = min(max((thrust_command + differential_thrust) / 2, 0), cfg.MAX_ROTOR_THRUST)
        rotor_2 = min(max((thrust_command - differential_thrust) / 2, 0), cfg.MAX_ROTOR_THRUST)
        self.applied_thrust = rotor_1 + rotor_2
        self.applied_torque = cfg.ARM * (rotor_1 - rotor_2)

        h = cfg.DT if dt is None else dt
        s = self.state
        f = self.dynamics
        k1 = f(s, self.applied_thrust, self.applied_torque)
        k2 = f(s + h * k1 / 2, self.applied_thrust, self.applied_torque)
        k3 = f(s + h * k2 / 2, self.applied_thrust, self.applied_torque)
        k4 = f(s + h * k3, self.applied_thrust, self.applied_torque)
        self.state = s + h * (k1 + 2 * k2 + 2 * k3 + k4) / 6
        self.state[4] = (self.state[4] + math.pi) % (2 * math.pi) - math.pi
