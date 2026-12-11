import numpy as np

from .constants import g

REST_STATE = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)  # [x y vx vy theta omega]


class QuadrotorSim:
    def __init__(self, settings, initial_state=REST_STATE):
        """
        Initialize the planar quadrotor state.

        settings: Vehicle and simulation settings.
        initial_state: Initial state [x y vx vy theta omega].
        """
        self.settings = settings
        self.state = np.array(initial_state, dtype=float)
        self.applied_thrust = 0.0
        self.applied_torque = 0.0

    def dynamics(self, state, thrust, torque):
        """
        Evaluate the state derivative at a given state and applied input.

        state: Quadrotor state [x y vx vy theta omega].
        thrust: Applied total thrust along the drone's thrust axis (N).
        torque: Applied torque about the rotation axis (N m).

        Returns: State derivative [vx vy ax ay omega alpha].
        """
        cfg = self.settings
        m, I = cfg.MASS, cfg.INERTIA
        T, tau = thrust, torque
        _, _, vx, vy, theta, omega = state
        b = np.array([-np.sin(theta), np.cos(theta)])
        thrust_acceleration = T * b / m
        gravity = np.array([0, g])
        ddq = thrust_acceleration - gravity
        alpha = tau / I
        return np.array([vx, vy, *ddq, omega, alpha])

    def step(self, thrust_command, torque_command, dt=None):
        """
        Apply the rotor limits and advance the state by one RK4 step.

        thrust_command: Requested signed total thrust (N).
        torque_command: Requested torque about the rotation axis (N m).
        dt: Integration timestep (s). None uses the config timestep.
        """
        cfg = self.settings
        arm, T_max = cfg.ARM, cfg.MAX_ROTOR_THRUST
        T_cmd, tau_cmd = thrust_command, torque_command
        dT = tau_cmd / arm
        rotor_signs = np.array([1, -1])
        rotor_thrust = (T_cmd + dT * rotor_signs) / 2
        T1, T2 = np.clip(rotor_thrust, 0, T_max)
        self.applied_thrust = T = T1 + T2
        self.applied_torque = tau = arm * (T1 - T2)

        h = cfg.DT if dt is None else dt
        s = self.state
        f = self.dynamics
        k1 = f(s, T, tau)
        k2 = f(s + h * k1 / 2, T, tau)
        k3 = f(s + h * k2 / 2, T, tau)
        k4 = f(s + h * k3, T, tau)
        self.state = s + h * (k1 + 2 * k2 + 2 * k3 + k4) / 6
        self.state[4] = (self.state[4] + np.pi) % (2 * np.pi) - np.pi
