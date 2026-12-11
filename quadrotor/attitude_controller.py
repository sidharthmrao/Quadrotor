import numpy as np

from .constants import g

MIN_THRUST_DIRECTION = 1e-9


class AttitudeController:
    def __init__(self, m, k_p, k_d):
        """
        Set the parameters for the attitude controller.

        m: Vehicle mass (kg).
        k_p: Attitude controller proportional gain (N m/rad).
        k_d: Attitude controller derivative gain (N m s/rad).
        """
        self.m = m
        self.k_p, self.k_d = k_p, k_d

    def thrust_vector(self, f_d):
        """
        Add gravity compensation to the desired net force.

        f_d: Desired net force vector [f_x f_y] in the world frame (N).

        Returns: Desired thrust vector in the world frame (N).
        """
        gravity = np.array([0, self.m * g])
        return f_d + gravity

    def desired_angle(self, F):
        """
        Get the desired angle from the thrust direction.

        F: Desired thrust vector [f_x f_y] in the world frame (N).

        Returns: Desired angle theta_d (rad), or None when F is near zero.
        """
        f_x, f_y = F
        if np.hypot(f_x, f_y) < MIN_THRUST_DIRECTION:
            return None
        return np.arctan2(-f_x, f_y)

    def reference_angular_motion(self, acceleration, jerk, snap):
        """
        Get the angular rate and acceleration of the reference thrust direction.

        acceleration: Reference acceleration of position (m/s^2).
        jerk: Third derivative of reference position (m/s^3).
        snap: Fourth derivative of reference position (m/s^4).

        Returns: Desired angular rate omega_d (rad/s) and acceleration alpha_d (rad/s^2), both zero if the reference thrust is near zero.
        """
        F = self.thrust_vector(self.m * acceleration)
        if np.hypot(*F) < MIN_THRUST_DIRECTION:
            return 0.0, 0.0

        dF = self.m * jerk
        ddF = self.m * snap
        F_x, F_y = F
        dF_x, dF_y = dF
        ddF_x, ddF_y = ddF
        T_sq = F @ F
        F_cross_dF = F_x * dF_y - F_y * dF_x
        F_cross_ddF = F_x * ddF_y - F_y * ddF_x
        F_dot_dF = F @ dF

        omega_d = F_cross_dF / T_sq
        alpha_d = (F_cross_ddF - 2 * F_dot_dF * omega_d) / T_sq
        return omega_d, alpha_d

    def command(self, F, theta, omega, theta_d, *, omega_d=0.0, tau_ff=0.0):
        """
        Generate torque and thrust given the desired force, target angle, and current attitude.

        F: Desired thrust vector [f_x f_y] in the world frame after gravity compensation (N).
        theta: Current angle (rad).
        omega: Current angular rate (rad/s).
        theta_d: Desired angle (rad) for this Cartesian interval, or None.
        omega_d: Desired angular rate from the nominal thrust direction (rad/s).
        tau_ff: Feedforward torque from the nominal angular acceleration (N m).

        Returns: Torque tau (N m) and signed thrust command T (N).
        """
        b = np.array([-np.sin(theta), np.cos(theta)])
        T = np.dot(F, b)

        if theta_d is None:
            return 0.0, T

        theta_e = (theta - theta_d + np.pi) % (2 * np.pi) - np.pi
        omega_e = omega - omega_d
        tau_fb = self.torque(theta_e, omega_e)
        return tau_ff + tau_fb, T

    def torque(self, theta_e, omega_e):
        """
        Generate the attitude feedback torque from angle and angular rate errors.

        theta_e: Wrapped difference between current and desired angles (rad).
        omega_e: Current angular rate minus desired angular rate (rad/s).

        Returns: Feedback torque (N m).
        """
        return -self.k_p * theta_e - self.k_d * omega_e
