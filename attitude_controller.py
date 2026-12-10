import math

import numpy as np

MIN_THRUST_DIRECTION = 1e-9


class AttitudeController:
    def __init__(self, m, g, I, k_p, k_d):
        self.m, self.g, self.I = m, g, I
        self.k_p, self.k_d = k_p, k_d

    def thrust_vector(self, f_d):
        """Add gravity compensation to the desired net force."""
        f_x, f_y = f_d
        return np.array([f_x, f_y + self.m * self.g])

    def desired_angle(self, F, theta):
        f_x, f_y = F
        if math.hypot(f_x, f_y) < MIN_THRUST_DIRECTION:
            return theta
        return math.atan2(-f_x, f_y)

    def command(self, F, dF, ddF, theta, dtheta):
        """
        Generate a desired angle, torque, and thrust given the desired force vector and the current attitude.

        F: Desired thrust vector (f_x, f_y) after gravity compensation.
        dF: 1st derivative of desired thrust vector.
        ddF: 2nd derivative of desired thrust vector.
        theta: Current angle.
        dtheta: Derivative of current angle.

        Returns: Desired angle, torque, and total thrust magnitude (theta_d, tau, T)
        """
        f_x, f_y = F
        T = math.hypot(f_x, f_y)

        # Ignore vanishingly small thrust
        if T < MIN_THRUST_DIRECTION:
            return theta, 0.0, T

        theta_d = math.atan2(-f_x, f_y)
        dtheta_d = (f_x * dF[1] - f_y * dF[0]) / T**2
        ddtheta_d = (f_x * ddF[1] - f_y * ddF[0] - 2 * (F @ dF) * dtheta_d) / T**2

        tau = self.torque(theta, dtheta, theta_d, dtheta_d, ddtheta_d)
        return theta_d, tau, T

    def torque(self, theta, dtheta, theta_d, dtheta_d, ddtheta_d):
        e_theta = (theta - theta_d + math.pi) % math.tau - math.pi
        de_theta = dtheta - dtheta_d
        return self.I * ddtheta_d - self.k_p * e_theta - self.k_d * de_theta
