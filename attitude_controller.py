import math


class AttitudeController:
    def __init__(self, m, g, k_p, k_d):
        self.m, self.g = m, g
        self.k_p, self.k_d = k_p, k_d

    def command(self, f_d, theta, dtheta):
        """
        Generate a desired angle, torque, and thrust given the desired force vector and the current attitude.

        f_d: Desired force vector (f_x, f_y) before gravity compensation.
        theta: Current angle.
        dtheta: Derivative of current angle.

        Returns: Desired angle, torque, and total thrust magnitude (theta_d, tau, T)
        """
        f_x, f_y = f_d

        # Compensate for gravity
        f_y += self.m * self.g

        # Desired thrust magnitude
        T = math.hypot(f_x, f_y)  # Magnitude

        # Ignore vanishingly small thrust
        if T < 1e-9:
            return theta, 0.0, T

        # Desired thrust angle
        theta_d = math.atan2(-f_x, f_y)

        # Torque
        tau = self.torque(theta, dtheta, theta_d)

        return theta_d, tau, T

    def torque(self, theta, dtheta, theta_d):
        e_theta = (theta_d - theta + math.pi) % (2 * math.pi) - math.pi
        return self.k_p * e_theta - self.k_d * dtheta
