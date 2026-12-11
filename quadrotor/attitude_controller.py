import numpy as np

MIN_THRUST_DIRECTION = 1e-9


class AttitudeController:
    def __init__(self, m, g, k_p, k_d):
        self.m, self.g = m, g
        self.k_p, self.k_d = k_p, k_d

    def thrust_vector(self, f_d):
        """Add gravity compensation to the desired net force."""
        f_x, f_y = f_d
        return np.array([f_x, f_y + self.m * self.g])

    def desired_angle(self, F):
        """Get the desired angle, or None if the thrust direction is undefined."""
        f_x, f_y = F
        if np.hypot(f_x, f_y) < MIN_THRUST_DIRECTION:
            return None
        return np.arctan2(-f_x, f_y)

    def command(self, F, theta, dtheta, theta_d):
        """
        Generate torque and thrust given the desired force, target angle, and current attitude.

        F: Desired thrust vector (f_x, f_y) after gravity compensation.
        theta: Current angle.
        dtheta: Derivative of current angle.
        theta_d: Desired angle for this Cartesian interval, or None.

        Returns: Torque and signed thrust command (tau, T)
        """
        thrust_axis = np.array([-np.sin(theta), np.cos(theta)])
        T = np.dot(F, thrust_axis)

        if theta_d is None:
            return 0.0, T

        return self.torque(theta, dtheta, theta_d), T

    def torque(self, theta, dtheta, theta_d):
        e_theta = (theta - theta_d + np.pi) % (2 * np.pi) - np.pi
        return -self.k_p * e_theta - self.k_d * dtheta
