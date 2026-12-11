"""Lissajous reference trajectory."""

import numpy as np


class LissajousReference:
    """See https://en.wikipedia.org/wiki/Lissajous_curve ."""

    def __init__(
        self,
        *,
        center,
        x_amplitude,
        y_amplitude,
        period,
        x_cycles=2,
        y_cycles=3,
        y_phase=np.pi / 6
    ):
        """
        Set the shape and timing of the Lissajous trajectory.

        center: Center of the path [x y] in the world frame (m).
        x_amplitude: Horizontal distance from the center to an extremum (m).
        y_amplitude: Vertical distance from the center to an extremum (m).
        period: Time for one complete path (s).
        x_cycles: Number of horizontal oscillations per period.
        y_cycles: Number of vertical oscillations per period.
        y_phase: Initial phase of the vertical oscillation (rad).
        """
        self.center = np.asarray(center, dtype=float)
        self.period = period
        self.x_amplitude = x_amplitude
        self.y_amplitude = y_amplitude
        self.y_phase = y_phase
        self.omega_x = 2 * np.pi * x_cycles / period
        self.omega_y = 2 * np.pi * y_cycles / period

    def q_d(self, t):
        """
        Evaluate the reference position.

        t: Time along the reference (s).

        Returns: Reference position vector (m).
        """
        return self.center + np.array(
            [
                -self.x_amplitude * np.cos(self.omega_x * t),
                self.y_amplitude * np.sin(self.omega_y * t + self.y_phase),
            ]
        )

    def dq_d(self, t):
        """
        Evaluate the first derivative of reference position.

        t: Time along the reference (s).

        Returns: Reference velocity vector (m/s).
        """
        return np.array(
            [
                self.x_amplitude * self.omega_x * np.sin(self.omega_x * t),
                self.y_amplitude
                * self.omega_y
                * np.cos(self.omega_y * t + self.y_phase),
            ]
        )

    def ddq_d(self, t):
        """
        Evaluate the second derivative of reference position.

        t: Time along the reference (s).

        Returns: Reference acceleration vector (m/s^2).
        """
        return np.array(
            [
                self.x_amplitude * self.omega_x**2 * np.cos(self.omega_x * t),
                -self.y_amplitude
                * self.omega_y**2
                * np.sin(self.omega_y * t + self.y_phase),
            ]
        )

    def d3q_d(self, t):
        """
        Evaluate the third derivative of reference position.

        t: Time along the reference (s).

        Returns: Reference jerk vector (m/s^3).
        """
        return np.array(
            [
                -self.x_amplitude * self.omega_x**3 * np.sin(self.omega_x * t),
                -self.y_amplitude
                * self.omega_y**3
                * np.cos(self.omega_y * t + self.y_phase),
            ]
        )

    def d4q_d(self, t):
        """
        Evaluate the fourth derivative of reference position.

        t: Time along the reference (s).

        Returns: Reference snap vector (m/s^4).
        """
        return np.array(
            [
                -self.x_amplitude * self.omega_x**4 * np.cos(self.omega_x * t),
                self.y_amplitude
                * self.omega_y**4
                * np.sin(self.omega_y * t + self.y_phase),
            ]
        )
