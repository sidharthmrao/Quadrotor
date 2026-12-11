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
        self.center = np.asarray(center, dtype=float)
        self.period = period
        self.x_amplitude = x_amplitude
        self.y_amplitude = y_amplitude
        self.y_phase = y_phase
        self.omega_x = 2 * np.pi * x_cycles / period
        self.omega_y = 2 * np.pi * y_cycles / period

    def q_d(self, t):
        """Reference position."""
        return self.center + np.array(
            [
                -self.x_amplitude * np.cos(self.omega_x * t),
                self.y_amplitude * np.sin(self.omega_y * t + self.y_phase),
            ]
        )

    def dq_d(self, t):
        """Reference velocity."""
        return np.array(
            [
                self.x_amplitude * self.omega_x * np.sin(self.omega_x * t),
                self.y_amplitude
                * self.omega_y
                * np.cos(self.omega_y * t + self.y_phase),
            ]
        )

    def ddq_d(self, t):
        """Reference acceleration."""
        return np.array(
            [
                self.x_amplitude * self.omega_x**2 * np.cos(self.omega_x * t),
                -self.y_amplitude
                * self.omega_y**2
                * np.sin(self.omega_y * t + self.y_phase),
            ]
        )
