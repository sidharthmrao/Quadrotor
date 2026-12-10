"""Parameters for the planar quadrotor simulation."""

import math

import numpy as np

# Quadrotor and actuators
MASS = 1.0  # kg
INERTIA = 0.025  # kg m^2
ARM = 0.25  # m, center to each rotor
GRAVITY = 9.81  # m/s^2
MAX_ROTOR_THRUST = 12.0  # N per rotor

# Cartesian position controller
POSITION_KP = 8.0
POSITION_KD = 2.0

# Attitude controller
ANGLE_KP = 3.0
ANGLE_KD = 0.5

# Simulation and initial conditions
DT = 1 / 120  # Cartesian update interval (s)
ATTITUDE_STEPS_PER_CARTESIAN = 100
INITIAL_STATE = (0, 0, 0, 0, 0, 0)  # x, y, vx, vy, theta, omega

# Figure eight reference trajectory
REFERENCE_CENTER = (2, 1)  # m
REFERENCE_X_AMPLITUDE = 2.25  # m
REFERENCE_Y_AMPLITUDE = 0.9  # m
REFERENCE_PERIOD = 3.0  # s for both lobes


def q_d(t):
    """Reference position on the figure eight, starting at the leftmost point."""
    phase = math.tau / REFERENCE_PERIOD * t
    return np.array(REFERENCE_CENTER) + np.array(
        [
            -REFERENCE_X_AMPLITUDE * math.cos(phase),
            REFERENCE_Y_AMPLITUDE * math.sin(2 * phase),
        ]
    )


def dq_d(t):
    """First derivative of the reference position."""
    omega = math.tau / REFERENCE_PERIOD
    phase = omega * t
    return omega * np.array(
        [
            REFERENCE_X_AMPLITUDE * math.sin(phase),
            2 * REFERENCE_Y_AMPLITUDE * math.cos(2 * phase),
        ]
    )


def ddq_d(t):
    """Second derivative of the reference position."""
    omega = math.tau / REFERENCE_PERIOD
    phase = omega * t
    return omega**2 * np.array(
        [
            REFERENCE_X_AMPLITUDE * math.cos(phase),
            -4 * REFERENCE_Y_AMPLITUDE * math.sin(2 * phase),
        ]
    )


def dddq_d(t):
    """Third derivative of the reference position (jerk)."""
    omega = math.tau / REFERENCE_PERIOD
    phase = omega * t
    return omega**3 * np.array(
        [
            -REFERENCE_X_AMPLITUDE * math.sin(phase),
            -8 * REFERENCE_Y_AMPLITUDE * math.cos(2 * phase),
        ]
    )


def ddddq_d(t):
    """Fourth derivative of the reference position (snap)."""
    omega = math.tau / REFERENCE_PERIOD
    phase = omega * t
    return omega**4 * np.array(
        [
            -REFERENCE_X_AMPLITUDE * math.cos(phase),
            16 * REFERENCE_Y_AMPLITUDE * math.sin(2 * phase),
        ]
    )


# Display
SIZE = (1100, 1040)
SIM_HEIGHT = 480
PIXELS_PER_METER = 80

# Graphs
GRAPH_SECONDS = 10
GRAPH_FPS = 20

# GIF recording
GIF_PATH = "quadrotor_approach.gif"
GIF_FPS = 10
GIF_MAX_SECONDS = 20
GIF_SCALE = 0.5
