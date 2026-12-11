"""Run a quadrotor tracking simulation for a duration."""

from typing import NamedTuple

import numpy as np

from .attitude_controller import AttitudeController
from .cartesian_controller import CartesianController
from .plant import REST_STATE, QuadrotorSim


class Run(NamedTuple):
    """Recorded simulation samples at Cartesian update times."""

    times: np.ndarray
    reference: np.ndarray
    states: np.ndarray
    desired_angle: np.ndarray
    commanded_input: np.ndarray
    applied_input: np.ndarray


def simulate(
    settings,
    reference,
    duration,
    reference_offset=(0, 0),
    *,
    initial_state=REST_STATE,
    attitude=None
):
    """
    Run the Cartesian and attitude controllers and record the simulation.

    settings: Vehicle parameters, gains, and update intervals from a config.
    reference: Trajectory with position and its first four time derivatives.
    duration: Requested simulation duration (s), rounded to a Cartesian timestep.
    reference_offset: Constant translation [dx dy] of the reference in the world frame (m).
    initial_state: Initial quadrotor state [x y vx vy theta omega].
    attitude: Optional attitude controller instance. None uses the controller from settings.

    Returns: Run with sample times, reference positions, states, desired angles, and commanded and applied thrust and torque.
    """
    m, I = settings.MASS, settings.INERTIA
    k_p_q, k_d_q = settings.POSITION_KP, settings.POSITION_KD
    k_p_theta, k_d_theta = settings.ANGLE_KP, settings.ANGLE_KD
    h, n_sub = settings.DT, settings.ATTITUDE_STEPS_PER_CARTESIAN
    q_d, dq_d, ddq_d = reference.q_d, reference.dq_d, reference.ddq_d
    d3q_d, d4q_d = reference.d3q_d, reference.d4q_d

    sim = QuadrotorSim(settings, initial_state)
    position = CartesianController(m, k_p_q, k_d_q)
    if attitude is None:
        attitude = AttitudeController(m, k_p_theta, k_d_theta)

    n_steps = round(duration / h)
    h_theta = h / n_sub
    times = h * np.arange(n_steps + 1)
    offset = np.asarray(reference_offset)
    reference_positions = np.array([q_d(t) for t in times]) + offset
    states = np.empty((len(times), 6))
    desired_angle = np.full(len(times), np.nan)
    # Columns are thrust and torque. At time zero no command has been applied.
    commanded_input = np.full((len(times), 2), np.nan)
    applied_input = np.full_like(commanded_input, np.nan)

    states[0] = sim.state
    for i, t in enumerate(times[:-1]):
        # Update the Cartesian force and hold its target angle for this interval.
        q, dq = sim.state[:2], sim.state[2:4]
        f_d = position.f_d(q, dq, reference_positions[i], dq_d(t), ddq_d, t)
        F = attitude.thrust_vector(f_d)
        theta_d = attitude.desired_angle(F)
        desired_angle[i] = sim.state[4] if theta_d is None else theta_d

        # Only reference derivatives enter the angular feedforward.
        omega_d, alpha_d = attitude.reference_angular_motion(
            ddq_d(t), d3q_d(t), d4q_d(t)
        )
        tau_ff = I * alpha_d

        # Use the latest heading and angular rate for each faster attitude update.
        for _ in range(n_sub):
            theta, omega = sim.state[4:6]
            tau, T = attitude.command(
                F, theta, omega, theta_d, omega_d=omega_d, tau_ff=tau_ff
            )
            sim.step(T, tau, h_theta)

        states[i + 1] = sim.state
        commanded_input[i + 1] = (T, tau)
        applied_input[i + 1] = (sim.applied_thrust, sim.applied_torque)

    # The final sample has no new Cartesian update, so show the last held target.
    if n_steps:
        desired_angle[-1] = desired_angle[-2]

    return Run(
        times,
        reference_positions,
        states,
        desired_angle,
        commanded_input,
        applied_input,
    )
