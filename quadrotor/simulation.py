"""Run a quadrotor tracking simulation for a duration."""

from typing import NamedTuple

import numpy as np

from .attitude_controller import AttitudeController
from .cartesian_controller import CartesianController
from .plant import REST_STATE, QuadrotorSim


class Run(NamedTuple):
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
    sim = QuadrotorSim(settings, initial_state)
    position = CartesianController(
        settings.MASS, settings.POSITION_KP, settings.POSITION_KD
    )
    if attitude is None:
        attitude = AttitudeController(
            settings.MASS, settings.GRAVITY, settings.ANGLE_KP, settings.ANGLE_KD
        )

    steps = round(duration / settings.DT)
    substeps = settings.ATTITUDE_STEPS_PER_CARTESIAN
    attitude_dt = settings.DT / substeps
    times = settings.DT * np.arange(steps + 1)
    offset = np.asarray(reference_offset)
    reference_positions = np.array([reference.q_d(t) for t in times]) + offset
    states = np.empty((len(times), 6))
    desired_angle = np.full(len(times), np.nan)
    # Columns are thrust and torque. At time zero no command has been applied.
    commanded_input = np.full((len(times), 2), np.nan)
    applied_input = np.full_like(commanded_input, np.nan)

    states[0] = sim.state
    for i, t in enumerate(times[:-1]):
        # Update the Cartesian force and hold its target angle for this interval.
        q, dq = sim.state[:2], sim.state[2:4]
        net_force = position.f_d(
            q, dq, reference_positions[i], reference.dq_d(t), reference.ddq_d, t
        )
        force = attitude.thrust_vector(net_force)
        target_angle = attitude.desired_angle(force)
        desired_angle[i] = sim.state[4] if target_angle is None else target_angle

        # Use the latest heading and angular rate for each faster attitude update.
        for _ in range(substeps):
            theta, dtheta = sim.state[4:6]
            torque, thrust = attitude.command(force, theta, dtheta, target_angle)
            sim.step(thrust, torque, attitude_dt)

        states[i + 1] = sim.state
        commanded_input[i + 1] = (thrust, torque)
        applied_input[i + 1] = (sim.applied_thrust, sim.applied_torque)

    # The final sample has no new Cartesian update, so show the last held target.
    if steps:
        desired_angle[-1] = desired_angle[-2]

    return Run(
        times,
        reference_positions,
        states,
        desired_angle,
        commanded_input,
        applied_input,
    )
