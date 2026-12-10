"""Interactive planar quadrotor. Click to move the reference path."""

import math
from collections import deque
from typing import NamedTuple

import numpy as np
import pygame
from PIL import Image

import config as cfg
from control_loop import ControlLoop
from quadrotor_sim import QuadrotorSim

# Coordinate conversion and drawing
COLORS = {
    "target": (240, 80, 80),
    "desired angle": (183, 135, 255),
    "actual angle": (255, 177, 83),
}


def pixel(point):
    return (
        round(cfg.SIZE[0] / 2 + cfg.PIXELS_PER_METER * point[0]),
        round(cfg.SIM_HEIGHT / 2 - cfg.PIXELS_PER_METER * point[1]),
    )


def world(point):
    return np.array(
        [
            (point[0] - cfg.SIZE[0] / 2) / cfg.PIXELS_PER_METER,
            (cfg.SIM_HEIGHT / 2 - point[1]) / cfg.PIXELS_PER_METER,
        ]
    )


def reference_path_pixels(reference_offset):
    times = np.linspace(0, cfg.REFERENCE_PERIOD, num=160, endpoint=False)
    return [pixel(cfg.q_d(t) + reference_offset) for t in times]


def draw(screen, font, sim, target, reference_path, desired_angle, history):
    screen.fill((18, 23, 33))
    state = sim.state
    position, theta = state[:2], state[4]
    center, goal = pixel(position), pixel(target)
    screen.set_clip((0, 0, cfg.SIZE[0], cfg.SIM_HEIGHT))
    pygame.draw.lines(screen, (87, 70, 88), True, reference_path, 1)
    pygame.draw.line(
        screen,
        COLORS["target"],
        (goal[0] - 5, goal[1] - 5),
        (goal[0] + 5, goal[1] + 5),
        2,
    )
    pygame.draw.line(
        screen,
        COLORS["target"],
        (goal[0] - 5, goal[1] + 5),
        (goal[0] + 5, goal[1] - 5),
        2,
    )

    actual_axis = np.array([-math.sin(theta), math.cos(theta)])
    desired_axis = np.array([-math.sin(desired_angle), math.cos(desired_angle)])
    pygame.draw.line(
        screen, COLORS["actual angle"], center, pixel(position + 0.9 * actual_axis), 4
    )
    for t in np.arange(0, 1, 0.16):
        pygame.draw.line(
            screen,
            COLORS["desired angle"],
            pixel(position + 1.15 * t * desired_axis),
            pixel(position + 1.15 * min(t + 0.09, 1) * desired_axis),
            3,
        )

    side = cfg.ARM * np.array([math.cos(theta), math.sin(theta)])
    left, right = pixel(position - side), pixel(position + side)
    pygame.draw.line(screen, (235, 240, 245), left, right, 7)
    pygame.draw.circle(screen, (235, 240, 245), left, 7)
    pygame.draw.circle(screen, (235, 240, 245), right, 7)
    pygame.draw.circle(screen, (235, 240, 245), center, 5)

    screen.set_clip(None)
    draw_graphs(screen, font, history)
    pygame.display.flip()


class Sample(NamedTuple):
    time: float
    desired_angle: float
    angle: float
    reference_x: float
    x: float
    reference_y: float
    y: float
    desired_thrust: float | None
    thrust: float | None
    desired_torque: float | None
    torque: float | None


def sample(sim, reference_offset, time, desired_angle, commanded_thrust=None,
           commanded_torque=None):
    x_d, y_d = cfg.q_d(time) + reference_offset
    applied_thrust = None if commanded_thrust is None else sim.applied_thrust
    applied_torque = None if commanded_torque is None else sim.applied_torque
    return Sample(
        time,
        desired_angle,
        sim.state[4],
        x_d,
        sim.state[0],
        y_d,
        sim.state[1],
        commanded_thrust,
        applied_thrust,
        commanded_torque,
        applied_torque,
    )


def draw_plot(
    screen, font, panel, title, times, series, *,
    angle=False, zero_floor=False, centered=False,
):
    pygame.draw.rect(screen, (28, 35, 48), panel)
    pygame.draw.rect(screen, (85, 96, 113), panel, 1)
    screen.blit(
        font.render(title, True, (225, 232, 242)), (panel.left + 10, panel.top + 6)
    )
    for i, (label, color, _) in enumerate(series):
        x = panel.left + 165 + 145 * i
        pygame.draw.line(
            screen, color, (x, panel.top + 15), (x + 20, panel.top + 15), 2
        )
        screen.blit(font.render(label, True, (200, 210, 222)), (x + 25, panel.top + 7))

    plot = pygame.Rect(
        panel.left + 43, panel.top + 30, panel.width - 55, panel.height - 52
    )
    values = [
        value for _, _, data in series for value in data if value is not None
    ] or [0.0]
    if angle:
        minimum = math.radians(2) if centered else 0.5
        limit = min(math.pi, max(minimum, 1.2 * max(map(abs, values))))
        lower, upper = -limit, limit
    elif centered:
        limit = max(0.1, 1.2 * max(map(abs, values)))
        lower, upper = -limit, limit
    elif zero_floor:
        lower, upper = 0, max(1, 1.15 * max(values))
    else:
        lower, upper = min(values), max(values)
        pad = max(0.1, 0.1 * (upper - lower))
        lower, upper = lower - pad, upper + pad

    start = max(0, times[-1] - cfg.GRAPH_SECONDS)

    def xy(time, value):
        x = plot.left + (time - start) / cfg.GRAPH_SECONDS * plot.width
        y = plot.bottom - (value - lower) / (upper - lower) * plot.height
        return x, y

    for value in (lower, (lower + upper) / 2, upper):
        y = round(xy(start, value)[1])
        pygame.draw.line(screen, (55, 65, 80), (plot.left, y), (plot.right, y))
        if angle:
            label = f"{math.degrees(value):.0f}"
        else:
            precision = 2 if centered or upper - lower < 1 else 1
            label = f"{value:.{precision}f}"
        screen.blit(font.render(label, True, (160, 171, 187)), (panel.left + 3, y - 8))
    screen.blit(
        font.render("time (s)", True, (160, 171, 187)),
        (plot.right - 70, panel.bottom - 19),
    )

    screen.set_clip(plot)
    for i, (_, color, data) in enumerate(series):
        width = 4 if i == 0 and len(series) == 2 else 2
        for t0, t1, v0, v1 in zip(times, times[1:], data, data[1:]):
            if v0 is None or v1 is None or (angle and abs(v1 - v0) > math.pi):
                continue
            pygame.draw.line(screen, color, xy(t0, v0), xy(t1, v1), width)
    screen.set_clip(None)


def draw_graphs(screen, font, history):
    width = (cfg.SIZE[0] - 60) // 2
    gap = 10
    times = [point.time for point in history]
    rows = [
        ("X position", "m", "reference_x", "x", "reference", COLORS["target"]),
        ("Y position", "m", "reference_y", "y", "reference", COLORS["target"]),
        ("Angle", "deg", "desired_angle", "angle", "desired", COLORS["desired angle"]),
        ("Thrust", "N", "desired_thrust", "thrust", "commanded", COLORS["desired angle"]),
        ("Torque", "N·m", "desired_torque", "torque", "commanded", COLORS["desired angle"]),
    ]
    height = (cfg.SIZE[1] - cfg.SIM_HEIGHT - (len(rows) + 1) * gap) // len(rows)
    for row, (title, unit, reference, actual, label, color) in enumerate(rows):
        top = cfg.SIM_HEIGHT + gap + row * (height + gap)
        tracking_panel = pygame.Rect(20, top, width, height)
        error_panel = tracking_panel.move(width + 20, 0)
        desired = [getattr(point, reference) for point in history]
        measured = [getattr(point, actual) for point in history]
        errors = [
            a - d if a is not None and d is not None else None
            for a, d in zip(measured, desired)
        ]
        angle = actual == "angle"
        if angle:
            errors = [(error + math.pi) % math.tau - math.pi for error in errors]
        draw_plot(
            screen, font, tracking_panel, f"{title} ({unit})", times,
            [(label, color, desired), ("actual", COLORS["actual angle"], measured)],
            angle=angle, zero_floor=actual == "thrust",
        )
        draw_plot(
            screen, font, error_panel, f"{title} error ({unit})", times,
            [(f"actual - {label}", (112, 211, 183), errors)],
            angle=angle, centered=True,
        )


# GIF recording
def capture_frame(screen):
    size = (round(cfg.SIZE[0] * cfg.GIF_SCALE), round(cfg.SIZE[1] * cfg.GIF_SCALE))
    image = pygame.transform.smoothscale(screen, size)
    rgb = Image.frombytes("RGB", size, pygame.image.tobytes(image, "RGB"))
    return rgb.quantize(colors=64)


def save_gif(frames):
    if frames:
        frames[0].save(
            cfg.GIF_PATH,
            save_all=True,
            append_images=frames[1:],
            duration=round(1000 / cfg.GIF_FPS),
            loop=0,
        )
        print(f"Saved {cfg.GIF_PATH}")


# Game loop
def main():
    pygame.display.init()
    pygame.font.init()
    screen = pygame.display.set_mode(cfg.SIZE)
    pygame.display.set_caption("Planar quadrotor")
    font = pygame.font.SysFont(None, 18)
    clock = pygame.time.Clock()
    sim = QuadrotorSim(cfg)
    controller = ControlLoop(cfg)
    reference_offset = np.zeros(2)
    reference_path = reference_path_pixels(reference_offset)
    elapsed = 0.0
    record_time = 0.0
    next_frame = 0.0
    frames = []
    recording = True
    reference_time = 0.0
    force_command = controller.cartesian_command(sim.state, reference_offset, reference_time)
    desired_angle = controller.attitude.desired_angle(force_command[0], sim.state[4])
    next_graph_sample = 1 / cfg.GRAPH_FPS
    history = deque(
        [sample(sim, reference_offset, 0.0, desired_angle)],
        maxlen=round(cfg.GRAPH_SECONDS * cfg.GRAPH_FPS) + 1,
    )
    running = True
    try:
        while running:
            elapsed += min(clock.tick(60) / 1000, 0.25)
            for event in pygame.event.get():
                if event.type == pygame.QUIT or (
                    event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE
                ):
                    running = False
                elif (
                    event.type == pygame.MOUSEBUTTONDOWN
                    and event.button == 1
                    and event.pos[1] < cfg.SIM_HEIGHT
                ):
                    reference_offset = world(event.pos) - cfg.REFERENCE_CENTER
                    reference_path = reference_path_pixels(reference_offset)
                    frames = []
                    record_time = next_frame = 0.0
                    recording = True
                    reference_time = 0.0
                    force_command = controller.cartesian_command(sim.state, reference_offset, reference_time)
                    desired_angle = controller.attitude.desired_angle(force_command[0], sim.state[4])
                    next_graph_sample = 1 / cfg.GRAPH_FPS
                    history.clear()
                    history.append(sample(sim, reference_offset, 0.0, desired_angle))
            while elapsed >= cfg.DT:
                thrust, torque = controller.advance_cartesian_step(sim, force_command)
                elapsed -= cfg.DT
                reference_time += cfg.DT
                force_command = controller.cartesian_command(sim.state, reference_offset, reference_time)
                desired_angle = controller.attitude.desired_angle(force_command[0], sim.state[4])
                if reference_time >= next_graph_sample:
                    history.append(
                        sample(sim, reference_offset, reference_time, desired_angle, thrust, torque)
                    )
                    next_graph_sample += 1 / cfg.GRAPH_FPS
                if recording:
                    record_time += cfg.DT
            target = cfg.q_d(reference_time) + reference_offset
            draw(screen, font, sim, target, reference_path, desired_angle, history)
            if recording:
                if record_time >= next_frame:
                    frames.append(capture_frame(screen))
                    next_frame += 1 / cfg.GIF_FPS
                if record_time >= cfg.GIF_MAX_SECONDS:
                    save_gif(frames)
                    frames = []
                    recording = False
    finally:
        if recording:
            save_gif(frames)
        pygame.quit()


if __name__ == "__main__":
    main()
