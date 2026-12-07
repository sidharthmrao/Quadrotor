# Planar quadrotor simulation

An interactive 2D quadrotor with a Cartesian position PD controller and a separate angular PD controller. The quadrotor follows a figure eight. Click in the simulation area to move the path's center and restart the reference at its leftmost point. Press Escape to quit.

The display shows the reference path, a red X for the current reference position, the quadrotor body, and desired (dashed purple) and actual (solid orange) orientation vectors. The graphs show the last 10 seconds, with desired and actual x position, y position, angle, and thrust on the left and their signed errors on the right. Errors are actual minus reference or command, with angle error wrapped to ±180°. The run is saved to `quadrotor_approach.gif` after 20 seconds or when you quit. Clicking starts a new recording that replaces the GIF when saved.

```bash
python -m pip install -r requirements.txt
python main.py
```

Edit `REFERENCE_CENTER`, `REFERENCE_X_AMPLITUDE`, `REFERENCE_Y_AMPLITUDE`, and `REFERENCE_PERIOD` in `config.py` to change the figure eight. The functions `q_d(t)`, `dq_d(t)`, and `ddq_d(t)` define its position, velocity, and acceleration. Each timestep, the Cartesian controller computes a desired net force from position and velocity feedback and reference acceleration feedforward. The attitude controller adds upward gravity compensation and converts the resulting force to a desired angle, torque command, and total thrust. The simulation applies bounded rotor thrusts and integrates the nonlinear plant. World `y` points upward.

The model follows the [planar quadrotor equations](https://underactuated.mit.edu/acrobot.html#section3) and the [Euclidean particle tracking example (slide 6)](https://geodesic.mae.cornell.edu/files/CDC_2024.pdf).
