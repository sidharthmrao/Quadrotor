# Planar quadrotor simulation

An interactive 2D quadrotor with a Cartesian position PD controller and a separate angular PD controller. The quadrotor follows a figure eight. Click in the simulation area to move the path's center and restart the reference at its leftmost point. Press Escape to quit.

The display shows the reference path, a red X for the current reference position, the quadrotor body, and desired (dashed purple) and actual (solid orange) orientation vectors. The graphs show the last 10 seconds, with desired and actual x position, y position, angle, thrust, and torque on the left and their signed errors on the right. Errors are actual minus reference or command, with angle error wrapped to ±180°. The run is saved to `quadrotor_approach.gif` after 20 seconds or when you quit. Clicking starts a new recording that replaces the GIF when saved.

```bash
python -m pip install -r requirements.txt
python main.py
```

Edit `REFERENCE_CENTER`, `REFERENCE_X_AMPLITUDE`, `REFERENCE_Y_AMPLITUDE`, and `REFERENCE_PERIOD` in `config.py` to change the figure eight. The functions `q_d(t)` through `ddddq_d(t)` define the reference position and its first four derivatives. The Cartesian controller uses acceleration feedforward and position and velocity feedback to compute the desired net force. The cascade differentiates that command twice using the nominal, unsaturated plant. The attitude controller adds gravity compensation, computes the desired attitude and its derivatives, and commands torque using angular acceleration feedforward and angle and angular velocity error feedback. The simulation applies bounded rotor thrusts and integrates the nonlinear plant. World `y` points upward.

The model follows the [planar quadrotor equations](https://underactuated.mit.edu/acrobot.html#section3) and the [Euclidean particle tracking example (slide 6)](https://geodesic.mae.cornell.edu/files/CDC_2024.pdf).

The Cartesian controller updates once every `DT` (120 Hz by default). Each interval contains `ATTITUDE_STEPS_PER_CARTESIAN` attitude and physics updates (100 by default, or 12 kHz). Between Cartesian updates, the attitude controller uses a quadratic prediction from the latest force command and its first two derivatives.

## Jupyter notebook

The notebook uses the same controllers and physics as the interactive simulator. Its config cell defines the reference trajectory, gains, physical parameters, and timesteps. It uses Matplotlib and Pillow to export a trajectory PNG, a tracking and error PNG, and a trajectory GIF. The notebook has its own dependencies and runs without Pygame.

```bash
python -m pip install -r requirements-notebook.txt
python -m jupyterlab quadrotor_simulation.ipynb
```

Run all cells to generate the files in `notebook_outputs/`. Edit the config cell to change a run.
