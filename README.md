# Planar Quadrotor

## Software

`quadrotor` contains a cascasded Cartesian and Attitude controller, quadrotor dynamics, and simulation software.

`quadrotor/configs` contains some potential controller configurations.

`references` contains smooth reference trajectories.

`notebooks` contains Jupyter notebooks used for testing and evaluation.

## Usage
Get started by installing requirements:
```bash
python -m pip install -r requirements.txt
```

#### Using one of the notebooks:

From the repository root, open the notebook in JupyterLab:

```bash
python -m jupyterlab notebooks/quadrotor_simulation.ipynb
```

#### Example usage of quadrotor simulation:

```python
from quadrotor.configs import load as load_config
from quadrotor.simulation import simulate
from references import load as load_reference

config = load_config("default")
reference = load_reference("figure_eight")
run = simulate(config, reference, duration=20.0)

print(run.states[-1, :2])  # final x and y position in meters
```

## Example Simulation
![Tracking Plots](./saved_outputs/tracking.png)
![Tracking Video](./saved_outputs/trajectory.gif)