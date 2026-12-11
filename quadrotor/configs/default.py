# Quadrotor and actuators
MASS = 1.0  # kg
INERTIA = 0.025  # kg m^2
ARM = 0.25  # m, center to each rotor
GRAVITY = 9.81  # m/s^2
MAX_ROTOR_THRUST = 12.0  # N per rotor

# Cartesian position controller
POSITION_KP = 6.0
POSITION_KD = 2.0

# Attitude controller
ANGLE_KP = 3.0
ANGLE_KD = 0.5

# Controller timing
DT = 1 / 100  # Cartesian update interval (s)
ATTITUDE_STEPS_PER_CARTESIAN = 10
