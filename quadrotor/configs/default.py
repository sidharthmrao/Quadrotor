# Quadrotor and actuators
MASS = 1.0  # Vehicle mass (kg), m
INERTIA = 0.025  # Moment of inertia about the rotation axis (kg m^2), I
ARM = 0.25  # Distance from the center of mass to each rotor (m)
MAX_ROTOR_THRUST = 12.0  # Maximum thrust per rotor (N)

# Cartesian position controller
POSITION_KP = 6.0  # Cartesian proportional gain (N/m), k_p_q
POSITION_KD = 2.0  # Cartesian derivative gain (N s/m), k_d_q

# Attitude controller
ANGLE_KP = 3.0  # Attitude proportional gain (N m/rad), k_p_theta
ANGLE_KD = 0.5  # Attitude derivative gain (N m s/rad), k_d_theta

# Controller timing
DT = 1 / 100  # Time between Cartesian controller updates (s), h
ATTITUDE_STEPS_PER_CARTESIAN = (
    10  # Number of attitude and physics updates per Cartesian interval, n_sub
)
