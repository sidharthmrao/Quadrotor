class CartesianController:
    def __init__(self, m, k_p, k_d):
        """
        Set the parameters for the Cartesian controller.

        m: Vehicle mass (kg).
        k_p: Position proportional gain (N/m).
        k_d: Position derivative gain (N s/m).
        """
        self.m = m
        self.k_p, self.k_d = k_p, k_d

    def f_d(self, q, dq, q_d, dq_d, ddq_d, t):
        """
        Generate a force vector given the current state, a reference trajectory, and the current time.

        q: Current state [x y].
        dq: Derivative of current state [dx dy].
        q_d: Reference trajectory.
        dq_d: 1st derivative of reference.
        ddq_d: 2nd derivative of reference.
        t: Current time.

        Returns: Desired force vector f_d = [f_x f_y]
        """
        q_e = q - q_d
        dq_e = dq - dq_d
        return self.m * ddq_d(t) - self.k_p * q_e - self.k_d * dq_e
