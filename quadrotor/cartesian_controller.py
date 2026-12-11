class CartesianController:
    def __init__(self, m, k_p, k_d):
        self.m = m
        self.k_p, self.k_d = k_p, k_d

    def f_d(self, q, dq, q_d, dq_d, ddq_d, t):
        """
        Generate a force vector given the current state, a reference trajectory, and the current time.

        q: Current state (x, y) .
        dq: Derivative of current state (dx, dy) .
        q_d: Reference trajectory.
        dq_d: 1st derivative of reference.
        ddq_d: 2nd derivative of reference.
        t: Current time.

        Returns: Desired force vector f_d = (f_x, f_y)
        """
        e = q - q_d
        de = dq - dq_d
        return self.m * ddq_d(t) - self.k_p * e - self.k_d * de
