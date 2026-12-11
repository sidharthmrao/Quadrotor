"""Figure-eight reference trajectory."""

from .lissajous import LissajousReference


class FigureEightReference(LissajousReference):
    """Figure-eight reference trajectory."""

    def __init__(
        self, *, center=(2, 1), x_amplitude=2.25, y_amplitude=0.9, period=10.0
    ):
        """
        Set the shape and timing of the figure eight.

        center: Center of the path [x y] in the world frame (m).
        x_amplitude: Horizontal distance from the center to an extremum (m).
        y_amplitude: Vertical distance from the center to an extremum (m).
        period: Time to complete both lobes (s).
        """
        super().__init__(
            center=center,
            x_amplitude=x_amplitude,
            y_amplitude=y_amplitude,
            period=period,
            x_cycles=1,
            y_cycles=2,
            y_phase=0,
        )
