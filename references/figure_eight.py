"""Figure-eight reference trajectory."""

from .lissajous import LissajousReference


class FigureEightReference(LissajousReference):
    """Figure-eight reference trajectory."""

    def __init__(
        self, *, center=(2, 1), x_amplitude=2.25, y_amplitude=0.9, period=10.0
    ):
        super().__init__(
            center=center,
            x_amplitude=x_amplitude,
            y_amplitude=y_amplitude,
            period=period,
            x_cycles=1,
            y_cycles=2,
            y_phase=0,
        )
