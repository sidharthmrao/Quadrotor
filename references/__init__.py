from .figure_eight import FigureEightReference
from .lissajous import LissajousReference

NAMES = ("lissajous", "figure_eight")


def load(name="lissajous", **overrides):
    if name not in NAMES:
        raise ValueError(f"Unknown reference {name!r}. Choose from {', '.join(NAMES)}.")
    if name == "figure_eight":
        return FigureEightReference(**overrides)

    parameters = dict(center=(2, 1), x_amplitude=2.25, y_amplitude=0.9, period=14.0)
    parameters.update(overrides)
    return LissajousReference(**parameters)
