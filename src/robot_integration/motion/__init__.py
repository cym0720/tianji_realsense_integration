"""Hardware-independent motion planning utilities."""

from .interpolation import smoothstep_interpolate
from .fitting import fit_polynomial

__all__ = ["smoothstep_interpolate", "fit_polynomial"]
