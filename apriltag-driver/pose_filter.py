"""One-Euro filter for smoothing AprilTag head-tracking pose data.

The One-Euro filter (Casiez, Roussel & Lallemand) low-pass filters each axis
with an adaptive cutoff frequency that grows with the signal's derivative
(speed).  When the head is still the cutoff stays low (strong smoothing of
jitter); during quick movements the cutoff rises so the filter tracks the
motion without lagging or getting stuck.

``PoseFilter`` keeps one independent filter per axis (``x``, ``y``, ``z`` and
optionally ``roll``, ``pitch``, ``yaw``) and can be enabled/disabled at run
time.  When disabled, inputs pass straight through unfiltered.
"""

from __future__ import annotations

import time
from typing import Optional


_PI2 = 2.0 * 3.141592653589793


def _alpha(dt: float, cutoff: float) -> float:
    """Smoothing factor for a one-pole low-pass at ``cutoff`` Hz over ``dt`` s."""
    if cutoff <= 0.0:
        return 1.0
    tau = 1.0 / (_PI2 * cutoff)
    return 1.0 / (1.0 + tau / dt)


class OneEuroFilter:
    """Single-axis One-Euro filter.

    Parameters
    ----------
    min_cutoff:
        Minimum cutoff frequency (Hz).  Lower = stronger smoothing when still.
    beta:
        Responsiveness gain.  Higher = faster response on quick movements.
    d_cutoff:
        Cutoff frequency (Hz) for the derivative (speed) estimator.
    """

    def __init__(self, min_cutoff: float = 1.0, beta: float = 0.0, d_cutoff: float = 1.0) -> None:
        self.min_cutoff = float(min_cutoff)
        self.beta = float(beta)
        self.d_cutoff = float(d_cutoff)
        self._x_prev: Optional[float] = None
        self._x_hat_prev: Optional[float] = None
        self._dx_hat_prev: Optional[float] = None
        self._t_prev: Optional[float] = None

    def __call__(self, x: float, t: Optional[float] = None) -> float:
        """Filter ``x`` and return the smoothed value.

        ``t`` is the sample timestamp in seconds (monotonic).  If omitted,
        :func:`time.time` is used.  The first call returns ``x`` unchanged and
        initialises internal state.
        """
        if t is None:
            t = time.time()
        x = float(x)

        if self._t_prev is None:
            # First sample: no filtering yet, just seed the state.
            self._t_prev = t
            self._x_prev = x
            self._x_hat_prev = x
            self._dx_hat_prev = 0.0
            return x

        dt = t - self._t_prev
        if dt <= 0.0:
            dt = 1e-6

        # Filtered derivative (speed estimate).
        dx = (x - self._x_prev) / dt
        alpha_d = _alpha(dt, self.d_cutoff)
        dx_hat = alpha_d * dx + (1.0 - alpha_d) * (self._dx_hat_prev if self._dx_hat_prev is not None else 0.0)

        # Adaptive cutoff: faster movement -> higher cutoff -> less lag.
        cutoff = self.min_cutoff + self.beta * abs(dx_hat)
        alpha = _alpha(dt, cutoff)

        x_hat_prev = self._x_hat_prev if self._x_hat_prev is not None else x
        x_hat = alpha * x + (1.0 - alpha) * x_hat_prev

        self._x_prev = x
        self._x_hat_prev = x_hat
        self._dx_hat_prev = dx_hat
        self._t_prev = t
        return x_hat

    def reset(self) -> None:
        """Clear all internal filter state and timestamps."""
        self._x_prev = None
        self._x_hat_prev = None
        self._dx_hat_prev = None
        self._t_prev = None


class PoseFilter:
    """Multi-axis One-Euro pose filter.

    Filters position (``x``, ``y``, ``z``) and, when supplied, orientation
    (``roll``, ``pitch``, ``yaw`` in degrees) on independent per-axis filters.

    Parameters
    ----------
    enabled:
        When ``False`` :meth:`apply` returns inputs unchanged.
    min_cutoff, beta, d_cutoff:
        One-Euro parameters shared by every axis.
    """

    def __init__(
        self,
        enabled: bool = True,
        min_cutoff: float = 1.2,
        beta: float = 0.04,
        d_cutoff: float = 1.0,
    ) -> None:
        self.enabled = bool(enabled)
        common = dict(min_cutoff=min_cutoff, beta=beta, d_cutoff=d_cutoff)
        self._filters = {
            name: OneEuroFilter(**common) for name in ("x", "y", "z", "roll", "pitch", "yaw")
        }

    def apply(
        self,
        x: float,
        y: float,
        z: float,
        roll: Optional[float] = None,
        pitch: Optional[float] = None,
        yaw: Optional[float] = None,
        t: Optional[float] = None,
    ):
        """Return filtered ``(x, y, z, roll, pitch, yaw)``.

        Any orientation component passed as ``None`` is returned as ``None``.
        When ``enabled`` is ``False`` all inputs are returned unchanged.
        """
        if not self.enabled:
            return (x, y, z, roll, pitch, yaw)

        if t is None:
            t = time.time()

        fx = self._filters["x"](float(x), t)
        fy = self._filters["y"](float(y), t)
        fz = self._filters["z"](float(z), t)

        out_orient = []
        for name, val in (("roll", roll), ("pitch", pitch), ("yaw", yaw)):
            if val is None:
                out_orient.append(None)
            else:
                out_orient.append(self._filters[name](float(val), t))

        return (fx, fy, fz, *out_orient)

    def reset(self) -> None:
        """Clear all internal filter state/timestamps (call on start/stop)."""
        for filt in self._filters.values():
            filt.reset()
