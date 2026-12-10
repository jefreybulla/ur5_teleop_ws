"""Orientation-lock teleop mode: track position, hold a captured orientation (no ROS).

See ``ur5_kinematics/ur5_orientation_lock.md``. When the mode is activated at
t0 the current tool orientation is captured once,

    R_d = R(q0),

and held until the mode is deactivated. The controller still drives the
desired position p_d(t) through the usual clutch mapping, but its orientation
input is ignored. The goal (p_d, R_d) goes to the unchanged 6-D resolved-rates
step, whose axis-angle orientation feedback keeps correcting drift back to the
fixed R_d (R_d is never overwritten with the measured orientation).

Unlike ``enable_orientation:=false`` (which re-captures the orientation every
time the clutch closes), the locked orientation persists across clutch
release / re-grip cycles until the lock is switched off.
"""

from __future__ import annotations

import math
from typing import Optional, Tuple

import numpy as np


class OrientationLock:
    """Holds the locked tool orientation R_d (UR ``base`` frame)."""

    def __init__(self) -> None:
        """Start unlocked."""
        self._r_locked: Optional[np.ndarray] = None

    @property
    def active(self) -> bool:
        """True while the orientation is locked."""
        return self._r_locked is not None

    @property
    def r_locked(self) -> Optional[np.ndarray]:
        """Copy of the locked R_d, or None when unlocked."""
        return None if self._r_locked is None else self._r_locked.copy()

    def activate(self, r_current: np.ndarray) -> None:
        """Capture R_d = R(q0) once. Call again only to re-initialize."""
        self._r_locked = np.asarray(r_current, dtype=float).reshape(3, 3).copy()

    def deactivate(self) -> None:
        """Release the lock; the controller drives orientation again."""
        self._r_locked = None

    def desired_rotation(self, r_mapped: np.ndarray) -> np.ndarray:
        """R_d while locked, otherwise the controller-mapped orientation."""
        if self._r_locked is None:
            return np.asarray(r_mapped, dtype=float).reshape(3, 3)
        return self._r_locked.copy()


class RisingEdge:
    """Turns a held button into a single toggle event per press."""

    def __init__(self) -> None:
        """Start with the button released."""
        self._prev = False

    def __call__(self, pressed: bool) -> bool:
        """Return True only on the released -> pressed transition."""
        fired = bool(pressed) and not self._prev
        self._prev = bool(pressed)
        return fired

    def reset(self, pressed: bool = False) -> None:
        """Set the remembered button state without firing."""
        self._prev = bool(pressed)


def _angle_between(a: np.ndarray, b: np.ndarray) -> float:
    c = float(np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b)))
    return math.acos(max(-1.0, min(1.0, c)))


def pose_errors(
    p_d: np.ndarray, r_d: np.ndarray, p: np.ndarray, r: np.ndarray, tool_axis: int = 2,
) -> Tuple[float, float, float]:
    """Validation metrics from the design doc, section 7.

    Returns (eps_p [m], eps_R [rad], eps_axis [rad]):
      eps_p    = ||p_d - p||
      eps_R    = acos(clip((tr(R_d^T R) - 1) / 2, -1, 1))   full orientation error
      eps_axis = angle between the current and desired tool axes (pointing error),
                 tool_axis 2 = tool z (the UR flange approach axis).
    """
    p_d = np.asarray(p_d, dtype=float).reshape(3)
    p = np.asarray(p, dtype=float).reshape(3)
    r_d = np.asarray(r_d, dtype=float).reshape(3, 3)
    r = np.asarray(r, dtype=float).reshape(3, 3)
    eps_p = float(np.linalg.norm(p_d - p))
    eps_r = math.acos(max(-1.0, min(1.0, (float(np.trace(r_d.T @ r)) - 1.0) / 2.0)))
    eps_axis = _angle_between(r_d[:, tool_axis], r[:, tool_axis])
    return eps_p, eps_r, eps_axis


__all__ = ['OrientationLock', 'RisingEdge', 'pose_errors']
