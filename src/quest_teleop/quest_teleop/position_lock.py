"""Position-lock teleop mode: track orientation, hold a captured position (no ROS).

Mode 3, the counterpart of the orientation lock (mode 2, see
``orientation_lock.py`` and ``ur5_kinematics/ur5_position_lock.md``). When the
mode is activated at t0 the current tool position is captured once,

    p_d = p(q0),

and held until the mode is deactivated. The controller still drives the
desired orientation R_d(t) through the usual clutch mapping, but its position
input is ignored, so the tool rotates in place about the TCP. The goal
(p_d, R_d) goes to the unchanged 6-D resolved-rates step, whose position
feedback keeps correcting drift back to the fixed p_d (p_d is never
overwritten with the measured position).

The locked position persists across clutch release / re-grip cycles until the
lock is switched off.
"""

from __future__ import annotations

from typing import Optional

import numpy as np


class PositionLock:
    """Holds the locked tool position p_d (UR ``base`` frame)."""

    def __init__(self) -> None:
        """Start unlocked."""
        self._p_locked: Optional[np.ndarray] = None

    @property
    def active(self) -> bool:
        """True while the position is locked."""
        return self._p_locked is not None

    @property
    def p_locked(self) -> Optional[np.ndarray]:
        """Copy of the locked p_d, or None when unlocked."""
        return None if self._p_locked is None else self._p_locked.copy()

    def activate(self, p_current: np.ndarray) -> None:
        """Capture p_d = p(q0) once. Call again only to re-initialize."""
        self._p_locked = np.asarray(p_current, dtype=float).reshape(3).copy()

    def deactivate(self) -> None:
        """Release the lock; the controller drives position again."""
        self._p_locked = None

    def desired_position(self, p_mapped: np.ndarray) -> np.ndarray:
        """p_d while locked, otherwise the controller-mapped position."""
        if self._p_locked is None:
            return np.asarray(p_mapped, dtype=float).reshape(3)
        return self._p_locked.copy()


__all__ = ['PositionLock']
