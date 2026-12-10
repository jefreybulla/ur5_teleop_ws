"""Teleop operating modes and their switching rule (no ROS).

    1  standard          controller drives position + orientation
    2  orientation_lock  controller drives position, orientation held (A/X)
    3  position_lock     controller drives orientation, position held (B/Y)

The modes are mutually exclusive: locking both would freeze the arm, so
switching one lock on switches the other off.
"""

from __future__ import annotations

from typing import Optional

STANDARD = 'standard'
ORIENTATION_LOCK = 'orientation_lock'
POSITION_LOCK = 'position_lock'
MODES = (STANDARD, ORIENTATION_LOCK, POSITION_LOCK)


def next_mode(current: str, want_orientation_lock: Optional[bool],
              want_position_lock: Optional[bool]) -> str:
    """Mode after applying lock requests (None = no request for that lock).

    A request that matches the current state is a no-op. If both locks are
    requested on in the same tick, the position lock wins.
    """
    mode = current
    if want_orientation_lock is not None and want_orientation_lock != (mode == ORIENTATION_LOCK):
        mode = ORIENTATION_LOCK if want_orientation_lock else STANDARD
    if want_position_lock is not None and want_position_lock != (mode == POSITION_LOCK):
        if want_position_lock:
            mode = POSITION_LOCK
        elif mode == POSITION_LOCK:
            mode = STANDARD
    return mode


__all__ = ['STANDARD', 'ORIENTATION_LOCK', 'POSITION_LOCK', 'MODES', 'next_mode']
