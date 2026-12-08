"""Shared UR5 home joint configuration."""

import math

# [0, -90, 90, -90, -90, 0] deg: elbow up, tool pointing down.
# q5 = -90 deg keeps the wrist away from its singularity at q5 = 0 / +-180 deg,
# where the wrist_1 and wrist_3 axes become parallel and the Jacobian loses rank.
HOME_Q = [
    0.0,
    -math.pi / 2,
    math.pi / 2,
    -math.pi / 2,
    -math.pi / 2,
    0.0,
]
