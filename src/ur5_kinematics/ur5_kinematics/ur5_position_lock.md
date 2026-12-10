# UR5 Teleoperation — Orientation Tracking with Position Lock (Mode 3)

Companion to [ur5_orientation_lock.md](ur5_orientation_lock.md) (mode 2). Same approach, with the roles of position and orientation swapped.

## 1. Objective

The operator controls the orientation of the UR5 end effector while the TCP position stays fixed at the position captured when the mode is activated. The tool rotates in place about the TCP.

All three position constraints and all three orientation constraints are kept, so the existing six-dimensional resolved-rates algorithm is reused unchanged. At a nonsingular configuration the six-dimensional task needs no secondary objective or null-space projection.

## 2. Capture the desired position

When the operator switches to position-lock mode at time $t_0$, read the joint configuration $\mathbf q_0$ and compute:

$$
\boxed{\mathbf p_d=\mathbf p(\mathbf q_0)}.
$$

Keep it constant until the mode is deactivated or explicitly reinitialized:

$$
\mathbf p_d(t)=\mathbf p(\mathbf q_0),\qquad t\geq t_0.
$$

The VR controller keeps generating the desired orientation $R_d(t)$ through the existing clutch mapping. Its position input is ignored while the lock is active.

Do not overwrite $\mathbf p_d$ with the measured position on every control iteration, or the controller loses the fixed reference it needs to correct accumulated position drift.

## 3. Resolved-rates formulation

The goal $(\mathbf p_d, R_d(t))$ goes to the unchanged resolved-rates step:

$$
\dot{\mathbf q}=J^\dagger(\mathbf q)
\begin{bmatrix}
\mathbf v_{cmd}(\mathbf p_d-\mathbf p)\\
\boldsymbol\omega_{cmd}(R_d R^T)
\end{bmatrix}.
$$

When the current position matches the locked one, $\mathbf v_{cmd}=\mathbf 0$ and the command reduces to:

$$
\dot{\mathbf q}=J^\dagger(\mathbf q)
\begin{bmatrix}0&0&0&\omega_x&\omega_y&\omega_z\end{bmatrix}^{T},
$$

which, for ideal nonsingular kinematics, rotates the tool about the TCP with zero linear velocity. Position feedback is kept rather than always commanding $\mathbf v=\mathbf 0$, so that the controller corrects drift caused by discretization, the per-joint step clip, or disturbances.

The pivot point is the TCP used by the resolved-rates step: the flange origin with the default `tool_offset = 0`.

## 4. Integration

| Input | Standard (1) | Orientation lock (2) | Position lock (3) |
| --- | --- | --- | --- |
| Desired position | VR mapping | VR mapping | Captured at activation |
| Desired orientation | VR mapping | Captured at activation | VR mapping |
| Toggle | — | A/X, `/quest_teleop/set_orientation_lock` | B/Y, `/quest_teleop/set_position_lock` |
| Solver | 6-D resolved rates | same | same |

The two locks are mutually exclusive: locking both would freeze the arm. Activating one releases the other (`quest_teleop/modes.py`).

Switching modes while the clutch is held re-anchors the relative mapping at the current controller pose and the last goal. With the position lock on, the last goal is the locked position, so the target does not jump. After unlocking, controller translations apply relative to the locked position.

Implementation: `quest_teleop/position_lock.py` (`PositionLock`) and `quest_teleop/teleop_node.py` (`_update_mode`).

## 5. Validation

| Test | Expected behavior |
| --- | --- |
| Activate the lock while stationary | No change in the position or orientation target |
| Rotate the VR controller | The tool follows the mapped orientation while the TCP stays at $\mathbf p_d$ |
| Translate the VR controller | The robot receives no new position target |
| Inject a position disturbance | Position feedback drives $\epsilon_p$ back toward zero |
| Release and re-grip | The same $\mathbf p_d$ is kept |
| Unlock while the clutch is held | No target jump; the controller drives position again |

`/quest_teleop/metrics` index 0 is $\epsilon_p=\|\mathbf p_d-\mathbf p\|_2$, the quantity to watch in this mode. Index 5 is 1 while the position lock is on.

## 6. Limitations

- Rotating in place about the flange sweeps the wrist through a large joint motion for big rotations. Joint limits, the wrist singularity ($\theta_5\approx0$) and the per-joint speed cap can make $\epsilon_p$ grow temporarily during fast rotations.
- With `enable_orientation:=false` the clutch mapping produces no orientation change, so position lock holds the whole pose (the node logs a warning).
- This note specifies the kinematic approach. It does not establish hardware safety. Validate at low speed (`w_max`, `max_joint_speed`) before normal operation.
