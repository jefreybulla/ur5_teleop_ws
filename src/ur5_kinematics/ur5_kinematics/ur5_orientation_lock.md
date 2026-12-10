# UR5 Teleoperation — Cartesian Position Tracking with Orientation Lock

## 1. Objective

Implement a teleoperation mode in which the operator controls the Cartesian position of the UR5 end effector while its orientation remains fixed at the orientation captured when the mode is activated.

This is a full orientation constraint: the tool maintains its pointing direction and cannot intentionally rotate around its own axis. Although maintaining only the pointing direction requires two orientation constraints, this implementation uses all three orientation constraints to reuse the existing six-dimensional resolved-rates algorithm.

The UR5 has six joint degrees of freedom. At a nonsingular configuration, the six-dimensional task can be satisfied without a secondary objective, null-space projection, or gradient projection method.

## 2. Kinematic model

Let:

- $\mathbf q\in\mathbb R^6$: current joint angles.
- $\mathbf p(\mathbf q)\in\mathbb R^3$: current TCP position, obtained through forward kinematics.
- $R(\mathbf q)\in SO(3)$: current TCP orientation, obtained through forward kinematics.
- $\mathbf p_d\in\mathbb R^3$: desired TCP position, generated from the VR controller using the existing teleoperation mapping.
- $R_d\in SO(3)$: desired (locked) TCP orientation.

The geometric Jacobian relates joint velocities to the Cartesian twist:

$$
\begin{bmatrix}
\mathbf v\\
\boldsymbol\omega
\end{bmatrix}
=
J(\mathbf q)\dot{\mathbf q},
\qquad
J(\mathbf q)=\begin{bmatrix}J_v\\J_\omega\end{bmatrix}
\in\mathbb R^{6\times6}.
$$

All Cartesian quantities in this document are expressed in the robot base frame. The Jacobian must be evaluated at the same TCP as the forward kinematics, with linear rows followed by angular rows. Adapt the error calculation if the existing implementation uses a different convention.

## 3. Capture the desired orientation

When the operator switches to orientation-lock mode at time $t_0$, obtain the current measured joint configuration $\mathbf q_0$ and calculate:

$$
\boxed{R_d=R(\mathbf q_0)}.
$$

Store this rotation matrix once and keep it constant until the mode is deactivated or explicitly reinitialized:

$$
R_d(t)=R(\mathbf q_0),\qquad t\geq t_0.
$$

The VR controller continues to generate the desired position $\mathbf p_d(t)$, but its orientation input is ignored while the lock is active. If the existing position mapping uses relative motion, initialize its reference at activation to avoid a target position jump.

Do not overwrite $R_d$ with the current robot orientation on every control iteration. Doing so would eliminate the fixed reference needed to correct accumulated orientation error.

## 4. Resolved-rates formulation

### 4.1 Position error

$$
\mathbf e_p=\mathbf p_d-\mathbf p(\mathbf q).
$$

The commanded linear velocity is:

$$
\mathbf v_{cmd}=K_p\mathbf e_p,
$$

where $K_p$ is a positive scalar gain or a positive diagonal gain matrix.

### 4.2 Orientation error

Write the current and desired rotation matrices in terms of their columns:

$$
R=\begin{bmatrix}\mathbf r_x&\mathbf r_y&\mathbf r_z\end{bmatrix},
\qquad
R_d=\begin{bmatrix}\mathbf r_{x,d}&\mathbf r_{y,d}&\mathbf r_{z,d}\end{bmatrix}.
$$

Using the base-frame cross-product orientation error:

$$
\boxed{
\mathbf e_R=\frac12\left(
\mathbf r_x\times\mathbf r_{x,d}
+\mathbf r_y\times\mathbf r_{y,d}
+\mathbf r_z\times\mathbf r_{z,d}
\right)
}.
$$

The commanded angular velocity is:

$$
\boldsymbol\omega_{cmd}=K_R\mathbf e_R,
$$

where $K_R$ is a positive scalar gain or a positive diagonal gain matrix.

If the existing resolved-rates controller already implements a compatible orientation-error representation (for example, a rotation-vector or quaternion-based error), reuse it instead of introducing a new representation. The cross-product expression is a local orientation feedback law and vanishes at a relative rotation of 180 degrees as well as at zero error. Capturing the current orientation when the mode starts normally initializes the error near zero.

### 4.3 Joint velocities

Combine the linear and angular velocity commands into a six-dimensional Cartesian twist:

$$
\boxed{
\dot{\mathbf q}=J^\dagger(\mathbf q)
\begin{bmatrix}
K_p(\mathbf p_d-\mathbf p)\\
K_R\mathbf e_R
\end{bmatrix}
}.
$$

Here $J^\dagger$ is the Moore–Penrose pseudoinverse. For a nonsingular square Jacobian, $J^\dagger=J^{-1}$. The existing resolved-rates solver can be reused unchanged, including its existing singularity-handling strategy, if applicable.

When the current orientation exactly matches the locked orientation, $\mathbf e_R=\mathbf 0$ and the command reduces to:

$$
\boxed{
\dot{\mathbf q}=J^\dagger(\mathbf q)
\begin{bmatrix}v_x&v_y&v_z&0&0&0\end{bmatrix}^{T}
}.
$$

In ideal nonsingular kinematics this generates translation with zero angular velocity. Retain orientation feedback rather than always commanding zero angular velocity, so that orientation deviations caused by discretization, disturbances, or tracking error can be corrected.

### 4.4 Joint position commands

If the existing controller outputs joint positions instead of joint velocities, reuse its integration step. For example, first-order integration gives:

$$
\mathbf q_{cmd,k+1}=\mathbf q_k+\Delta t\,\dot{\mathbf q}_k.
$$

Here $\Delta t$ is the control time step in seconds. Continue using the existing controller's integration, feedback, limit checking, and command publishing conventions.

## 5. Integration with the existing teleoperation implementation

The only essential change is how the desired orientation is generated. The forward kinematics, geometric Jacobian, resolved-rates solver, and joint command interface remain shared.

| Input | Standard 6-DoF mode | Orientation-lock mode |
| --- | --- | --- |
| Desired position | VR controller mapping | VR controller mapping |
| Desired orientation | VR controller mapping | Orientation captured at mode activation |
| Task dimensions | 6 | 6 |
| Jacobian | Full $6\times6$ | Full $6\times6$ |
| Resolved-rates algorithm | Existing implementation | Same implementation |
| Gradient projection | Not required | Not required |

### Mode-switching pseudocode

```python
# Illustrative integration pseudocode; adapt names to the existing project.
locked_orientation = None
mode = "standard"


def activate_orientation_lock(q_measured):
    global mode, locked_orientation

    _, R_current = forward_kinematics(q_measured)
    locked_orientation = R_current.copy()
    mode = "orientation_lock"

    # If applicable, reset the existing relative VR position mapping
    # so that switching modes does not cause a target position jump.


def activate_standard_mode():
    global mode, locked_orientation

    mode = "standard"
    locked_orientation = None
    # Reinitialize the existing VR pose mapping as needed for continuity.


def control_step(q_measured, vr_pose, dt):
    p_desired = map_vr_position(vr_pose)

    if mode == "orientation_lock":
        R_desired = locked_orientation
    else:
        R_desired = map_vr_orientation(vr_pose)

    # Reuse the existing resolved-rates solver and its existing interface.
    # Assumed here to return joint velocities.
    q_dot = resolved_rates(q_measured, p_desired, R_desired)

    # If your solver already returns joint angles, use its output directly
    # instead of integrating a second time.
    q_command = q_measured + dt * q_dot

    # Apply the existing safety/limit checks before publishing any command.
    return q_command
```

The function names and signatures above are placeholders, not verified APIs from the existing codebase. No new kinematic solver is needed if the current solver accepts a desired position and orientation.

## 6. Control flow

```mermaid
flowchart TD
    A[Activate orientation-lock mode] --> B[Read current robot joint state]
    B --> C[Capture current TCP orientation as fixed R_d]
    C --> D[Read VR controller position]
    D --> E[Generate desired TCP position p_d]
    E --> F[Existing 6D resolved-rates controller]
    C --> F
    F --> G[Existing joint command generation and safety checks]
    G --> H[UR5]
    H --> I[Read updated measured joint state]
    I --> D
    I --> F
```

## 7. Validation

Test in simulation before commanding the physical UR5. Use reachable trajectories away from singularities and joint limits.

| Test | Expected behavior |
| --- | --- |
| Activate lock while stationary | No abrupt position or orientation target change |
| Move the VR controller along x, y, and z | TCP follows the mapped position while maintaining the captured orientation |
| Rotate the VR controller without changing its mapped position | Robot receives no new orientation target |
| Follow a combined Cartesian trajectory | TCP orientation remains near the captured reference throughout the motion |
| Introduce a small orientation tracking error in simulation | Orientation feedback drives the error toward zero |
| Exit and re-enter lock mode at a different orientation | The newly captured orientation becomes the reference |

Log the position error and full orientation error to quantify performance:

$$
\epsilon_p=\|\mathbf p_d-\mathbf p\|_2,
$$

$$
\epsilon_R=\cos^{-1}\!\left(\operatorname{clip}\left(
\frac{\operatorname{tr}(R_d^TR)-1}{2},-1,1\right)\right).
$$

The orientation metric is the principal angular error in radians (multiply by $180/\pi$ to report degrees). Optionally, log the pointing-direction error separately using the angle between the current and desired tool-axis unit vectors. Set acceptance tolerances based on the application's requirements and measured robot performance.

## 8. Limitations

- Exact simultaneous position and orientation tracking is an ideal velocity-level result for a nonsingular Jacobian and feasible commands. Workspace limits, joint limits, velocity limits, and singularities can prevent exact tracking.
- Damped least-squares inversion, if used by the existing controller, improves numerical robustness near singularities but may introduce Cartesian tracking error.
- Full orientation locking is more restrictive than tool-axis-only locking. It intentionally prevents axial rotation and can reduce the reachable set compared with a five-dimensional position-plus-direction task.
- At full rank, the six-dimensional UR5 Jacobian has a zero-dimensional null space. No explicit secondary optimization is included or required for this mode.
- This document specifies the kinematic approach; it does not establish hardware safety, tune gains, or verify the existing ROS 2 implementation. Retain hardware safety controls, command limits, and stop/watchdog behavior, and validate at low speeds before normal operation.

## Summary

Reuse the existing six-dimensional resolved-rates algorithm. On mode activation, capture and hold the current TCP orientation as the desired orientation, while continuously updating the desired position from the VR controller. Use the same full Jacobian and pose-error feedback to generate joint commands. The result is Cartesian position tracking with full orientation locking, including tool pointing-direction locking, without gradient projection or a secondary objective.
