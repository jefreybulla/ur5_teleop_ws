"""Headless tests (no ROS needed): frames, mapping, closed-loop IK, server."""

import asyncio
import math
import socket
import time
import urllib.request

import numpy as np
import pytest

from quest_teleop.fake_quest import run as fake_run
from quest_teleop.frames import (
    C_XR_TO_ROS, quat_to_rotm, rot_z, rotation_angle, rotm_to_quat,
    xr_position_to_ros, xr_quat_to_ros,
)
from quest_teleop.pose_server import PoseServer
from quest_teleop.teleop_core import (
    ClutchMapper, WorkspaceLimits, alignment_rotation, clip_joint_step, manipulability,
)

RNG = np.random.default_rng(0)


def random_quat():
    q = RNG.normal(size=4)
    return q / np.linalg.norm(q)


# ------------------------------------------------------------------ frames
def test_change_of_basis_is_proper_rotation():
    assert np.allclose(C_XR_TO_ROS @ C_XR_TO_ROS.T, np.eye(3))
    assert np.isclose(np.linalg.det(C_XR_TO_ROS), 1.0)


@pytest.mark.parametrize('xr, ros', [
    ([0, 0, -1], [1, 0, 0]),   # WebXR forward -> ROS +x
    ([1, 0, 0], [0, -1, 0]),   # WebXR right   -> ROS -y
    ([0, 1, 0], [0, 0, 1]),    # WebXR up      -> ROS +z
])
def test_axes(xr, ros):
    assert np.allclose(xr_position_to_ros(xr), ros)


def test_quaternion_conversion_matches_similarity_transform():
    for _ in range(200):
        q = random_quat()
        r_expected = C_XR_TO_ROS @ quat_to_rotm(q) @ C_XR_TO_ROS.T
        assert np.allclose(quat_to_rotm(xr_quat_to_ros(q)), r_expected, atol=1e-12)


def test_quat_rotm_round_trip():
    for _ in range(200):
        r = quat_to_rotm(random_quat())
        assert np.allclose(quat_to_rotm(rotm_to_quat(r)), r, atol=1e-12)


# ------------------------------------------------------------------ mapping
def test_translation_mapping_yaw0():
    m = ClutchMapper(alignment_rotation(0.0))
    p_ee0 = np.array([-0.4, -0.1, 0.4])
    m.engage([0, 0, 1.0], np.eye(3), p_ee0, np.eye(3))
    p, r = m.target([0.05, 0, 1.0], np.eye(3))   # controller 5 cm forward
    # yaw 0 is the identity: controller +x -> UR 'base' +x
    assert np.allclose(p - p_ee0, [0.05, 0, 0])
    assert np.allclose(r, np.eye(3))
    p, _ = m.target([0, 0.05, 1.0], np.eye(3))   # controller 5 cm left
    assert np.allclose(p - p_ee0, [0, 0.05, 0])


def test_translation_mapping_yaw180_is_base_link():
    m = ClutchMapper(alignment_rotation(180.0))
    p_ee0 = np.array([-0.4, -0.1, 0.4])
    m.engage([0, 0, 1.0], np.eye(3), p_ee0, np.eye(3))
    p, _ = m.target([0.05, 0.05, 1.0], np.eye(3))
    # +x/+y in base_link == -x/-y in UR 'base'
    assert np.allclose(p - p_ee0, [-0.05, -0.05, 0])


def test_rotation_mapping_is_relative():
    m = ClutchMapper(alignment_rotation(90.0))
    r_ee0 = quat_to_rotm(random_quat())
    r_c0 = quat_to_rotm(random_quat())
    m.engage([0, 0, 1], r_c0, [-0.4, 0, 0.4], r_ee0)
    _, r_goal = m.target([0, 0, 1], r_c0)          # no controller rotation
    assert np.allclose(r_goal, r_ee0)
    _, r_goal = m.target([0, 0, 1], rot_z(0.3) @ r_c0)   # 0.3 rad yaw in world
    assert np.isclose(rotation_angle(r_goal @ r_ee0.T), 0.3)


def test_workspace_clamp():
    lim = WorkspaceLimits(r_max=0.8, r_min_xy=0.15, z_min=0.05)
    p = lim.clamp([2.0, 0.0, 0.5])
    assert np.linalg.norm(p - [0, 0, 0.089159]) <= 0.8 + 1e-9
    assert lim.clamp([0.0, 0.0, 0.5])[0] == pytest.approx(0.15)
    assert lim.clamp([0.4, 0.0, -1.0])[2] == pytest.approx(0.05)


def test_clip_joint_step_keeps_direction():
    dq = np.array([0.1, -0.4, 0.0, 0.0, 0.2, 0.0])
    out = clip_joint_step(dq, 0.02)
    assert np.max(np.abs(out)) == pytest.approx(0.02)
    assert np.allclose(out / np.linalg.norm(out), dq / np.linalg.norm(dq))


# ------------------------------------------------------- closed loop with our IK
def test_closed_loop_tracks_controller_motion():
    from ur5_kinematics.forward_kinematics import ur5_dirkin
    from ur5_kinematics.resolved_rates import TrajectoryControlParams, resolved_rates_step

    dt = 1 / 50
    params = TrajectoryControlParams(eps_p=0.003, eps_w=0.03, v_min=0.005, v_max=0.25,
                                     w_min=0.05, w_max=1.0, lambda_p=5, lambda_w=5,
                                     dt=dt, rho=1e-3)
    q = np.array([0, -math.pi / 2, math.pi / 2, -math.pi / 2, -math.pi / 2, 0])
    t06 = ur5_dirkin(q)[4][:, :, 5]
    m = ClutchMapper(alignment_rotation(0.0))
    r_c0 = np.eye(3)
    m.engage([0, 0, 1.0], r_c0, t06[:3, 3], t06[:3, :3])
    # Controller: 10 cm forward, 5 cm up, 20 deg yaw.
    p_c, r_c = np.array([0.10, 0, 1.05]), rot_z(math.radians(20))
    p_goal, r_goal = m.target(p_c, r_c)
    for _ in range(int(3.0 / dt)):
        step = resolved_rates_step(q, {'p': p_goal, 'R': r_goal}, params)
        if step.at_goal:
            break
        q = q + clip_joint_step(step.q - q, 1.0 * dt)
    t = ur5_dirkin(q)[4][:, :, 5]
    assert np.linalg.norm(t[:3, 3] - p_goal) < 0.005
    assert rotation_angle(r_goal @ t[:3, :3].T) < 0.05


def test_home_pose_singularity_check():
    """Shared HOME_Q is [0, -90, 90, -90, -90, 0] deg and away from singularities.

    The old demo home had q5 = 0 (wrist_1 and wrist_3 axes parallel), where
    manipulability is ~0; keep it as a sanity check of the metric.
    """
    from ur5_kinematics.forward_kinematics import ur5_dirkin
    from ur5_kinematics.home_pose import HOME_Q
    from ur5_kinematics.jacobian import compute_jacobian

    def w(q):
        f = ur5_dirkin(q)[4]
        return manipulability(compute_jacobian(f, f[:3, 3, 5]))

    expected = [0, -math.pi / 2, math.pi / 2, -math.pi / 2, -math.pi / 2, 0]
    np.testing.assert_allclose(HOME_Q, expected)
    assert w(HOME_Q) > 1e-3
    old_demo_home = [0, -math.pi / 2, math.pi / 2, 0, 0, 0]
    assert w(old_demo_home) < 1e-6


# ------------------------------------------------------------------ protocol
def test_parse_frame_tolerates_null_button_values_and_axes():
    """The Immersive Web Emulator can send null (NaN) button values / axes."""
    from quest_teleop.protocol import parse_frame
    msg = {'type': 'pose', 'seq': 1, 't_client_ms': 1.0, 'rtt_ms': None, 'ref_space': 'local-floor',
           'controllers': {'right': {
               'grip': {'p': [0.0, 1.0, 0.0], 'q': [0.0, 0.0, 0.0, 1.0]},
               'buttons': [[False, None], [True, 1.0]], 'axes': [None, 0.0, 0.5, None]}}}
    c = parse_frame(msg).controllers['right']
    assert c.value(0) == 0.0 and c.pressed(1) and c.value(1) == 1.0
    assert c.axes == [0.0, 0.0, 0.5, 0.0]


# ------------------------------------------------------------------ server
def _free_port():
    s = socket.socket()
    s.bind(('127.0.0.1', 0))
    port = s.getsockname()[1]
    s.close()
    return port


def test_server_end_to_end_with_fake_quest():
    frames = []
    port = _free_port()
    server = PoseServer(frames.append, host='127.0.0.1', port=port, log=lambda s: None)
    server.start()
    try:
        resp = urllib.request.urlopen(f'http://127.0.0.1:{port}/')
        assert resp.headers.get('Cache-Control') == 'no-store'   # page updates must show up
        html = resp.read().decode()
        assert 'navigator.xr' in html
        sent = asyncio.run(fake_run(f'ws://127.0.0.1:{port}/ws', 72.0, 1.0, 0.1, 8.0))
        time.sleep(0.2)
    finally:
        server.stop()
    assert sent >= 65
    assert len(frames) == sent
    assert server.bad_frames == 0
    c = frames[0].controllers['right']
    # fake starts at xr p = [0.1, 1.1, -0.4]  ->  ros [0.4, -0.1, 1.1]
    assert np.allclose(c.grip.p, [0.4, -0.1, 1.1])
    assert c.pressed(1)  # squeeze held at t = 0


# ------------------------------------------------------- orientation lock mode
def _lock_setup():
    from ur5_kinematics.forward_kinematics import ur5_dirkin
    from ur5_kinematics.home_pose import HOME_Q
    from ur5_kinematics.resolved_rates import TrajectoryControlParams

    dt = 1 / 50
    params = TrajectoryControlParams(eps_p=0.003, eps_w=0.03, v_min=0.005, v_max=0.25,
                                     w_min=0.05, w_max=1.0, lambda_p=5, lambda_w=5,
                                     dt=dt, rho=1e-3)
    q = np.asarray(HOME_Q, dtype=float)

    def fk(q):
        t = ur5_dirkin(q)[4][:, :, 5]
        return t[:3, 3].copy(), t[:3, :3].copy()

    return dt, params, q, fk


def test_orientation_lock_holds_captured_rotation():
    from quest_teleop.orientation_lock import OrientationLock

    lock = OrientationLock()
    r_mapped = quat_to_rotm(random_quat())
    assert not lock.active
    assert np.allclose(lock.desired_rotation(r_mapped), r_mapped)

    r0 = quat_to_rotm(random_quat())
    lock.activate(r0)
    r0[:] = 0.0                            # captured copy must not alias the input
    assert lock.active
    for _ in range(5):                     # controller orientation is ignored
        assert np.allclose(lock.desired_rotation(quat_to_rotm(random_quat())), lock.r_locked)
    lock.deactivate()
    assert not lock.active
    assert np.allclose(lock.desired_rotation(r_mapped), r_mapped)


def test_rising_edge_toggles_once_per_press():
    from quest_teleop.orientation_lock import RisingEdge

    edge = RisingEdge()
    presses = [False, True, True, True, False, False, True, False]
    assert [edge(p) for p in presses] == [False, True, False, False, False, False, True, False]


def test_pose_errors_metrics():
    from quest_teleop.orientation_lock import pose_errors

    r_d = np.eye(3)
    eps_p, eps_r, eps_axis = pose_errors([0, 0, 0], r_d, [0.03, 0.04, 0], rot_z(0.2))
    assert eps_p == pytest.approx(0.05)
    assert eps_r == pytest.approx(0.2)
    assert eps_axis == pytest.approx(0.0, abs=1e-7)   # spin about tool z keeps pointing


def test_closed_loop_orientation_lock_tracks_position_only():
    """Controller translates AND rotates; with the lock the tool only translates."""
    from ur5_kinematics.resolved_rates import resolved_rates_step
    from quest_teleop.orientation_lock import OrientationLock, pose_errors

    dt, params, q, fk = _lock_setup()
    p0, r0 = fk(q)
    lock = OrientationLock()
    lock.activate(r0)                                 # R_d = R(q0)
    m = ClutchMapper(alignment_rotation(0.0))
    m.engage([0, 0, 1.0], np.eye(3), p0, r0)

    max_eps_r = 0.0
    n = int(4.0 / dt)
    for k in range(n):
        s = k / (n - 1)
        # 12 cm x, -8 cm y, 6 cm z, while the controller rolls and yaws 40 deg
        p_c = np.array([0.12 * s, -0.08 * s, 1.0 + 0.06 * s])
        r_c = rot_z(math.radians(40) * s) @ quat_to_rotm(
            [math.sin(0.35 * s), 0, 0, math.cos(0.35 * s)])
        p_goal, r_mapped = m.target(p_c, r_c)
        r_goal = lock.desired_rotation(r_mapped)
        assert np.allclose(r_goal, r0)                # no new orientation target
        step = resolved_rates_step(q, {'p': p_goal, 'R': r_goal}, params)
        if not step.at_goal:
            q = q + clip_joint_step(step.q - q, 1.0 * dt)
        _, r = fk(q)
        max_eps_r = max(max_eps_r, pose_errors(p_goal, r0, p0, r)[1])

    for _ in range(int(2.0 / dt)):                    # settle on the final target
        step = resolved_rates_step(q, {'p': p_goal, 'R': r0}, params)
        if step.at_goal:
            break
        q = q + clip_joint_step(step.q - q, 1.0 * dt)
    p, r = fk(q)
    eps_p, eps_r, eps_axis = pose_errors(p_goal, r0, p, r)
    assert np.allclose(p_goal - p0, [0.12, -0.08, 0.06])
    assert eps_p < 0.005
    assert eps_r < 0.03
    assert eps_axis < 0.03
    assert max_eps_r < 0.05                           # held throughout the motion


def test_orientation_lock_corrects_disturbance():
    """Orientation feedback drives an injected orientation error back toward R_d."""
    from ur5_kinematics.resolved_rates import resolved_rates_step
    from quest_teleop.orientation_lock import OrientationLock, pose_errors

    dt, params, q, fk = _lock_setup()
    p0, r0 = fk(q)
    lock = OrientationLock()
    lock.activate(r0)
    q = q + np.array([0, 0, 0, 0.1, -0.1, 0.15])     # wrist disturbance
    _, r = fk(q)
    eps_before = pose_errors(p0, r0, p0, r)[1]
    assert eps_before > 0.1
    for _ in range(int(3.0 / dt)):
        step = resolved_rates_step(q, {'p': p0, 'R': lock.desired_rotation(np.eye(3))}, params)
        if step.at_goal:
            break
        q = q + clip_joint_step(step.q - q, 1.0 * dt)
    p, r = fk(q)
    eps_p, eps_r, _ = pose_errors(p0, r0, p, r)
    assert eps_r < 0.03 and eps_p < 0.005


def test_lock_persists_across_clutch_and_reanchor_has_no_jump():
    """Re-grip keeps R_d; re-anchoring at the last goal on a mode switch keeps the target."""
    from quest_teleop.orientation_lock import OrientationLock

    _, _, q, fk = _lock_setup()
    p0, r0 = fk(q)
    lock = OrientationLock()
    lock.activate(r0)
    m = ClutchMapper(alignment_rotation(0.0))

    # First grip, move, release, re-grip with the controller rotated.
    m.engage([0, 0, 1.0], np.eye(3), p0, r0)
    p_goal, _ = m.target([0.05, 0, 1.0], rot_z(0.5))
    m.release()
    r_c = rot_z(0.8)
    m.engage([0.3, 0.2, 1.1], r_c, p_goal, rot_z(0.1) @ r0)   # tool drifted slightly
    _, r_mapped = m.target([0.3, 0.2, 1.1], r_c)
    assert np.allclose(lock.desired_rotation(r_mapped), r0)   # still the first R_d

    # Unlock while engaged: re-anchor at (controller now, last goal) -> no jump.
    p_last, r_last = m.target([0.35, 0.2, 1.1], r_c)
    r_last = lock.desired_rotation(r_last)
    lock.deactivate()
    m.engage([0.35, 0.2, 1.1], r_c, p_last, lock.desired_rotation(r_last))
    p_new, r_new = m.target([0.35, 0.2, 1.1], r_c)
    assert np.allclose(p_new, p_last) and np.allclose(r_new, r0)
    # ...and from there the controller drives orientation again (relative).
    _, r_new = m.target([0.35, 0.2, 1.1], rot_z(0.2) @ r_c)
    assert rotation_angle(r_new @ r0.T) == pytest.approx(0.2)


# --------------------------------------------------- position lock (mode 3)
def test_position_lock_holds_captured_position():
    from quest_teleop.position_lock import PositionLock

    lock = PositionLock()
    p_mapped = RNG.normal(size=3)
    assert not lock.active and lock.p_locked is None
    assert np.allclose(lock.desired_position(p_mapped), p_mapped)

    p0 = RNG.normal(size=3)
    lock.activate(p0)
    p0_copy = p0.copy()
    p0[:] = 0.0                            # captured copy must not alias the input
    assert lock.active and np.allclose(lock.p_locked, p0_copy)
    for _ in range(5):                     # controller position is ignored
        assert np.allclose(lock.desired_position(RNG.normal(size=3)), p0_copy)
    lock.deactivate()
    assert not lock.active
    assert np.allclose(lock.desired_position(p_mapped), p_mapped)


@pytest.mark.parametrize('current, want_o, want_p, expected', [
    ('standard', None, None, 'standard'),
    ('standard', True, None, 'orientation_lock'),
    ('standard', None, True, 'position_lock'),
    ('standard', False, False, 'standard'),             # already unlocked: no-op
    ('orientation_lock', False, None, 'standard'),
    ('orientation_lock', None, True, 'position_lock'),   # mutually exclusive
    ('orientation_lock', None, False, 'orientation_lock'),
    ('position_lock', None, False, 'standard'),
    ('position_lock', True, None, 'orientation_lock'),
    ('position_lock', False, None, 'position_lock'),
    ('position_lock', True, False, 'orientation_lock'),
    ('standard', True, True, 'position_lock'),           # both requested: position wins
])
def test_next_mode(current, want_o, want_p, expected):
    from quest_teleop.modes import next_mode
    assert next_mode(current, want_o, want_p) == expected


def test_closed_loop_position_lock_tracks_orientation_only():
    """Controller translates AND rotates; with the lock the tool only rotates in place."""
    from ur5_kinematics.resolved_rates import resolved_rates_step
    from quest_teleop.orientation_lock import pose_errors
    from quest_teleop.position_lock import PositionLock

    dt, params, q, fk = _lock_setup()
    p0, r0 = fk(q)
    lock = PositionLock()
    lock.activate(p0)                                 # p_d = p(q0)
    m = ClutchMapper(alignment_rotation(0.0))
    m.engage([0, 0, 1.0], np.eye(3), p0, r0)

    max_eps_p = 0.0
    n = int(4.0 / dt)
    for k in range(n):
        s = k / (n - 1)
        # 12 cm x, -8 cm y, 6 cm z, while the controller yaws 30 and rolls 25 deg
        p_c = np.array([0.12 * s, -0.08 * s, 1.0 + 0.06 * s])
        r_c = rot_z(math.radians(30) * s) @ quat_to_rotm(
            [math.sin(math.radians(25) / 2 * s), 0, 0, math.cos(math.radians(25) / 2 * s)])
        p_mapped, r_goal = m.target(p_c, r_c)
        p_goal = lock.desired_position(p_mapped)
        assert np.allclose(p_goal, p0)                # no new position target
        step = resolved_rates_step(q, {'p': p_goal, 'R': r_goal}, params)
        if not step.at_goal:
            q = q + clip_joint_step(step.q - q, 1.0 * dt)
        p, _ = fk(q)
        max_eps_p = max(max_eps_p, float(np.linalg.norm(p - p0)))

    for _ in range(int(2.0 / dt)):                    # settle on the final target
        step = resolved_rates_step(q, {'p': p0, 'R': r_goal}, params)
        if step.at_goal:
            break
        q = q + clip_joint_step(step.q - q, 1.0 * dt)
    p, r = fk(q)
    eps_p, eps_r, _ = pose_errors(p0, r_goal, p, r)
    assert rotation_angle(r_goal @ r0.T) > math.radians(30)   # the tool really turned
    assert eps_p < 0.005
    assert eps_r < 0.03
    assert max_eps_p < 0.01                           # held throughout the motion


def test_position_lock_corrects_disturbance():
    """Position feedback drives an injected position error back toward p_d."""
    from ur5_kinematics.resolved_rates import resolved_rates_step
    from quest_teleop.orientation_lock import pose_errors
    from quest_teleop.position_lock import PositionLock

    dt, params, q, fk = _lock_setup()
    p0, r0 = fk(q)
    lock = PositionLock()
    lock.activate(p0)
    q = q + np.array([0.1, -0.08, 0.1, 0, 0, 0])     # arm disturbance
    p, _ = fk(q)
    assert np.linalg.norm(p - p0) > 0.03
    for _ in range(int(3.0 / dt)):
        step = resolved_rates_step(q, {'p': lock.desired_position(np.zeros(3)), 'R': r0}, params)
        if step.at_goal:
            break
        q = q + clip_joint_step(step.q - q, 1.0 * dt)
    p, r = fk(q)
    eps_p, eps_r, _ = pose_errors(p0, r0, p, r)
    assert eps_p < 0.005 and eps_r < 0.03


def test_position_lock_persists_across_clutch_and_reanchor_has_no_jump():
    """Re-grip keeps p_d; re-anchoring at the last goal on a mode switch keeps the target."""
    from quest_teleop.position_lock import PositionLock

    _, _, q, fk = _lock_setup()
    p0, r0 = fk(q)
    lock = PositionLock()
    lock.activate(p0)
    m = ClutchMapper(alignment_rotation(0.0))

    # First grip, move, release, re-grip somewhere else.
    m.engage([0, 0, 1.0], np.eye(3), p0, r0)
    _, r_goal = m.target([0.05, 0, 1.0], rot_z(0.5))
    m.release()
    r_c = rot_z(0.8)
    m.engage([0.3, 0.2, 1.1], r_c, p0 + [0.002, 0, 0], r_goal)   # tool drifted slightly
    p_mapped, _ = m.target([0.4, 0.1, 1.2], r_c)
    assert np.allclose(lock.desired_position(p_mapped), p0)    # still the first p_d

    # Unlock while engaged: re-anchor at (controller now, last goal) -> no jump.
    p_last, r_last = m.target([0.4, 0.1, 1.2], r_c)
    p_last = lock.desired_position(p_last)
    lock.deactivate()
    m.engage([0.4, 0.1, 1.2], r_c, lock.desired_position(p_last), r_last)
    p_new, r_new = m.target([0.4, 0.1, 1.2], r_c)
    assert np.allclose(p_new, p0) and np.allclose(r_new, r_last)
    # ...and from there the controller drives position again (relative).
    p_new, _ = m.target([0.45, 0.1, 1.2], r_c)
    assert np.allclose(p_new - p0, [0.05, 0, 0])


# ------------------------------------------------------- teleop mode display
def test_page_knows_every_teleop_mode():
    from pathlib import Path

    from quest_teleop.modes import MODES
    html = (Path(__file__).parents[1] / 'quest_teleop/web/index.html').read_text()
    for name in MODES + ('unknown',):
        assert f'{name}:' in html


def test_server_pushes_teleop_mode_and_still_receives_poses():
    """set_status() reaches the page; new pages get the latest status; poses still flow."""
    import json

    import aiohttp

    frames = []
    port = _free_port()
    server = PoseServer(frames.append, host='127.0.0.1', port=port, log=lambda s: None)
    server.start()
    pose = {'type': 'pose', 'seq': 0, 't_client_ms': 0.0, 'rtt_ms': None,
            'ref_space': 'local-floor', 'controllers': {'right': {
                'grip': {'p': [0.0, 1.0, 0.0], 'q': [0.0, 0.0, 0.0, 1.0]}}}}

    async def page():
        got = []
        async with aiohttp.ClientSession() as s:
            async with s.ws_connect(f'ws://127.0.0.1:{port}/ws') as ws:
                got.append(json.loads((await ws.receive(timeout=2.0)).data))   # on connect
                await ws.send_str(json.dumps(pose))
                server.set_status(mode='orientation_lock')   # as the ROS thread would
                server.set_status(mode='orientation_lock')   # unchanged: not re-sent
                got.append(json.loads((await ws.receive(timeout=2.0)).data))
                await ws.send_str(json.dumps(pose))
                await asyncio.sleep(0.2)
        return got

    try:
        server.set_status(mode='standard')
        got = asyncio.run(page())
    finally:
        server.stop()
    assert got == [{'type': 'status', 'mode': 'standard'},
                   {'type': 'status', 'mode': 'orientation_lock'}]
    assert len(frames) == 2 and server.bad_frames == 0
