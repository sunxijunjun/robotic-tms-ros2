#!/usr/bin/env python3
"""Eye-in-hand calibration of the wrist D405, run as a dev task from the UI.

ROS 2 port of Documents/TMS/local_codes/find_keypoints/0_5_calibrate_hand_eye.py:
same waypoints, target capture, 5-solver AX=XB solve, outlier rejection,
report and output file. Differences from the dev script:
  * Motion: MoveIt Cartesian paths (collision-checked against the cell model)
    executed by move_group, so the robot stays under ROS control. Waypoints
    MoveIt cannot reach without collision are skipped, not forced.
  * Flange pose: TF ur10e_base -> ur10e_tool0, so the pendant TCP setting
    does not matter (the dev script needed TCP = 'Flange').
  * Target: ChArUco board (calibration_target/*.pdf) instead of one big
    AprilTag: 70 corners give a much better pose per frame and still work
    when the board is partly out of view. Color stream at 1280x720.
  * The camera pipeline is paused to free the D405 and restarted afterwards.
    The live view is published to /camera/ai_results (UI camera panel).

Output, where the camera pipeline loads it from:
  find_keypoints/calibration/T_tcp_cam.npy (old file backed up) + calib_report_<ts>.md

Start: select "hand_eye_calibration" in the UI (Show developer tasks) or
    ros2 run tms_robot_bringup hand_eye_calibration
SIGINT (UI Cancel Task) stops the robot and aborts. Already captured poses
are still solved if there are enough.
"""
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import pyrealsense2 as rs
import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.srv import GetCartesianPath
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformListener

# ── Setup (verify before each session) ────────────────────────────────────────
# Board: calibration_target/charuco_260x200_8x11_20_15_DICT_5X5.pdf (calib.io).
# Print at 100%, mount flat and rigid, then measure 10 squares with calipers and
# set SQUARE_M = measured / 10 (MARKER_M scales with it).
BOARD_SQUARES = (11, 8)     # columns, rows
SQUARE_M = 0.020
MARKER_M = 0.015
BOARD_DICT = cv2.aruco.DICT_5X5_50   # board uses IDs 0-43; 5X5 dictionaries share a prefix
MIN_CORNERS = 20            # of 70 inner corners, per frame
RS_SERIAL = '261922270626'  # D405 eye-in-hand (pinned)
RS_W, RS_H, RS_FPS = 1280, 720, 30   # 2x the pixels per square of 640x480
TCP_OFFSET_M = np.array([0.0, 0.0, 0.190])   # coil face from flange, as the camera pipeline expects

BASE_FRAME = 'ur10e_base'     # UR controller base frame: same axes as the dev script's RTDE poses
FLANGE_FRAME = 'ur10e_tool0'  # = UR 'Flange' TCP
PLANNING_GROUP = 'ur_arm'

LOCAL_CODES = Path.home() / 'Documents' / 'TMS' / 'local_codes'
CALIB_DIR = LOCAL_CODES / 'find_keypoints' / 'calibration'
CAMERA_DIR = LOCAL_CODES / 'camera_ros2_topic'
CAMERA_SCRIPT = '0_4_estimate_normal.py'
LOG_DIR = Path.home() / 'tms_session_logs'

# ── Safety limits (same as the dev script) ────────────────────────────────────
MOVE_RADIUS_M = 0.20   # flange must stay within 20 cm of the start pose
MOVE_VEL = 0.04        # m/s Cartesian speed of the flange
SAFE_Z_MIN = 0.15      # refuse to start if the flange is below 15 cm in the base frame
EXEC_TIMEOUT_S = 60.0

N_POSES_MIN = 8
N_POSES_TARGET = 20
OUTLIER_SIGMA = 2.0

# (dx, dy, dz [m, base frame], drx, dry, drz [rad axis-angle, flange frame]):
# R_target = R_home @ R_delta. Copied from the dev script (2026-05-18 set).
_T, _S, _P, _D = 0.35, 0.52, 0.10, 0.07   # tilt ~20°, spin ~30°, 10 cm, 7 cm diagonal
CALIB_WAYPOINTS_DELTA = [
    (0, 0, 0, _T, 0, 0), (0, 0, 0, -_T, 0, 0), (0, 0, 0, 0, _T, 0), (0, 0, 0, 0, -_T, 0),
    (0, 0, 0, 0, 0, _S), (0, 0, 0, 0, 0, -_S), (0, 0, 0, _T, _T, 0), (0, 0, 0, -_T, -_T, 0),
    (_P, 0, 0, 0, _T, 0), (-_P, 0, 0, 0, -_T, 0), (0, _P, 0, _T, 0, 0), (0, -_P, 0, -_T, 0, 0),
    (0, 0, 0.07, 0, 0, _S), (0, 0, -0.07, 0, 0, -_S),
    (_D, _D, 0, _T, _T, 0), (-_D, _D, 0, _T, -_T, 0), (_D, -_D, 0, -_T, _T, 0), (-_D, -_D, 0, -_T, -_T, 0),
    (_D, 0, 0.05, _T, _T, _S), (-_D, 0, 0.05, -_T, -_T, -_S), (0, _D, -0.05, _T, 0, _S),
    # pure Z (decouples depth-scale error from rotation)
    (0, 0, 0.12, 0, 0, 0), (0, 0, -0.06, 0, 0, 0),
    (0, 0, 0.10, _T, 0, 0), (0, 0, 0.10, 0, _T, 0), (0, 0, 0.10, 0, 0, _S), (0, 0, -0.06, _T, _T, 0),
    # pure XY
    (_P, 0, 0, 0, 0, 0), (-_P, 0, 0, 0, 0, 0), (0, _P, 0, 0, 0, 0), (0, -_P, 0, 0, 0, 0),
]



def make_board():
    if not hasattr(cv2.aruco, 'CharucoDetector'):
        raise RuntimeError(f'ChArUco detection needs OpenCV >= 4.7 (found {cv2.__version__})')
    board = cv2.aruco.CharucoBoard(
        BOARD_SQUARES, SQUARE_M, MARKER_M, cv2.aruco.getPredefinedDictionary(BOARD_DICT))
    # calib.io boards with an even row count use the pre-4.6 OpenCV layout:
    # without this, 0 of 70 corners are found (checked on the rendered PDF).
    board.setLegacyPattern(True)
    return board

def park_martin(R_g2b, t_g2b, R_t2c, t_t2c):
    """Park & Martin AX=XB solve over all pose pairs, same I/O as cv2.calibrateHandEye.

    OpenCV 5 dropped calibrateHandEye; this keeps the result independent of the
    installed OpenCV version.
    """
    G = [make_T(R, t) for R, t in zip(R_g2b, t_g2b)]
    C = [make_T(R, t) for R, t in zip(R_t2c, t_t2c)]
    pairs = [(i, j) for i in range(len(G)) for j in range(i + 1, len(G))]
    A = [np.linalg.inv(G[j]) @ G[i] for i, j in pairs]
    B = [C[j] @ np.linalg.inv(C[i]) for i, j in pairs]
    M = sum(np.outer(Rotation.from_matrix(b[:3, :3]).as_rotvec(), Rotation.from_matrix(a[:3, :3]).as_rotvec())
            for a, b in zip(A, B))
    w, V = np.linalg.eigh(M.T @ M)
    R_x = V @ np.diag(w ** -0.5) @ V.T @ M.T
    lhs = np.vstack([a[:3, :3] - np.eye(3) for a in A])
    rhs = np.concatenate([R_x @ b[:3, 3] - a[:3, 3] for a, b in zip(A, B)])
    return R_x, np.linalg.lstsq(lhs, rhs, rcond=None)[0].reshape(3, 1)


SOLVERS = {'Park-Martin (numpy)': park_martin}
for _method, _name in (('CALIB_HAND_EYE_TSAI', 'Tsai'), ('CALIB_HAND_EYE_PARK', 'Park'),
                       ('CALIB_HAND_EYE_HORAUD', 'Horaud'), ('CALIB_HAND_EYE_ANDREFF', 'Andreff'),
                       ('CALIB_HAND_EYE_DANIILIDIS', 'Daniilidis')):
    if hasattr(cv2, 'calibrateHandEye'):   # OpenCV 4 only
        SOLVERS[_name] = (lambda *a, m=getattr(cv2, _method): cv2.calibrateHandEye(*a, method=m))


def make_T(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(t).flatten()
    return T


def mean_rotation(Rs):
    """Geodesic-mean approximation on SO(3) via SVD of the arithmetic mean."""
    U, _, Vt = np.linalg.svd(np.mean(Rs, axis=0))
    if np.linalg.det(U @ Vt) < 0:
        U[:, -1] *= -1
    return U @ Vt


# ── Camera pipeline pause / resume ────────────────────────────────────────────
def stop_camera_pipeline():
    """SIGINT the camera pipeline (it holds the D405). Returns True if it was running."""
    if subprocess.run(['pkill', '-INT', '-f', CAMERA_SCRIPT]).returncode != 0:
        return False
    for _ in range(20):
        time.sleep(0.5)
        if subprocess.run(['pgrep', '-f', CAMERA_SCRIPT], capture_output=True).returncode != 0:
            return True
    subprocess.run(['pkill', '-KILL', '-f', CAMERA_SCRIPT])
    time.sleep(1.0)
    return True


def start_camera_pipeline():
    """Restart the camera the way run_all_launch_with_camera.sh does."""
    LOG_DIR.mkdir(exist_ok=True)
    log = open(LOG_DIR / time.strftime('camera_%Y-%m-%d_%H-%M-%S.log'), 'w')
    proc = subprocess.Popen(['python3', '-u', CAMERA_SCRIPT], cwd=CAMERA_DIR,
                            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    # The bringup terminal stops "its" camera via these pid files at shutdown.
    for pidfile in LOG_DIR.glob('camera_*.pid'):
        pidfile.write_text(f'{proc.pid}\n')
    return proc.pid


class RSCamera:
    def __init__(self):
        self.pipeline = rs.pipeline()
        cfg = rs.config()
        cfg.enable_device(RS_SERIAL)
        cfg.enable_stream(rs.stream.color, RS_W, RS_H, rs.format.bgr8, RS_FPS)
        profile = self.pipeline.start(cfg)
        intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.K = np.array([[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1]])
        self.dist = np.array(intr.coeffs, dtype=np.float64)
        for _ in range(30):   # auto-exposure settle
            self.pipeline.wait_for_frames()

    def grab(self):
        return np.asanyarray(self.pipeline.wait_for_frames(5000).get_color_frame().get_data())

    def stop(self):
        self.pipeline.stop()


def make_detector():
    return cv2.aruco.CharucoDetector(make_board())


def detect_target(frame, detector, cam):
    """Return (T_cam_board or None, annotated frame): IPPE on the ChArUco corners + LM refine."""
    vis = frame.copy()
    corners, ids, _, _ = detector.detectBoard(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
    if ids is None or len(ids) < MIN_CORNERS:
        return None, vis
    # OpenCV 5 returns (N, 2) / (N,), OpenCV 4 (N, 1, 2) / (N, 1): use the 4.x shapes.
    corners, ids = corners.reshape(-1, 1, 2), ids.reshape(-1, 1)
    cv2.aruco.drawDetectedCornersCharuco(vis, corners, ids, (0, 255, 0))
    obj_pts, img_pts = detector.getBoard().matchImagePoints(corners, ids)
    ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, cam.K, cam.dist, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        return None, vis
    rvec, tvec = cv2.solvePnPRefineLM(obj_pts, img_pts, cam.K, cam.dist, rvec, tvec)
    return make_T(cv2.Rodrigues(rvec)[0], tvec), vis


# ── AX = XB solve (residuals, outliers, report as in the dev script) ─────────────────────────────
def compute_pair_residuals(R_g2b, t_g2b, R_t2c, t_t2c, R_x, t_x):
    """Per-consecutive-pair residuals: A = inv(G[i+1]) @ G[i], B = T[i+1] @ inv(T[i])."""
    T_x = make_T(R_x, t_x)
    rot_e, trans_e = [], []
    for i in range(len(R_g2b) - 1):
        A = np.linalg.inv(make_T(R_g2b[i + 1], t_g2b[i + 1])) @ make_T(R_g2b[i], t_g2b[i])
        B = make_T(R_t2c[i + 1], t_t2c[i + 1]) @ np.linalg.inv(make_T(R_t2c[i], t_t2c[i]))
        AX, XB = A @ T_x, T_x @ B
        dR = AX[:3, :3].T @ XB[:3, :3]
        rot_e.append(float(np.degrees(np.arccos(np.clip((np.trace(dR) - 1) / 2.0, -1.0, 1.0)))))
        trans_e.append(float(np.linalg.norm(AX[:3, 3] - XB[:3, 3]) * 1000.0))
    return float(np.mean(rot_e)), float(np.mean(trans_e)), rot_e, trans_e


def solve_all_methods(R_g2b, t_g2b, R_t2c, t_t2c):
    results = []
    for name, solver in SOLVERS.items():
        try:
            R_fc, t_fc = solver(R_g2b, t_g2b, R_t2c, t_t2c)
            mr, mt, _, _ = compute_pair_residuals(R_g2b, t_g2b, R_t2c, t_t2c, R_fc, t_fc)
            results.append({'name': name, 'R': R_fc, 't': t_fc, 'rot': mr, 'trans': mt})
        except Exception as e:   # one solver failing must not stop the others
            results.append({'name': name, 'error': str(e)})
    return results


def reject_outlier(R_g2b, t_g2b, R_t2c, t_t2c, R_x, t_x):
    """Index of the pose whose adjacent pair residual exceeds mean + OUTLIER_SIGMA·σ, else None."""
    _, _, rot_e, trans_e = compute_pair_residuals(R_g2b, t_g2b, R_t2c, t_t2c, R_x, t_x)
    if len(rot_e) < 4:
        return None
    rot, trans = np.array(rot_e), np.array(trans_e)
    pair = np.maximum((rot - rot.mean()) / (rot.std() + 1e-9),
                      (trans - trans.mean()) / (trans.std() + 1e-9))
    if pair.max() < OUTLIER_SIGMA:
        return None
    pose = [max(pair[max(k - 1, 0):k + 1]) for k in range(len(R_g2b))]
    return int(np.argmax(pose))


def score(r):
    return r['rot'] + r['trans'] / 10.0


def save_report(path, n_used, n_dropped, results, best, T_flange_cam, T_tcp_cam, per_rot, per_trans):
    lines = [
        '# Hand-Eye Calibration Report', '',
        f'**Run:** {datetime.now():%Y-%m-%d %H:%M:%S}',
        f'**Poses used:** {n_used}  (dropped as outliers: {n_dropped})',
        f'**Best solver:** **{best}**',
        f'**Mean AX=XB residual:** {np.mean(per_rot):.3f}°  /  {np.mean(per_trans):.2f} mm', '',
        '> Target: rotation residual < 0.5°, translation residual < 3 mm.', '',
        '## Per-solver residuals', '', '| Solver | Rotation | Translation |', '|---|---|---|',
    ]
    for r in results:
        if 'error' in r:
            lines.append(f"| {r['name']} | FAILED | — |")
        else:
            mark = '  ← best' if r['name'] == best else ''
            lines.append(f"| {r['name']} | {r['rot']:.3f}° | {r['trans']:.2f} mm |{mark}")
    lines += ['', '## Per-pair residuals', '', '| Pair | Rotation [°] | Translation [mm] |', '|---|---|---|']
    lines += [f'| {i}→{i + 1} | {rd:.3f} | {td:.2f} |' for i, (rd, td) in enumerate(zip(per_rot, per_trans))]
    t = T_flange_cam[:3, 3] * 1000
    lines += ['', '## Transforms', '',
              f'`T_flange_cam` translation: [{t[0]:+.1f}, {t[1]:+.1f}, {t[2]:+.1f}] mm '
              f'(magnitude {np.linalg.norm(t):.1f} mm)', '',
              '### `T_tcp_cam` (saved to calibration/T_tcp_cam.npy)', '', '```']
    lines += ['  ' + '  '.join(f'{v:+.5f}' for v in row) for row in T_tcp_cam]
    lines += ['```', '', '## Next steps', '',
              '1. Run `0_6_validate_eyeinhand.py`: dX/dY/dZ should all be < 5 mm.',
              '2. Run `0_7_multiview_refine.py` Phase 4: the old bias_correction.npy belongs to the old calibration.',
              '', '*Generated by `tms_robot_bringup/hand_eye_calibration` (ROS 2 port of 0_5).*', '']
    path.write_text('\n'.join(lines), encoding='utf-8')


class HandEyeCalibration(Node):
    def __init__(self):
        super().__init__('hand_eye_calibration')
        # TF on its own node + thread: always fresh while the main thread blocks on camera/MoveIt.
        self.tf = Buffer()
        self.tf_node = rclpy.create_node('hand_eye_calibration_tf')
        self.tf_listener = TransformListener(self.tf, self.tf_node, spin_thread=True)
        self.cartesian = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.execute = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
        self.view_pub = self.create_publisher(Image, '/camera/ai_results', 1)
        self.goal = None

    def log(self, msg):
        self.get_logger().info(msg)

    def wait(self, future, timeout):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        return future.result() if future.done() else None

    def flange(self):
        """4x4 pose of the flange in the base frame (latest TF)."""
        tr = self.tf.lookup_transform(BASE_FRAME, FLANGE_FRAME, Time(), timeout=Duration(seconds=2.0))
        q, p = tr.transform.rotation, tr.transform.translation
        return make_T(Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix(), [p.x, p.y, p.z])

    def move_to(self, T):
        """Collision-checked straight-line flange move. Returns an error string, or None on success."""
        here = self.flange()
        d_rot = np.degrees(np.arccos(np.clip((np.trace(here[:3, :3].T @ T[:3, :3]) - 1) / 2, -1, 1)))
        if np.linalg.norm(here[:3, 3] - T[:3, 3]) < 0.002 and d_rot < 0.5:
            return None   # already there: MoveIt rejects zero-length paths
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = T[:3, 3]
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = \
            Rotation.from_matrix(T[:3, :3]).as_quat()
        req = GetCartesianPath.Request()
        req.header.frame_id = BASE_FRAME
        req.start_state.is_diff = True   # plan from the current robot state
        req.group_name = PLANNING_GROUP
        req.link_name = FLANGE_FRAME
        req.waypoints = [pose]
        req.max_step = 0.005
        req.revolute_jump_threshold = 0.2   # rad per 5 mm step: no wrist flips
        req.avoid_collisions = True
        req.max_velocity_scaling_factor = 0.2
        req.max_acceleration_scaling_factor = 0.2
        req.cartesian_speed_limited_link = FLANGE_FRAME
        req.max_cartesian_speed = MOVE_VEL
        res = self.wait(self.cartesian.call_async(req), 10.0)
        if res is None:
            return 'compute_cartesian_path timed out'
        if res.fraction < 0.999:
            return f'only {res.fraction * 100:.0f}% of the path is collision-free/reachable'
        handle = self.wait(self.execute.send_goal_async(ExecuteTrajectory.Goal(trajectory=res.solution)), 5.0)
        if handle is None or not handle.accepted:
            return 'trajectory rejected by move_group'
        self.goal = handle
        result = self.wait(handle.get_result_async(), EXEC_TIMEOUT_S)
        self.goal = None
        if result is None:
            return 'execution timed out'
        if result.result.error_code.val != 1:
            return f'execution failed (MoveIt error code {result.result.error_code.val})'
        return None

    def stop_motion(self):
        if self.goal is not None:
            self.get_logger().warning('Stopping robot motion')
            self.wait(self.goal.cancel_goal_async(), 3.0)
            self.goal = None

    def show(self, vis, text):
        for i, line in enumerate(text):
            cv2.putText(vis, line, (10, 30 + 30 * i), cv2.FONT_HERSHEY_PLAIN, 1.5, (0, 255, 255), 2)
        msg = Image(height=vis.shape[0], width=vis.shape[1], encoding='bgr8', step=vis.shape[1] * 3, data=vis.tobytes())
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'd405'
        self.view_pub.publish(msg)

    def stable_tag_pose(self, cam, detector, home_pos, n_frames=20, max_t_std_mm=1.5, max_r_std_deg=1.0):
        """Average 20 detections + flange poses at a stationary pose; None if unstable."""
        time.sleep(0.8)   # vibration damping
        tags, flanges, vis = [], [], None
        for _ in range(n_frames):
            T, vis = detect_target(cam.grab(), detector, cam)
            if T is None:
                continue
            F = self.flange()
            if np.linalg.norm(F[:3, 3] - home_pos) > MOVE_RADIUS_M + 0.02:
                raise RuntimeError('Safety sphere violated: flange is '
                                   f'{np.linalg.norm(F[:3, 3] - home_pos) * 100:.1f} cm from start')
            tags.append(T)
            flanges.append(F)
        if len(tags) < 6:
            return None, None, vis, f'board ({MIN_CORNERS}+ corners) seen in {len(tags)}/{n_frames} frames'
        t_std = (np.array([T[:3, 3] for T in tags]) * 1000).std(axis=0).max()
        r_std = np.degrees(np.array([cv2.Rodrigues(T[:3, :3])[0].ravel() for T in tags]).std(axis=0).max())
        if t_std > max_t_std_mm or r_std > max_r_std_deg:
            return None, None, vis, f'board pose unstable (t_std {t_std:.1f} mm, r_std {r_std:.2f}°)'
        T_tag = make_T(mean_rotation([T[:3, :3] for T in tags]), np.mean([T[:3, 3] for T in tags], axis=0))
        T_fl = make_T(mean_rotation([F[:3, :3] for F in flanges]), np.mean([F[:3, 3] for F in flanges], axis=0))
        return T_tag, T_fl, vis, None

    def collect(self, cam, poses_flange, poses_tag):
        """Visit the waypoints and fill the pose lists in place (kept on abort)."""
        home = self.flange()
        if home[2, 3] < SAFE_Z_MIN:
            raise RuntimeError(f'Flange Z={home[2, 3]:.3f} m < {SAFE_Z_MIN} m: move the robot up first')
        home_pos = home[:3, 3]
        self.log(f'Start pose: x={home_pos[0]:.4f} y={home_pos[1]:.4f} z={home_pos[2]:.4f} '
                 f'({len(CALIB_WAYPOINTS_DELTA)} waypoints, target {N_POSES_TARGET} captures)')
        detector = make_detector()
        for idx, (dx, dy, dz, *drot) in enumerate(CALIB_WAYPOINTS_DELTA, 1):
            if np.linalg.norm([dx, dy, dz]) > MOVE_RADIUS_M:
                continue
            target = make_T(home[:3, :3] @ cv2.Rodrigues(np.array(drot, dtype=np.float64))[0],
                            home_pos + [dx, dy, dz])
            self.log(f'[{idx}/{len(CALIB_WAYPOINTS_DELTA)}] move (captured {len(poses_flange)})')
            err = self.move_to(target)
            if err:
                self.get_logger().warning(f'  waypoint {idx} skipped: {err}')
                err = self.move_to(home)
                if err:
                    raise RuntimeError(f'Could not return to start pose: {err}')
                continue
            T_tag, T_fl, vis, why = self.stable_tag_pose(cam, detector, home_pos)
            if vis is not None:
                self.show(vis, ['HAND-EYE CALIBRATION', f'Pose {idx}/{len(CALIB_WAYPOINTS_DELTA)}',
                                f'Captured {len(poses_flange) + (T_tag is not None)}',
                                'BOARD OK' if T_tag is not None else 'SKIP'])
            if T_tag is None:
                self.get_logger().warning(f'  waypoint {idx} skipped: {why}')
            else:
                poses_flange.append(T_fl)
                poses_tag.append(T_tag)
                self.log(f'  pair {len(poses_flange)} captured')
            err = self.move_to(home)
            if err:
                raise RuntimeError(f'Could not return to start pose: {err}')
            if len(poses_flange) >= N_POSES_TARGET:
                break

    def solve(self, poses_flange, poses_tag):
        n = len(poses_flange)
        if n < N_POSES_MIN:
            self.get_logger().error(f'Only {n} poses captured (need >= {N_POSES_MIN}): calibration NOT saved')
            return False
        Rb, tb = [p[:3, :3] for p in poses_flange], [p[:3, 3:4] for p in poses_flange]
        Rt, tt = [p[:3, :3] for p in poses_tag], [p[:3, 3:4] for p in poses_tag]
        results = solve_all_methods(Rb, tb, Rt, tt)
        for r in results:
            self.log(f"  {r['name']:<11s} " + (f"FAILED: {r['error']}" if 'error' in r
                                                else f"rot={r['rot']:.3f}°  trans={r['trans']:.2f} mm"))
        valid = [r for r in results if 'error' not in r]
        if not valid:
            self.get_logger().error('All hand-eye solvers failed: calibration NOT saved')
            return False
        best = min(valid, key=score)
        R_fc, t_fc, dropped = best['R'], best['t'], 0
        while len(Rb) - 1 >= N_POSES_MIN:
            k = reject_outlier(Rb, tb, Rt, tt, R_fc, t_fc)
            if k is None:
                break
            self.log(f'  outlier: dropping pose {k}')
            Rb, tb, Rt, tt = (lst[:k] + lst[k + 1:] for lst in (Rb, tb, Rt, tt))
            dropped += 1
            R_fc, t_fc = SOLVERS[best['name']](Rb, tb, Rt, tt)
        if dropped:
            results = solve_all_methods(Rb, tb, Rt, tt)
            valid = [r for r in results if 'error' not in r]
            if valid:
                best = min(valid, key=score)
                R_fc, t_fc = best['R'], best['t']

        T_flange_cam = make_T(R_fc, t_fc)
        T_flange_tcp = make_T(np.eye(3), TCP_OFFSET_M)
        T_tcp_cam = np.linalg.inv(T_flange_tcp) @ T_flange_cam
        _, _, per_rot, per_trans = compute_pair_residuals(Rb, tb, Rt, tt, R_fc, t_fc)

        CALIB_DIR.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        out = CALIB_DIR / 'T_tcp_cam.npy'
        backup = 'no previous file'
        if out.exists():
            (CALIB_DIR / f'T_tcp_cam_{stamp}.npy').write_bytes(out.read_bytes())
            backup = f'previous backed up as T_tcp_cam_{stamp}.npy'
        np.save(out, T_tcp_cam)
        report = CALIB_DIR / f'calib_report_{stamp}.md'
        save_report(report, len(Rb), dropped, results, best['name'], T_flange_cam, T_tcp_cam, per_rot, per_trans)
        self.log(f"Best solver {best['name']}: mean residual {np.mean(per_rot):.3f}° / {np.mean(per_trans):.2f} mm "
                 f'(target < 0.5° / < 3 mm), |t_flange_cam| = {np.linalg.norm(t_fc) * 1000:.1f} mm')
        self.log(f'Saved {out} ({backup}), report {report.name}')
        return True


def main():
    # Own SIGINT handling: a KeyboardInterrupt with the context still alive
    # lets us cancel the running trajectory before exiting.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = HandEyeCalibration()
    poses_flange, poses_tag, ok = [], [], False
    camera_was_running = False
    cam = None
    try:
        if not node.cartesian.wait_for_service(timeout_sec=10.0) or \
                not node.execute.wait_for_server(timeout_sec=10.0):
            raise RuntimeError('move_group is not running (no /compute_cartesian_path or /execute_trajectory)')
        camera_was_running = stop_camera_pipeline()
        if camera_was_running:
            node.log('Camera pipeline paused to free the D405')
        cam = RSCamera()
        node.collect(cam, poses_flange, poses_tag)
    except KeyboardInterrupt:
        node.get_logger().warning('Calibration aborted by operator')
        node.stop_motion()
    except Exception as e:   # report every failure in the UI log, then clean up
        node.get_logger().error(f'Calibration stopped: {e}')
        node.stop_motion()
    finally:
        if cam is not None:
            cam.stop()
    try:
        ok = node.solve(poses_flange, poses_tag)
    except Exception as e:
        node.get_logger().error(f'Solve failed: {e}')
    finally:
        if camera_was_running:
            node.log(f'Camera pipeline restarted (pid {start_camera_pipeline()})')
        node.tf_node.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
