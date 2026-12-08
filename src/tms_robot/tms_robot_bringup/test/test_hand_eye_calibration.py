"""Offline checks of hand_eye_calibration.

Board pose from a rendered ChArUco board, and the full solve on synthetic
robot motion with a known camera mount.
"""
import importlib.util
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

# Load the source file directly: a stale installed tms_robot_bringup may
# already be imported during collection.
_SRC = Path(__file__).resolve().parents[1] / 'tms_robot_bringup' / 'hand_eye_calibration.py'
_spec = importlib.util.spec_from_file_location('hand_eye_calibration', _SRC)
he = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(he)


class FakeCam:
    K = np.array([[650.0, 0, 640], [0, 650.0, 360], [0, 0, 1]])   # D405 at 1280x720
    dist = np.zeros(5)


def render_board(T_cam_board):
    """Draw the ChArUco board at pose T_cam_board on a white 1280x720 image."""
    board = he.make_board()
    w, h = 2200, 1600   # 10 px/mm, no margin: the image spans the 220x160 mm board
    flat = board.generateImage((w, h), marginSize=0)
    # board metres -> flat-image px, fitted from a straight-on detection
    corners, ids, _, _ = cv2.aruco.CharucoDetector(board).detectBoard(flat)
    obj, img = board.matchImagePoints(corners, ids)
    A = np.hstack([obj.reshape(-1, 3)[:, :2], np.ones((len(ids), 1))])
    M = np.linalg.lstsq(A, img.reshape(-1, 2), rcond=None)[0]
    px = np.float32([[0, 0], [w, 0], [w, h], [0, h]])
    xy = (px - M[2]) @ np.linalg.inv(M[:2])
    obj3 = np.hstack([xy, np.zeros((4, 1))])
    cam_px, _ = cv2.projectPoints(obj3, cv2.Rodrigues(T_cam_board[:3, :3])[0],
                                  T_cam_board[:3, 3], FakeCam.K, FakeCam.dist)
    H = cv2.getPerspectiveTransform(px, np.float32(cam_px.reshape(4, 2)))
    img = cv2.warpPerspective(flat, H, (1280, 720), borderValue=255, flags=cv2.INTER_AREA)
    return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)


def test_board_pose_matches_ground_truth():
    truth = he.make_T(Rotation.from_euler('xyz', [20, -15, 25], degrees=True).as_matrix(),
                      [-0.10, -0.05, 0.28])
    T, _ = he.detect_target(render_board(truth), he.make_detector(), FakeCam)
    assert T is not None
    assert np.linalg.norm(T[:3, 3] - truth[:3, 3]) < 0.001
    err = Rotation.from_matrix(T[:3, :3].T @ truth[:3, :3]).as_rotvec()
    assert np.degrees(np.linalg.norm(err)) < 0.2


def test_board_too_small_in_view_is_rejected():
    far = he.make_T(np.eye(3), [-0.11, -0.08, 3.0])
    T, _ = he.detect_target(render_board(far), he.make_detector(), FakeCam)
    assert T is None


class FakeNode:
    def log(self, msg):
        print(msg)   # shown with pytest -s

    def get_logger(self):
        return self

    error = warning = info = log


def test_solve_recovers_camera_mount(tmp_path, monkeypatch):
    monkeypatch.setattr(he, 'CALIB_DIR', tmp_path)
    rng = np.random.default_rng(0)
    X = he.make_T(Rotation.from_euler('xyz', [-30, 2, 90], degrees=True).as_matrix(), [0.05, -0.08, 0.12])
    W = he.make_T(Rotation.from_euler('x', 180, degrees=True).as_matrix(), [0.6, 0.1, 0.05])   # tag on the table
    home = he.make_T(Rotation.from_euler('x', 180, degrees=True).as_matrix(), [0.6, 0.1, 0.45])
    flanges, tags = [], []
    for dx, dy, dz, *drot in he.CALIB_WAYPOINTS_DELTA[:20]:
        G = he.make_T(home[:3, :3] @ cv2.Rodrigues(np.array(drot, dtype=np.float64))[0], home[:3, 3] + [dx, dy, dz])
        T_cam_tag = np.linalg.inv(X) @ np.linalg.inv(G) @ W
        T_cam_tag[:3, 3] += rng.normal(0, 0.0003, 3)   # 0.3 mm detection noise
        flanges.append(G)
        tags.append(T_cam_tag)
    assert he.HandEyeCalibration.solve(FakeNode(), flanges, tags)
    T_tcp_cam = np.load(tmp_path / 'T_tcp_cam.npy')
    expected = np.linalg.inv(he.make_T(np.eye(3), he.TCP_OFFSET_M)) @ X
    assert np.linalg.norm(T_tcp_cam[:3, 3] - expected[:3, 3]) < 0.002
    assert np.allclose(T_tcp_cam[:3, :3], expected[:3, :3], atol=0.01)
    assert len(list(tmp_path.glob('calib_report_*.md'))) == 1


def test_too_few_poses_saves_nothing(tmp_path, monkeypatch):
    monkeypatch.setattr(he, 'CALIB_DIR', tmp_path)
    assert not he.HandEyeCalibration.solve(FakeNode(), [np.eye(4)] * 3, [np.eye(4)] * 3)
    assert not (tmp_path / 'T_tcp_cam.npy').exists()
