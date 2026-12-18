"""ArUco 标记检测与位姿估计。"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np


@dataclass
class MarkerPose:
    """单个 ArUco 标记的检测结果。"""
    id: int
    T_marker2cam: np.ndarray   # (4, 4) 标记到相机坐标系的变换
    reprojection_error: float = 0.0  # 重投影误差 (px)
    solutions: tuple = ()           # 候选位姿 (T_marker2cam, reproj_error)，按误差升序


class ArUcoDetector:
    """ArUco 标记检测器，返回最接近相机的目标标记的位姿。

    Args:
        marker_length_m: 标记实际边长（米，黑色边框外沿）
        aruco_dict_id:   cv2.aruco 字典 ID，默认 DICT_4X4_50 = 0
        target_marker_id: 指定只检测该 ID 的标记；None = 使用最近的标记
    """

    def __init__(
        self,
        marker_length_m: float = 0.05,
        aruco_dict_id: int = 0,
        target_marker_id: Optional[int] = None,
    ) -> None:
        self._length = marker_length_m
        self._tid = target_marker_id
        self._dict = cv2.aruco.getPredefinedDictionary(aruco_dict_id)
        self._params = self._create_detector_params()
        self._detector = cv2.aruco.ArucoDetector(self._dict, self._params) if hasattr(cv2.aruco, "ArucoDetector") else None
        half = self._length / 2.0
        self._object_points = np.array(
            [
                [-half,  half, 0.0],
                [ half,  half, 0.0],
                [ half, -half, 0.0],
                [-half, -half, 0.0],
            ],
            dtype=np.float64,
        )

    @staticmethod
    def _create_detector_params():
        if hasattr(cv2.aruco, "DetectorParameters"):
            return cv2.aruco.DetectorParameters()
        return cv2.aruco.DetectorParameters_create()

    def _detect_markers(self, gray: np.ndarray):
        if self._detector is not None:
            return self._detector.detectMarkers(gray)
        return cv2.aruco.detectMarkers(gray, self._dict, parameters=self._params)

    def _estimate_pose(self, corner: np.ndarray, K: np.ndarray, D: np.ndarray):
        image_points = np.asarray(corner, dtype=np.float64).reshape(4, 2)
        K = np.asarray(K, dtype=np.float64)
        D = np.asarray(D, dtype=np.float64).reshape(-1, 1)

        solutions = []
        if hasattr(cv2, "solvePnPGeneric") and hasattr(cv2, "SOLVEPNP_IPPE_SQUARE"):
            try:
                _, rvecs, tvecs, reproj = cv2.solvePnPGeneric(
                    self._object_points,
                    image_points,
                    K,
                    D,
                    flags=cv2.SOLVEPNP_IPPE_SQUARE,
                )
                for rvec, tvec, err in zip(rvecs, tvecs, np.asarray(reproj).reshape(-1)):
                    rvec = np.asarray(rvec, dtype=np.float64).reshape(3)
                    tvec = np.asarray(tvec, dtype=np.float64).reshape(3)
                    T = np.eye(4)
                    T[:3, :3], _ = cv2.Rodrigues(rvec)
                    T[:3, 3] = tvec
                    solutions.append((T, float(err)))
            except cv2.error:
                solutions = []

        if not solutions:
            ok, rvec, tvec = cv2.solvePnP(
                self._object_points,
                image_points,
                K,
                D,
                flags=getattr(cv2, "SOLVEPNP_IPPE_SQUARE", cv2.SOLVEPNP_ITERATIVE),
            )
            if not ok:
                ok, rvec, tvec = cv2.solvePnP(self._object_points, image_points, K, D)
            if not ok:
                return [], None, None
            rvec = np.asarray(rvec, dtype=np.float64).reshape(3)
            tvec = np.asarray(tvec, dtype=np.float64).reshape(3)
            T = np.eye(4)
            T[:3, :3], _ = cv2.Rodrigues(rvec)
            T[:3, 3] = tvec
            solutions.append((T, 0.0))

        # 过滤标记背面朝向相机的解；无剩余时保留全部。
        facing = []
        for T, err in solutions:
            z_axis = T[:3, 2]
            if float(np.dot(z_axis, -T[:3, 3])) > 0.0:
                facing.append((T, err))
        if facing:
            solutions = facing
        solutions.sort(key=lambda item: item[1])
        best_T, best_err = solutions[0]
        return solutions, best_T, best_err

    def detect_and_draw(self, bgr: np.ndarray, K: np.ndarray, D: np.ndarray):
        """一次检测：绘制所有标记，返回最近的匹配目标及标注图。"""
        vis = bgr.copy()
        corners, ids, _ = self._detect_markers(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY))
        if ids is None or len(ids) == 0:
            return None, vis

        cv2.aruco.drawDetectedMarkers(vis, corners, ids)
        best = None
        best_z = float("inf")
        for corner, mid in zip(corners, ids.flatten()):
            solutions, best_T, best_err = self._estimate_pose(corner, K, D)
            if best_T is None:
                continue
            rvec, _ = cv2.Rodrigues(best_T[:3, :3])
            tvec = best_T[:3, 3]
            cv2.drawFrameAxes(vis, K, D, rvec, tvec, 0.03)
            if self._tid is not None and mid != self._tid:
                continue
            if tvec[2] < best_z:
                best_z = tvec[2]
                best = MarkerPose(
                    int(mid),
                    best_T,
                    reprojection_error=best_err,
                    solutions=tuple(solutions),
                )
        return best, vis
