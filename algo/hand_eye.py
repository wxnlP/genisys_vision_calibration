"""手眼标定 — 基于 OpenCV calibrateHandEye 与鲁棒优化。"""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from pathlib import Path
from typing import List, Optional, Sequence, Tuple, Union

import cv2
import numpy as np


class CalibMode(Enum):
    EYE_IN_HAND = "eye_in_hand"   # 相机在末端，随末端运动


_OPENCV_INIT_METHODS = {
    "TSAI":       cv2.CALIB_HAND_EYE_TSAI,
    "PARK":       cv2.CALIB_HAND_EYE_PARK,
    "HORAUD":     cv2.CALIB_HAND_EYE_HORAUD,
    "ANDREFF":    cv2.CALIB_HAND_EYE_ANDREFF,
    "DANIILIDIS": cv2.CALIB_HAND_EYE_DANIILIDIS,
}


@dataclass
class CalibResult:
    T_result: np.ndarray    # (4, 4) 手眼变换矩阵
    mode: str               # CalibMode.value
    method: str = "ROBUST"
    n_samples: int = 0
    n_inliers: int = 0
    inlier_mask: Optional[np.ndarray] = None
    selected_options: Optional[np.ndarray] = None


@dataclass
class _Sample:
    T_gripper2base: np.ndarray   # (4, 4)
    options: List[np.ndarray]    # 同帧候选 T_marker2cam
    option_errors: List[float]   # 候选重投影误差
    selected_option: int = 0     # 当前选中的候选下标

    @property
    def T_marker2cam(self) -> np.ndarray:
        return self.options[self.selected_option]


def _rotvec_to_matrix(rvec: np.ndarray) -> np.ndarray:
    return cv2.Rodrigues(np.asarray(rvec, dtype=np.float64).reshape(3, 1))[0]


def _matrix_to_rotvec(R: np.ndarray) -> np.ndarray:
    return cv2.Rodrigues(np.asarray(R, dtype=np.float64))[0].reshape(3)


def _make_pose(rvec: np.ndarray, tvec: np.ndarray) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = _rotvec_to_matrix(rvec)
    T[:3, 3] = np.asarray(tvec, dtype=np.float64).reshape(3)
    return T


def _rotation_angle(Ra: np.ndarray, Rb: np.ndarray) -> float:
    c = np.clip((np.trace(Ra.T @ Rb) - 1.0) / 2.0, -1.0, 1.0)
    return float(np.arccos(c))


def _mean_rotation(rotations: Sequence[np.ndarray]) -> np.ndarray:
    M = np.mean(np.stack(rotations, axis=0), axis=0)
    U, _, Vt = np.linalg.svd(M)
    R = U @ Vt
    if np.linalg.det(R) < 0:
        U[:, -1] *= -1
        R = U @ Vt
    return R


def _lm(residual_fn, x0: np.ndarray, max_iter: int = 80, tol: float = 1e-10):
    """Levenberg-Marquardt 最小二乘求解（数值雅可比）。"""
    x = np.asarray(x0, dtype=np.float64).copy()
    r = np.asarray(residual_fn(x), dtype=np.float64)
    cost = float(np.dot(r, r))
    lam = 1e-3
    n = len(x)
    for _ in range(max_iter):
        J = np.empty((len(r), n))
        for j in range(n):
            eps = 1e-6 * max(1.0, abs(x[j]))
            xp = x.copy()
            xp[j] += eps
            J[:, j] = (np.asarray(residual_fn(xp), dtype=np.float64) - r) / eps
        A = J.T @ J
        g = J.T @ r
        improved = False
        dx = np.zeros_like(x)
        for _ in range(12):
            try:
                dx = np.linalg.solve(
                    A + lam * np.diag(np.maximum(np.diag(A), 1e-12)), -g
                )
            except np.linalg.LinAlgError:
                lam *= 10
                continue
            xn = x + dx
            rn = np.asarray(residual_fn(xn), dtype=np.float64)
            cn = float(np.dot(rn, rn))
            if cn < cost:
                prev = cost
                x, r, cost = xn, rn, cn
                lam = max(lam * 0.3, 1e-12)
                improved = True
                if np.linalg.norm(dx) < tol or (prev - cost) < tol * max(1.0, prev):
                    return x, cost
                break
            lam *= 10
        if not improved:
            break
    return x, cost


class HandEyeCalibrator:
    """
    手眼标定器。

    Eye-in-Hand 模式：
        求解 T_cam2gripper，使得
            T_marker2base = T_gripper2base @ T_cam2gripper @ T_marker2cam
        在所有姿态下恒成立。

    使用方法：
        calib = HandEyeCalibrator(CalibMode.EYE_IN_HAND)
        calib.add_sample(T_gripper2base, T_marker2cam, alternatives=[(T, err), ...])
        ...
        result = calib.calibrate()
        rms_mm, rms_deg = calib.closed_loop_rms(result.T_result)
        HandEyeCalibrator.save(result, "hand_eye.npz", meta, calib.samples)
    """

    # 旋转残差权重 (m/rad)
    ROT_WEIGHT = 0.4

    def __init__(
        self,
        mode: CalibMode = CalibMode.EYE_IN_HAND,
    ) -> None:
        if mode != CalibMode.EYE_IN_HAND:
            raise ValueError("Only eye-in-hand calibration is supported")
        self._mode = mode
        self._samples: List[_Sample] = []
        self._inlier_mask: Optional[np.ndarray] = None
        self._selected_options: Optional[np.ndarray] = None

    @property
    def n_samples(self) -> int:
        return len(self._samples)

    @property
    def samples(self) -> List[_Sample]:
        return self._samples

    def add_sample(
        self,
        T_gripper2base: np.ndarray,
        T_marker2cam: np.ndarray,
        alternatives: Optional[Sequence] = None,
    ) -> None:
        """
        添加一个标定样本。

        Args:
            T_gripper2base: (4,4) 末端到基座的变换（正运动学 FK 输出）
            T_marker2cam:   (4,4) 标记到相机的变换（ArUco 检测输出）
            alternatives:   可选的同帧候选解，元素为 (T, reproj_error) 或 T
        """
        T0 = np.asarray(T_marker2cam, dtype=np.float64)
        options: List[np.ndarray] = []
        errors: List[float] = []
        if alternatives:
            for alt in alternatives:
                if isinstance(alt, tuple) and len(alt) == 2:
                    T, err = alt
                    err = float(err)
                else:
                    T, err = alt, 0.0
                T = np.asarray(T, dtype=np.float64)
                if any(np.allclose(T, o, atol=1e-9) for o in options):
                    continue
                options.append(T)
                errors.append(err)
        if not any(np.allclose(T0, o, atol=1e-9) for o in options):
            options.insert(0, T0)
            errors.insert(0, 0.0)
        order = np.argsort(errors, kind="stable")
        self._samples.append(_Sample(
            T_gripper2base=np.asarray(T_gripper2base, dtype=np.float64),
            options=[options[i] for i in order],
            option_errors=[errors[i] for i in order],
        ))

    # ---------- 求解辅助 ----------

    def _solve_cv(self, samples: Sequence[_Sample]) -> List[Tuple[str, np.ndarray]]:
        R_g2b = [s.T_gripper2base[:3, :3] for s in samples]
        t_g2b = [s.T_gripper2base[:3, 3].reshape(3, 1) for s in samples]
        R_t2c = [s.T_marker2cam[:3, :3] for s in samples]
        t_t2c = [s.T_marker2cam[:3, 3].reshape(3, 1) for s in samples]
        results: List[Tuple[str, np.ndarray]] = []
        for name, flag in _OPENCV_INIT_METHODS.items():
            try:
                R_c2g, t_c2g = cv2.calibrateHandEye(
                    R_g2b, t_g2b, R_t2c, t_t2c, method=flag
                )
            except cv2.error:
                continue
            T = np.eye(4, dtype=np.float64)
            T[:3, :3] = R_c2g
            T[:3, 3] = np.asarray(t_c2g, dtype=np.float64).reshape(3)
            results.append((name, T))
        return results

    @staticmethod
    def _translation_arrays(samples: Sequence[_Sample]):
        Rg = np.stack([s.T_gripper2base[:3, :3] for s in samples])
        pg = np.stack([s.T_gripper2base[:3, 3] for s in samples])
        pc = np.stack([s.T_marker2cam[:3, 3] for s in samples])
        return Rg, pg, pc

    def _translation_init(self) -> Tuple[np.ndarray, np.ndarray]:
        """仅用平移约束求初值。"""
        samples = self._samples
        Rg, pg, pc = self._translation_arrays(samples)

        def make_resid():
            def residual(x):
                R = _rotvec_to_matrix(x[:3])
                t = x[3:6]
                pm = x[6:9]
                pred = pg + np.einsum("nij,nj->ni", Rg, t + pc @ R.T)
                return (pred - pm).ravel()
            return residual

        resid = make_resid()
        starts: List[np.ndarray] = []
        for _, T in self._solve_cv(samples):
            R = T[:3, :3]
            t = T[:3, 3]
            pm_pred = pg + np.einsum("nij,nj->ni", Rg, (pc @ R.T) + t)
            starts.append(np.r_[_matrix_to_rotvec(R), t, np.median(pm_pred, axis=0)])
        if not starts:
            starts.append(np.r_[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.4, 0.0, 0.0])

        best_x = None
        best_cost = np.inf
        for x0 in starts:
            x, cost = _lm(resid, x0)
            if cost < best_cost:
                best_x, best_cost = x, cost
        assert best_x is not None
        X = _make_pose(best_x[:3], best_x[3:6])
        return X, best_x[6:9]

    def _sample_poses(self, X: np.ndarray, indices: Optional[Sequence[int]] = None):
        if indices is None:
            samples = self._samples
        else:
            samples = [self._samples[i] for i in indices]
        Tg = np.stack([s.T_gripper2base for s in samples])
        Tm = np.stack([s.T_marker2cam for s in samples])
        return Tg, Tm

    def _predict_marker_base(self, X: np.ndarray, indices: Optional[Sequence[int]] = None):
        Tg, Tm = self._sample_poses(X, indices)
        return np.einsum("nij,jk,nkl->nil", Tg, X, Tm)

    def _reference_pose(self, X: np.ndarray) -> np.ndarray:
        """计算标记在基座系中的鲁棒平均位姿。"""
        poses = self._predict_marker_base(X)
        if len(poses) == 0:
            raise ValueError("no samples")
        t_ref = np.median(poses[:, :3, 3], axis=0)
        Rs = [T[:3, :3] for T in poses]
        R_ref = _mean_rotation(Rs)
        for _ in range(3):
            angles = np.array([_rotation_angle(R_ref, R) for R in Rs])
            keep = angles <= max(np.median(angles) * 3.0, np.radians(10.0))
            if keep.all() or keep.sum() < 3:
                break
            R_ref = _mean_rotation([R for R, k in zip(Rs, keep) if k])
        T_ref = np.eye(4)
        T_ref[:3, :3] = R_ref
        T_ref[:3, 3] = t_ref
        return T_ref

    def _pose_error(self, T_a: np.ndarray, T_b: np.ndarray) -> Tuple[float, float]:
        dt = float(np.linalg.norm(T_a[:3, 3] - T_b[:3, 3]))
        dr = _rotation_angle(T_a[:3, :3], T_b[:3, :3])
        return dt, dr

    def _select_options(self, X: np.ndarray, T_ref: np.ndarray) -> None:
        """选择与参考位姿最一致的候选解。"""
        for sample in self._samples:
            best_i = 0
            best_score = np.inf
            for i, T_opt in enumerate(sample.options):
                T_pred = sample.T_gripper2base @ X @ T_opt
                dt, dr = self._pose_error(T_pred, T_ref)
                score = dt + self.ROT_WEIGHT * dr
                if score < best_score:
                    best_score = score
                    best_i = i
            sample.selected_option = best_i

    def _consensus_errors(self, X: np.ndarray, T_ref: np.ndarray):
        dt = np.empty(len(self._samples))
        dr = np.empty(len(self._samples))
        for i, sample in enumerate(self._samples):
            T_pred = sample.T_gripper2base @ X @ sample.T_marker2cam
            dt[i], dr[i] = self._pose_error(T_pred, T_ref)
        return dt, dr

    def _compute_inlier_mask(self, dt: np.ndarray, dr: np.ndarray) -> np.ndarray:
        med_t = float(np.median(dt))
        med_r = float(np.median(dr))
        mad_t = float(np.median(np.abs(dt - med_t)))
        mad_r = float(np.median(np.abs(dr - med_r)))
        thr_t = max(0.02, med_t + 5.0 * 1.4826 * mad_t)
        thr_r = max(np.radians(3.0), med_r + 5.0 * 1.4826 * mad_r)
        mask = (dt <= thr_t) & (dr <= thr_r)
        if mask.sum() < 5:
            # 内点不足时保留误差最小的样本。
            order = np.argsort(dt + self.ROT_WEIGHT * dr)
            mask = np.zeros_like(mask)
            mask[order[: min(5, len(mask))]] = True
        return mask

    def _refine_full(self, X0: np.ndarray, T_ref0: np.ndarray, mask: np.ndarray):
        Tg, Tm = self._sample_poses(X0, np.where(mask)[0])
        rot_weight = self.ROT_WEIGHT

        def residual(x):
            X = _make_pose(x[:3], x[3:6])
            T_ref = _make_pose(x[6:9], x[9:12])
            out = []
            for T_g, T_m in zip(Tg, Tm):
                T_pred = T_g @ X @ T_m
                dt = T_pred[:3, 3] - T_ref[:3, 3]
                dr = _matrix_to_rotvec(T_ref[:3, :3].T @ T_pred[:3, :3])
                out.append(dt)
                out.append(rot_weight * dr)
            return np.concatenate(out)

        x0 = np.r_[
            _matrix_to_rotvec(X0[:3, :3]),
            X0[:3, 3],
            _matrix_to_rotvec(T_ref0[:3, :3]),
            T_ref0[:3, 3],
        ]
        x, _ = _lm(residual, x0)
        X = _make_pose(x[:3], x[3:6])
        T_ref = _make_pose(x[6:9], x[9:12])
        return X, T_ref

    # ---------- 公开接口 ----------

    def calibrate(self, min_samples: int = 5) -> CalibResult:
        """
        计算手眼变换。

        Args:
            min_samples: 最少样本数（< 此值会抛出异常）

        Returns:
            CalibResult，T_result 即手眼变换矩阵（camera → gripper/flange）
        """
        if self.n_samples < min_samples:
            raise ValueError(
                f"样本不足：{self.n_samples} < {min_samples}，请继续采集"
            )

        # 平移约束初值
        X, _ = self._translation_init()

        mask = np.ones(self.n_samples, dtype=bool)
        prev_selection = None
        for _ in range(5):
            T_ref = self._reference_pose(X)
            self._select_options(X, T_ref)
            T_ref = self._reference_pose(X)
            dt, dr = self._consensus_errors(X, T_ref)
            mask = self._compute_inlier_mask(dt, dr)
            if int(mask.sum()) >= min_samples:
                X, T_ref = self._refine_full(X, T_ref, mask)
            selection = [s.selected_option for s in self._samples]
            if selection == prev_selection:
                break
            prev_selection = selection

        # 用最终结果刷新候选解和内点
        T_ref = self._reference_pose(X)
        self._select_options(X, T_ref)
        T_ref = self._reference_pose(X)
        dt, dr = self._consensus_errors(X, T_ref)
        mask = self._compute_inlier_mask(dt, dr)
        if int(mask.sum()) >= min_samples:
            X, T_ref = self._refine_full(X, T_ref, mask)

        self._inlier_mask = mask
        self._selected_options = np.array(
            [s.selected_option for s in self._samples], dtype=np.int64
        )
        return CalibResult(
            T_result=X,
            mode=self._mode.value,
            method="ROBUST",
            n_samples=self.n_samples,
            n_inliers=int(mask.sum()),
            inlier_mask=mask,
            selected_options=self._selected_options,
        )

    def closed_loop_rms(
        self,
        T_cam2flange: np.ndarray,
        mask: Optional[np.ndarray] = None,
    ) -> Tuple[float, float]:
        """同一标记在各姿态下反推到基座系的离散程度，返回 (mm, deg)。"""
        X = np.asarray(T_cam2flange, dtype=np.float64)
        if mask is not None:
            samples = [s for s, keep in zip(self._samples, mask) if keep]
        else:
            samples = self._samples
        if not samples:
            return 0.0, 0.0
        poses = [s.T_gripper2base @ X @ s.T_marker2cam for s in samples]

        t_mean = np.mean([T[:3, 3] for T in poses], axis=0)
        R_mean = _mean_rotation([T[:3, :3] for T in poses])

        e_t = np.array([np.linalg.norm(T[:3, 3] - t_mean) for T in poses])
        e_r = np.array([
            np.arccos(np.clip((np.trace(R_mean.T @ T[:3, :3]) - 1) / 2, -1.0, 1.0))
            for T in poses
        ])
        return (
            float(np.sqrt(np.mean(e_t ** 2)) * 1000.0),
            float(np.degrees(np.sqrt(np.mean(e_r ** 2)))),
        )

    @staticmethod
    def _sample_arrays(samples: Sequence[_Sample]) -> dict:
        n = len(samples)
        max_k = max((len(s.options) for s in samples), default=1)
        Tg = np.stack([s.T_gripper2base for s in samples]) if n else np.zeros((0, 4, 4))
        Tm = np.stack([s.T_marker2cam for s in samples]) if n else np.zeros((0, 4, 4))
        options = np.tile(np.eye(4), (n, max_k, 1, 1))
        option_errors = np.full((n, max_k), np.inf)
        selected = np.zeros(n, dtype=np.int64)
        for i, s in enumerate(samples):
            selected[i] = s.selected_option
            for j, (T, err) in enumerate(zip(s.options, s.option_errors)):
                options[i, j] = T
                option_errors[i, j] = err
        return {
            "T_gripper2base": Tg,
            "T_marker2cam": Tm,
            "T_marker2cam_options": options,
            "T_marker2cam_option_errors": option_errors,
            "selected_options": selected,
        }

    @staticmethod
    def save(
        result: CalibResult,
        path: Union[str, Path],
        meta: dict,
        samples: Optional[Sequence[_Sample]] = None,
    ) -> None:
        """保存手眼变换、相机参数约定和原始样本。"""
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        arrays = {
            "T_result": result.T_result,
            "mode": np.array([result.mode]),
            "name": np.array([meta["name"]]),
            "width": np.array([meta["width"]]),
            "height": np.array([meta["height"]]),
            "fps": np.array([meta["fps"]]),
            "distortion_model": np.array([meta["distortion_model"]]),
        }
        if result.inlier_mask is not None:
            arrays["inlier_mask"] = np.asarray(result.inlier_mask, dtype=bool)
        if result.selected_options is not None:
            arrays["selected_options"] = np.asarray(result.selected_options, dtype=np.int64)
        if samples is not None:
            arrays.update(HandEyeCalibrator._sample_arrays(samples))
        np.savez(str(path), **arrays)

    @staticmethod
    def load(path: Union[str, Path]) -> Tuple[CalibResult, dict]:
        """从 .npz 文件加载标定结果与相机参数约定。"""
        data = np.load(str(path), allow_pickle=False)
        result = CalibResult(
            T_result=data["T_result"],
            mode=str(data["mode"][0]),
        )
        if "inlier_mask" in data.files:
            result.inlier_mask = data["inlier_mask"]
            result.n_inliers = int(np.count_nonzero(result.inlier_mask))
        if "selected_options" in data.files:
            result.selected_options = data["selected_options"]
        if "T_gripper2base" in data.files:
            result.n_samples = int(data["T_gripper2base"].shape[0])
        meta = {
            "name": str(data["name"][0]),
            "width": int(data["width"][0]),
            "height": int(data["height"][0]),
            "fps": int(data["fps"][0]),
            "distortion_model": str(data["distortion_model"][0]),
        }
        return result, meta
