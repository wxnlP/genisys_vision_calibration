from dataclasses import dataclass

import numpy as np
import time
from pathlib import Path

import aimrt_py as aimrt
import cv2
import rerun as rr
import yaml

from modules.http_rpc import RpcClient
from modules.task_context_motion import TaskContextMotionClient
from algo.hand_eye import CalibMode, HandEyeCalibrator
from algo.transforms import quat_to_mat4, rotation_matrix_to_euler_zyx
from drivers.camera import make_camera

from protocols.pb._gen.pose_pb2 import PoseStamped
from genisys_msgs.msg import TaskContext


# ==========================================================
# 预设标定位姿（笛卡尔，米 / 弧度）：(x, y, z, roll, pitch, yaw)
# 姿态为 intrinsic ZYX 欧拉角；pitch > 0 表示末端朝下对着桌上的 ArUco。
# ==========================================================
CALIB_POSES_XYZ = [
    # Center region, large pitch, yaw sweep.
    (0.28, -0.16, 0.26, -0.30, 0.80, -0.90),
    (0.28, -0.08, 0.26, 0.30, 0.80, -0.45),
    (0.28, 0.00, 0.26, -0.30, 0.80, 0.00),
    (0.28, 0.08, 0.26, 0.30, 0.80, 0.45),
    (0.28, 0.16, 0.26, -0.30, 0.80, 0.90),
    # Center region, medium pitch.
    (0.27, -0.16, 0.31, 0.30, 0.55, -0.90),
    (0.27, -0.08, 0.31, -0.30, 0.55, -0.45),
    (0.27, 0.00, 0.31, 0.30, 0.55, 0.00),
    (0.27, 0.08, 0.31, -0.30, 0.55, 0.45),
    (0.27, 0.16, 0.31, 0.30, 0.55, 0.90),
    # Center region, small pitch.
    (0.26, -0.14, 0.34, -0.40, 0.35, -0.80),
    (0.26, 0.00, 0.34, 0.40, 0.35, 0.00),
    (0.26, 0.14, 0.34, -0.40, 0.35, 0.80),
    # Forward region, yaw +/- 1 rad.
    (0.37, 0.00, 0.27, 0.00, 0.65, 0.00),
    (0.37, 0.00, 0.27, 0.00, 0.65, 1.00),
    (0.37, 0.00, 0.27, 0.00, 0.65, -1.00),
    (0.37, 0.08, 0.27, 0.50, 0.65, 0.50),
    (0.37, -0.08, 0.27, -0.50, 0.65, -0.50),
    # Lateral poses with larger x.
    (0.33, 0.18, 0.27, 0.50, 0.50, 0.55),
    (0.33, -0.18, 0.27, -0.50, 0.50, -0.55),
    # Lateral poses with larger y.
    (0.20, 0.22, 0.28, 0.60, 0.40, 0.70),
    (0.20, -0.22, 0.28, -0.60, 0.40, -0.70),
    # Diagonal forward-y poses with large roll.
    (0.24, -0.20, 0.31, 0.70, 0.45, -1.00),
    (0.24, 0.20, 0.31, -0.70, 0.45, 1.00),
    (0.25, -0.15, 0.29, -0.60, 0.62, -0.50),
    (0.25, 0.15, 0.29, 0.60, 0.62, 0.50),
    # High poses.
    (0.21, -0.09, 0.40, -0.40, 0.25, -0.60),
    (0.21, 0.00, 0.40, 0.40, 0.25, 0.00),
    (0.21, 0.09, 0.40, -0.40, 0.25, 0.60),
    (0.20, -0.09, 0.40, 0.40, 0.28, -0.60),
    (0.20, 0.09, 0.40, -0.40, 0.28, 0.60),
    # Low poses.
    (0.30, -0.10, 0.24, 0.40, 0.70, -0.70),
    (0.30, 0.00, 0.24, 0.00, 0.75, 0.00),
    (0.30, 0.10, 0.24, -0.40, 0.70, 0.70),
    # Roll extremes.
    (0.26, 0.12, 0.30, 0.80, 0.50, 0.30),
    (0.26, -0.12, 0.30, -0.80, 0.50, -0.30),
    # Large roll and yaw combinations for rotation diversity.
    (0.29, -0.10, 0.28, 0.90, 0.60, -0.40),
    (0.29, 0.10, 0.28, -0.90, 0.60, 0.40),
    (0.28, -0.18, 0.30, 0.85, 0.55, -0.80),
    (0.28, 0.18, 0.30, -0.85, 0.55, 0.80),
    # Forward reach with different roll/yaw combinations.
    (0.35, -0.12, 0.30, 0.60, 0.58, -0.70),
    (0.35, 0.12, 0.30, -0.60, 0.58, 0.70),
    (0.34, -0.06, 0.28, 0.40, 0.72, 0.80),
    (0.34, 0.06, 0.28, -0.40, 0.72, -0.80),
    # High poses with large roll.
    (0.22, -0.14, 0.38, 0.75, 0.32, -0.70),
    (0.22, 0.14, 0.38, -0.75, 0.32, 0.70),
    # Lateral poses with large pitch and opposite yaw.
    (0.31, 0.20, 0.27, 0.30, 0.68, 0.95),
    (0.31, -0.20, 0.27, -0.30, 0.68, -0.95),
    # Mid-range poses covering roll, pitch, and yaw.
    (0.30, 0.05, 0.32, 0.75, 0.42, 0.65),
    (0.30, -0.05, 0.32, -0.75, 0.42, -0.65),
]

MIN_CALIB_SAMPLES = 5
AUTO_MARKER_TIMEOUT_S = 2.5
AUTO_MARKER_STABLE_FRAMES = 4
FRAME_FLUSH_AFTER_MOVE = 5
MAX_FRAME_FLUSH = 15
FEEDBACK_STALE_S = 0.5
FEEDBACK_WAIT_S = 5.0


@dataclass(frozen=True)
class FlangeFeedback:
    pose: np.ndarray
    received_at: float


class HandEyeModule(aimrt.ModuleBase):
    def __init__(self):
        super().__init__()
        # AimRT 对象
        self.core = aimrt.CoreRef()
        self.logger = aimrt.LoggerRef()
        self.work_executor = aimrt.ExecutorRef()
        self.sub_flange_pose = aimrt.SubscriberRef()
        self.sub_task_context = aimrt.SubscriberRef()

        # 控制接口
        self.rpc = None
        self.motion = None

        # 最新法兰位姿（4x4，base 系）
        self._flange_feedback: FlangeFeedback | None = None

        self.running = False

        # 运行模式：normal / motion_only
        self._mode = "normal"

        # 相机 / 标定器
        self._cam = None
        self._cam_fps = 30
        self._calibrator = None
        self._save_path = None

    # ---------- AimRT 生命周期 ----------

    def Info(self) -> aimrt.ModuleInfo:
        info = aimrt.ModuleInfo()
        info.name = "HandEyeModule"
        return info

    def Initialize(self, core: aimrt.CoreRef) -> bool:
        self.core = core
        self.logger = self.core.GetLogger()

        file_path = self.core.GetConfigurator().GetConfigFilePath()
        with open(file_path, "r") as f:
            config = yaml.safe_load(f)
        work_executor_name = config["work_executor"]
        rpc_url = config["rpc_url"]
        rpc_timeout_s = config["rpc_timeout_s"]
        sub_flange_pose_topic = config["sub_flange_pose_topic"]
        sub_task_context_topic = config["sub_task_context_topic"]
        cam_cfg = config["camera"]
        aruco_cfg = config["calibration"]["aruco"]
        he_method = config["calibration"]["hand_eye_method"]
        self._cam_fps = cam_cfg["fps"]
        self._mode = config["mode"]
        if self._mode not in ("normal", "motion_only"):
            raise ValueError(f"Unsupported mode: {self._mode!r}; expected normal or motion_only")

        # 执行器
        self.work_executor = self.core.GetExecutorManager().GetExecutor(work_executor_name)

        # 话题订阅
        self.sub_flange_pose = self.core.GetChannelHandle().GetSubscriber(sub_flange_pose_topic)
        aimrt.Subscribe(self.sub_flange_pose, PoseStamped, self.flange_pose_callback)

        self.sub_task_context = self.core.GetChannelHandle().GetSubscriber(sub_task_context_topic)
        aimrt.Subscribe(self.sub_task_context, TaskContext, self.motion.on_context)

        self.rpc = RpcClient(rpc_url, rpc_timeout_s)
        self.motion = TaskContextMotionClient(
            self.rpc,
            self.logger,
            should_stop=lambda: not self.running,
        )

        if self._mode == "motion_only":
            aimrt.info(self.logger, f"[init] mode=motion_only rpc={rpc_url}")
            return True

        self._cam = make_camera(config)
        self._cam.setup_aruco(
            marker_length_m=aruco_cfg["marker_length_m"],
            dict_id=aruco_cfg["dict_id"],
            target_marker_id=aruco_cfg["target_marker_id"],
        )

        self._calibrator = HandEyeCalibrator(CalibMode.EYE_IN_HAND, method=he_method)
        self._save_path = Path(__file__).resolve().parent.parent / config["calibration"]["save_path"]

        aimrt.info(
            self.logger,
            f"[init] mode={self._mode} camera={cam_cfg['type']} solver={he_method} "
            f"aruco={aruco_cfg['marker_length_m'] * 100:.1f}cm "
            f"poses={len(CALIB_POSES_XYZ)} rpc={rpc_url} "
            f"flange_pose={sub_flange_pose_topic} "
            f"task_context={sub_task_context_topic}",
        )
        return True

    def Start(self) -> bool:
        self.running = True
        self.work_executor.Execute(self._calib_loop)
        return True

    def Shutdown(self):
        self.running = False
        aimrt.info(self.logger, "HandEyeModule stop requested.")

    # ---------- 位姿订阅 ----------

    def flange_pose_callback(self, msg):
        """当前法兰位姿：标定用的 T_gripper2base。"""
        if not self.running:
            return
        p, q = msg.pose.position, msg.pose.orientation
        T = quat_to_mat4(p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        self._flange_feedback = FlangeFeedback(T, time.monotonic())

    def _wait_feedback(self, timeout_s: float = FEEDBACK_WAIT_S) -> bool:
        """等 flange_pose 首帧，避免无反馈时每个点位都要等一次超时。"""
        deadline = time.monotonic() + timeout_s
        while self.running and time.monotonic() < deadline:
            if self._flange_feedback is not None:
                return True
            time.sleep(0.05)

        aimrt.error(
            self.logger,
            f"[feedback] no flange_pose within {timeout_s:.1f}s; "
            f"check genisys is running and the topic name in cfg",
        )
        return False

    # ---------- 标定主循环 ----------

    def _calib_loop(self):
        # motion_only：不开相机、不等标记、不采样
        if self._mode == "motion_only":
            self._motion_loop()
            return

        rr.init("hand_eye_calib")
        rr.serve_grpc()

        if not self._wait_feedback():
            return

        try:
            self._cam.open()
            self._cam.warm_up(20)
            aimrt.info(self.logger, "[camera] opened")
            total = len(CALIB_POSES_XYZ)
            for index, pose in enumerate(CALIB_POSES_XYZ, 1):
                if not self.running:
                    return
                label = f"pose {index}/{total}"
                aimrt.info(self.logger, f"[{label}] target={pose}")
                out = self.motion.move_to_pose(*pose, label=label)
                if not out.ok:
                    aimrt.warn(self.logger, f"[{label}] move failed, skip: {out.reason}")
                    continue
                self._sample_at_pose(label, out.duration_ms)
        finally:
            self._cam.close()

        if self.running:
            self._compute_and_save("auto traversal completed")

    def _motion_loop(self):
        """motion_only：只走完预设点位，不开相机、不等标记、不采样。"""
        total = len(CALIB_POSES_XYZ)
        ok = skip = 0
        for idx, (x, y, z, roll, pitch, yaw) in enumerate(CALIB_POSES_XYZ):
            if not self.running:
                break
            label = f"pose {idx + 1}/{total}"
            aimrt.info(
                self.logger,
                f"[{label}] x={x:.3f} y={y:.3f} z={z:.3f} rpy=({roll:.2f},{pitch:.2f},{yaw:.2f})",
            )
            out = self.motion.move_to_pose(x, y, z, roll, pitch, yaw, label=label)
            if not out.ok:
                aimrt.warn(self.logger, f"[{label}] move failed, skip: {out.reason}")
                skip += 1
                continue
            ok += 1
            feedback = self._flange_feedback
            if feedback is None:
                aimrt.warn(self.logger, f"[{label}] no flange_pose feedback")
                continue
            T = feedback.pose
            t = T[:3, 3]
            r, p, yy = rotation_matrix_to_euler_zyx(T[:3, :3])
            aimrt.info(
                self.logger,
                f"[{label}] reached flange x={t[0]:+.4f} y={t[1]:+.4f} z={t[2]:+.4f} "
                f"rpy=({r:+.3f},{p:+.3f},{yy:+.3f}) task={out.task_id}",
            )
        aimrt.info(self.logger, f"[motion] done ok={ok} skip={skip} total={total}")

    def _sample_at_pose(self, label, duration_ms):
        deadline = time.monotonic() + AUTO_MARKER_TIMEOUT_S
        # 到位后丢弃运动期间积压的旧帧；丢帧时间计入本点超时。
        flush_count = min(
            int(duration_ms / 1000 * self._cam_fps) + FRAME_FLUSH_AFTER_MOVE,
            MAX_FRAME_FLUSH,
        )
        for _ in range(flush_count):
            if not self.running:
                return
            self._cam.get_frame()

        consecutive = 0
        while self.running and time.monotonic() < deadline:
            bgr, _ = self._cam.get_frame()
            if bgr is None:
                continue
            marker, vis = self._cam.detect_and_draw_aruco(bgr)
            consecutive = consecutive + 1 if marker is not None else 0
            ready = consecutive >= AUTO_MARKER_STABLE_FRAMES
            if ready:
                self._capture_sample(marker, label)
            remain = max(0.0, deadline - time.monotonic())
            self._log_frame(
                vis,
                marker,
                f"{label} marker {consecutive}/{AUTO_MARKER_STABLE_FRAMES} wait {remain:.1f}s",
            )
            if ready:
                return
        if self.running:
            aimrt.warn(self.logger, f"[{label}] marker timeout, skip")

    # ---------- 采样与求解 ----------

    def _capture_sample(self, marker, source: str) -> bool:
        feedback = self._flange_feedback
        if feedback is None:
            aimrt.warn(self.logger, f"[{source}] no flange pose yet, sample dropped")
            return False
        T_g2b = feedback.pose
        if time.monotonic() - feedback.received_at > FEEDBACK_STALE_S:
            aimrt.warn(self.logger, f"[{source}] flange pose is stale, sample dropped")
            return False

        c = self._calibrator
        m = marker.T_marker2cam[:3, 3]
        t = T_g2b[:3, 3]
        c.add_sample(T_g2b, marker.T_marker2cam)
        aimrt.info(
            self.logger,
            f"[sample {c.n_samples}] {source} "
            f"marker=({m[0]:+.3f},{m[1]:+.3f},{m[2]:.3f}) "
            f"flange=({t[0]:+.4f},{t[1]:+.4f},{t[2]:+.4f})",
        )
        return True

    def _compute_and_save(self, reason: str) -> None:
        c = self._calibrator
        aimrt.info(self.logger, f"[finish] {reason}")
        if c.n_samples < MIN_CALIB_SAMPLES:
            aimrt.warn(self.logger, f"[result] not enough samples: {c.n_samples} < {MIN_CALIB_SAMPLES}")
            return

        result = c.calibrate(min_samples=MIN_CALIB_SAMPLES)
        HandEyeCalibrator.save(result, self._save_path)
        t = result.T_result[:3, 3]
        aimrt.info(self.logger, f"[result] n={c.n_samples} t_cam2flange="
                   f"({t[0]:+.4f},{t[1]:+.4f},{t[2]:+.4f}) saved to {self._save_path}")
        if c.n_samples < 15:
            aimrt.warn(self.logger, "[result] n<15, accuracy limited")

    # ---------- OSD ----------

    def _log_frame(self, vis, marker, status):
        """叠加标定状态并推送到 Rerun。"""

        def osd(text, y, color=(220, 220, 220)):
            cv2.putText(
                vis,
                text,
                (10, y),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                color,
                1,
                cv2.LINE_AA,
            )

        n = self._calibrator.n_samples
        if marker is not None:
            osd(
                f"[ID={marker.id}] z={marker.T_marker2cam[2, 3]:.3f}m  samples:{n}",
                28,
                (80, 220, 80),
            )
        else:
            osd(f"No marker  samples:{n}", 28, (80, 80, 220))

        osd(f"AUTO: {status}", 50, (180, 180, 60))

        filled = min(n, 15) * (400 // 15)
        cv2.rectangle(vis, (10, 110), (10 + filled, 122), (0, 200, 100), -1)
        cv2.rectangle(vis, (10, 110), (410, 122), (160, 160, 160), 1)
        cv2.putText(
            vis,
            f"{n}/15",
            (10, 137),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (200, 200, 200),
            1,
        )

        feedback = self._flange_feedback
        if feedback is not None:
            T = feedback.pose
            t = T[:3, 3]
            r, p, y = rotation_matrix_to_euler_zyx(T[:3, :3])
            osd(
                f"FLANGE x={t[0]:+.3f} y={t[1]:+.3f} z={t[2]:+.3f} "
                f"rpy=[{r:+.2f} {p:+.2f} {y:+.2f}]",
                72,
            )

        rgb = cv2.cvtColor(vis, cv2.COLOR_BGR2RGB)
        rr.log("camera", rr.Image(rgb).compress())
