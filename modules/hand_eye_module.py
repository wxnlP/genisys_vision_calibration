import time
from dataclasses import dataclass
from pathlib import Path

import aimrt_py as aimrt
import cv2
import numpy as np
import rerun as rr
import yaml
from genisys_msgs.msg import TaskContext

from algo.hand_eye import CalibMode, HandEyeCalibrator
from algo.transforms import quat_to_mat4, rotation_matrix_to_euler_zyx
from drivers.camera import make_camera
from modules.calib_poses import CALIB_POSES_XYZ
from modules.http_rpc import RpcClient
from modules.task_context_motion import TaskContextMotionClient
from protocols.pb._gen.pose_pb2 import PoseStamped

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

        # rerun（画面显示）：Initialize 里按配置读入
        self._rr_port = None
        self._rr_quality = None
        self._rr_every = None
        self._frame_i = 0

        # 相机 / 标定器
        self._cam = None
        self._cam_fps = 30
        self._camera_name = ""
        self._calib_info = {}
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
        self._cam_fps = cam_cfg["fps"]
        self._camera_name = cam_cfg["type"]
        self._mode = config["mode"]
        if self._mode not in ("normal", "motion_only"):
            raise ValueError(f"Unsupported mode: {self._mode!r}; expected normal or motion_only")

        self.rpc = RpcClient(rpc_url, rpc_timeout_s)
        self.motion = TaskContextMotionClient(
            self.rpc,
            self.logger,
            should_stop=lambda: not self.running,
        )

        # 执行器
        self.work_executor = self.core.GetExecutorManager().GetExecutor(work_executor_name)

        # 话题订阅
        self.sub_flange_pose = self.core.GetChannelHandle().GetSubscriber(sub_flange_pose_topic)
        aimrt.Subscribe(self.sub_flange_pose, PoseStamped, self.flange_pose_callback)

        self.sub_task_context = self.core.GetChannelHandle().GetSubscriber(sub_task_context_topic)
        aimrt.Subscribe(self.sub_task_context, TaskContext, self.motion.on_context)

        if self._mode == "motion_only":
            aimrt.info(self.logger, f"[init] mode=motion_only rpc={rpc_url}")
            return True

        self._cam = make_camera(config)
        self._cam.setup_aruco(
            marker_length_m=aruco_cfg["marker_length_m"],
            dict_id=aruco_cfg["dict_id"],
            target_marker_id=aruco_cfg["target_marker_id"],
        )

        rr_cfg = config["rerun"]
        self._rr_port = int(rr_cfg["grpc_port"])
        self._rr_quality = int(rr_cfg["jpeg_quality"])
        self._rr_every = int(rr_cfg["log_every_n_frames"])

        self._calibrator = HandEyeCalibrator(CalibMode.EYE_IN_HAND)
        self._save_path = Path(__file__).resolve().parent.parent / config["calibration"]["save_path"]

        aimrt.info(
            self.logger,
            f"[init] mode={self._mode} camera={cam_cfg['type']} "
            f"solver=robust "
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

        rr.init("hand_eye_calib", spawn=False)
        rr.serve_grpc(grpc_port=self._rr_port)
        aimrt.info(
            self.logger,
            f"[rerun] serve_grpc port={self._rr_port} jpeg_q={self._rr_quality} "
            f"every={self._rr_every}",
        )

        if not self._wait_feedback():
            return

        try:
            self._cam.open()
            self._cam.warm_up(20)
            self._calib_info = {"name": self._camera_name, **self._cam.calibration_info()}
            aimrt.info(self.logger, "[camera] opened")
            total = len(CALIB_POSES_XYZ)
            for index, pose in enumerate(CALIB_POSES_XYZ, 1):
                if not self.running:
                    return
                label = f"pose {index}/{total}"
                aimrt.info(self.logger, f"[{label}] target_xyz_m_rpy_deg={pose}")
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
                f"[{label}] x={x:.3f} y={y:.3f} z={z:.3f} rpy_deg=({roll:.2f},{pitch:.2f},{yaw:.2f})",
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
            r, p, yy = np.rad2deg(rotation_matrix_to_euler_zyx(T[:3, :3]))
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
        c.add_sample(T_g2b, marker.T_marker2cam, marker.solutions)
        extra = ""
        if len(marker.solutions) > 1:
            errs = ",".join(f"{err:.2f}" for _, err in marker.solutions)
            extra = f" sols={len(marker.solutions)} err=[{errs}]"
        aimrt.info(
            self.logger,
            f"[sample {c.n_samples}] {source} "
            f"marker=({m[0]:+.3f},{m[1]:+.3f},{m[2]:.3f}) "
            f"flange=({t[0]:+.4f},{t[1]:+.4f},{t[2]:+.4f}) "
            f"reproj={marker.reprojection_error:.2f}px{extra}",
        )
        return True

    def _compute_and_save(self, reason: str) -> None:
        c = self._calibrator
        info = self._calib_info
        lines = [
            f"[finish] {reason}",
            f"[camera] {info['name']} {info['width']}x{info['height']}@{info['fps']}, "
            f"distortion {info['distortion_model']}",
        ]

        def block() -> str:
            return "\n---\n" + "\n".join(lines) + "\n---"

        if c.n_samples < MIN_CALIB_SAMPLES:
            lines.append(f"[result] not enough samples: {c.n_samples} < {MIN_CALIB_SAMPLES}")
            aimrt.warn(self.logger, block())
            return

        result = c.calibrate(min_samples=MIN_CALIB_SAMPLES)
        rms_mm, rms_deg = c.closed_loop_rms(result.T_result, result.inlier_mask)
        HandEyeCalibrator.save(result, self._save_path, info, c.samples)
        t = result.T_result[:3, 3]
        lines += [
            f"[samples] {c.n_samples} (inliers {result.n_inliers})",
            f"[residual] rms {rms_mm:.2f} mm / {rms_deg:.3f} deg",
            f"[t_cam2flange] ({t[0]:+.4f}, {t[1]:+.4f}, {t[2]:+.4f})",
            f"[saved] {self._save_path}",
        ]
        if result.n_inliers < c.n_samples:
            lines.append(f"[outliers] {c.n_samples - result.n_inliers} rejected")
        if c.n_samples < 15:
            lines.append("[warn] n<15, accuracy limited")
        aimrt.info(self.logger, block())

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

        self._frame_i += 1
        if self._frame_i % self._rr_every:
            return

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
        rr.log("camera", rr.Image(rgb).compress(jpeg_quality=self._rr_quality))
