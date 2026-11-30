from dataclasses import dataclass
from typing import Optional

import requests

from algo.transforms import rpy_to_quat


@dataclass(frozen=True)
class MoveResult:
    """运动 RPC 的受理结果（不是完成结果）。"""

    accepted: bool
    task_id: int = 0
    duration_ms: float = 0.0
    code: int = -1
    msg: str = ""

    @property
    def ok(self) -> bool:
        return self.accepted


class RpcClient:
    """AimRT http+json RPC 客户端（MoveJ / MoveJPose / Record）。"""

    SERVICE_MOVE = "genisys_msgs/srv"
    SERVICE_RECORD = "aimrt.protocols.record_playback_plugin.RecordPlaybackService"

    def __init__(self, base_url: str, timeout: float):
        self.base_url = base_url.rstrip("/")
        self.timeout = timeout

    def _post(self, service: str, method: str, payload: dict) -> Optional[dict]:
        url = f"{self.base_url}/rpc/{service}/{method}"
        try:
            resp = requests.post(url, json=payload, timeout=self.timeout)
            resp.raise_for_status()
            return resp.json()
        except Exception as e:
            print(f"[RpcClient] {method} request error: {e}")
            return None

    def _post_ok(self, service: str, method: str, payload: dict) -> bool:
        result = self._post(service, method, payload)
        if result is None:
            return False
        status = result.get("error") or result.get("common_rsp") or result
        if int(status.get("code", -1)) == 0:
            return True
        print(f"[RpcClient] {method} failed: {result}")
        return False

    def _move(self, method: str, payload: dict) -> MoveResult:
        result = self._post(self.SERVICE_MOVE, method, payload)
        if result is None:
            return MoveResult(False, msg="http request failed")

        err = result.get("error") or {}
        task = result.get("result") or {}
        code = int(err.get("code", -1))
        msg = str(err.get("msg", "") or "")
        if code != 0:
            print(f"[RpcClient] {method} failed: {result}")
            return MoveResult(False, code=code, msg=msg)

        return MoveResult(
            accepted=True,
            task_id=int(task.get("task_id", 0)),
            duration_ms=float(task.get("duration_ms", 0.0)),
            code=code,
            msg=msg,
        )

    def movej(self, q: list, v: float, a: float) -> MoveResult:
        """MoveJ 到关节角 q（弧度）。受理即返回，不等动作完成。"""
        return self._move(
            "MoveJ",
            {"position": {"position": [float(x) for x in q]},
             "v": float(v), "a": float(a)})

    def movej_pose(self, x: float, y: float, z: float,
                   roll: float, pitch: float, yaw: float,
                   v: float = 0.8, a: float = 0.4) -> MoveResult:
        """MoveJPose 到指定位姿。受理即返回，不等动作完成。

        rpy 为 intrinsic ZYX 欧拉角，单位弧度；目标位姿是 TCP 位姿。
        v/a 是关节空间的速度与加速度，单位 rad/s 与 rad/s²。
        """
        w, qx, qy, qz = rpy_to_quat(roll, pitch, yaw)
        return self._move(
            "MoveJPose",
            {
                "pose": {"position": {"x": float(x), "y": float(y), "z": float(z)},
                         "orientation": {"x": qx, "y": qy, "z": qz, "w": w}},
                "v": float(v),
                "a": float(a)
            })

    # ---------------- record 插件 ----------------

    def start_record(self, action_name: str) -> bool:
        return self._post_ok(
            self.SERVICE_RECORD, "StartRecord",
            {"action_name": action_name,
             "preparation_duration_s": 0, "record_duration_s": 0})

    def stop_record(self, action_name: str) -> bool:
        return self._post_ok(
            self.SERVICE_RECORD, "StopRecord",
            {"action_name": action_name})
