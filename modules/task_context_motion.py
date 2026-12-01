from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from math import radians

import aimrt_py as aimrt


@dataclass(frozen=True)
class MoveOutcome:
    ok: bool
    task_id: int = 0
    duration_ms: float = 0.0
    reason: str = ""

    def __bool__(self) -> bool:
        return self.ok


TERMINAL_STATES = {1: "SAMPLE_ERROR", 2: "TOLER_ERROR", 3: "FINISHED"}
MAX_RETRIES = 3


class TaskContextMotionClient:
    def __init__(self, rpc, logger, should_stop):
        self.rpc = rpc
        self.logger = logger
        self.should_stop = should_stop
        self._cond = threading.Condition()
        self._finished = {}

    def on_context(self, msg):
        if msg.state in TERMINAL_STATES:
            with self._cond:
                self._finished[msg.id] = (msg.state, msg.code)
                self._cond.notify_all()

    def move_to_pose(self, x, y, z, roll, pitch, yaw, label="move", v=0.8, a=0.4) -> MoveOutcome:
        # Pose table RPY is in degrees; RPC expects radians.
        roll, pitch, yaw = map(radians, (roll, pitch, yaw))
        for attempt in range(MAX_RETRIES + 1):
            if self.should_stop():
                return MoveOutcome(False, reason="stopped")
            result = self.rpc.movej_pose(x, y, z, roll, pitch, yaw, v=v, a=a)
            if result.accepted:
                break
            reason = result.msg or "rejected"
            aimrt.warn(self.logger, f"[{label}] MoveJPose {attempt + 1}/{MAX_RETRIES + 1}: {reason}")
            if attempt == MAX_RETRIES:
                return MoveOutcome(False, reason=reason)
            time.sleep(0.5)

        task_id = result.task_id
        if task_id <= 0:
            return MoveOutcome(False, reason="missing task_id")
        aimrt.info(self.logger, f"[{label}] MoveJPose accepted task={task_id}")
        deadline = time.monotonic() + max(5.0, result.duration_ms / 1000 + 3.0)
        with self._cond:
            while not self.should_stop():
                if task_id in self._finished:
                    state, code = self._finished.pop(task_id)
                    reason = "" if state == 3 else f"{TERMINAL_STATES[state]} code={code}"
                    return MoveOutcome(state == 3, task_id, result.duration_ms, reason)
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return MoveOutcome(False, task_id, result.duration_ms, "task_context timeout")
                self._cond.wait(min(remaining, 0.5))
        return MoveOutcome(False, task_id, result.duration_ms, "stopped")
