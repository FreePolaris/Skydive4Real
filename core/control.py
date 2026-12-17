"""Mode is fixed at startup. Direct commands and supervised proposals share the same guards."""
from __future__ import annotations

import asyncio
from collections import deque
from dataclasses import dataclass
import secrets
import threading
import time

import numpy as np
from scipy.spatial.transform import Rotation

from core.devices import CameraSkew, LIVE_MODES, TURNS, target

CAPTURE_TIMEOUT = .55
ACK_TIMEOUT = .85


def matches_frame(pose, xyz, quat):
    """A wrist spin can make a displayed view stale even at unchanged XYZ."""
    if not np.linalg.norm(pose[:3, 3] * 1000 - xyz) <= 1:
        return False
    q = np.asarray(quat, dtype=float)
    if q.shape != (4,) or not np.isclose(np.linalg.norm(q), 1, rtol=0, atol=1e-6):
        return False
    error = Rotation.from_quat(q).inv() * Rotation.from_matrix(pose[:3, :3])
    return error.magnitude() <= np.deg2rad(.5)


@dataclass
class Action:
    action: str
    step: int
    pose: np.ndarray
    frame: int


@dataclass
class Proposal(Action):
    code: str
    expires: float


class Control:
    def __init__(self, mode, device, log):
        self.mode, self.device, self.log = mode, device, log
        self.owner = None
        self.reply_id = None
        self.seq = 0
        self.recent = deque(maxlen=12)
        self.seen = set()  # Keep command IDs unique for the whole session.
        self.last_ack = self.last_capture = 0
        self.ack_seq = 0
        self.pending = None
        # Only a validated command that has never reached execute() may wait.
        self.waiting = None
        self.wait_until = 0.
        self.sync_since = None
        self.last_skew = 0.
        self.resume_note = ""
        self.running = None
        self.stop_task = None
        self.halted = threading.Event()
        self.paused = threading.Event()
        self.hidden = False
        self.view = 0
        self.visible_since = 0.
        self.first_pair = None
        self.resume_sample = None
        self.result = "等待双路画面"
        self.count = 0  # Telemetry only. Never gates dispatch or resume.
        self.settle = None
        self.settle_after = 0
        self.initialized = mode != "direct"

    @property
    def live(self):
        return self.mode in LIVE_MODES

    def initialize(self, *, stop=lambda: False):
        if self.mode == "direct":
            started = time.monotonic()
            self.log("direct_connect_begin")
            frames = self.device.prepare_direct(stop=stop)
            if stop():
                raise InterruptedError("直控启动已取消")
            self.log("direct_connected", frames=frames,
                     elapsed_ms=round(1000*(time.monotonic()-started), 1))
            self.initialized = True

    def phase(self):
        if self.halted.is_set():
            return "stopped"
        if not self.initialized:
            return "loading"
        if self.paused.is_set():
            return "paused" if self.hidden else "checking"
        if self.running or self.waiting or self.settle is not None:
            return "busy"
        if self.pending:
            return "pending"
        return "ready"

    def record(self, pkt):
        self.seq += 1
        now = time.monotonic()
        age = max(0., time.time() - pkt["captured_at"]) if self.live and "captured_at" in pkt else 0.
        self.last_capture = now - age
        if self.settle is not None:
            if (self.last_capture > self.settle_after
                    and all(n > old for n, old in zip(pkt["frames"], self.settle))):
                self.settle = None
                self.recent.clear()
        self.recent.append((self.seq, self.last_capture, pkt["xyz"], pkt["frames"], pkt.get("tcp_quat")))
        if self.seq == 1 and self.phase() == "ready":
            self.result = "双路画面就绪"
        pkt.update(seq=self.seq, phase=self.phase(), result=self.result, count=self.count,
                   reply=self.reply_id, view=self.view)
        return pkt

    def frame(self, seq):
        now = time.monotonic()
        for number, timestamp, xyz, frames, quat in self.recent:
            if number == seq and now - timestamp <= .65:
                return xyz, frames, quat
        raise ValueError("画面已过期，请等待刷新")

    def acknowledge(self, seq):
        if self.hidden or self.halted.is_set():
            return
        xyz, frames, quat = self.frame(seq)
        if seq <= self.ack_seq:
            raise ValueError("画面回执未更新")
        self.ack_seq = seq
        self.last_ack = time.monotonic()
        if self.paused.is_set() and not self.running:
            captured = next(row[1] for row in self.recent if row[0] == seq)
            if captured <= max(self.visible_since, self.last_skew) or self.last_ack-captured > CAPTURE_TIMEOUT:
                return
            if self.first_pair is None:
                self.first_pair = frames
            elif all(n > old for n, old in zip(frames, self.first_pair)):
                self.resume_sample = (seq, xyz, frames, quat)

    def _cancel_waiting(self, reason):
        if self.waiting:
            self.log("cancelled", frame=self.waiting.frame, reason=reason)
            self.waiting = None
            if self.paused.is_set():
                self.resume_note = f"{reason}，未执行"

    def camera_delay(self, exc, source, *, read_started=None):
        """Drop a bad pair. Leave the last good capture and display clocks untouched."""
        if self.halted.is_set():
            return
        now = time.monotonic()
        if self.sync_since is None:
            self.sync_since = now
        if not self.paused.is_set():
            self.visible_since = now
        self.last_skew = now
        self.paused.set()
        self.first_pair = self.resume_sample = self.settle = None
        self.recent.clear()
        if self.pending:
            self.log("cancelled", frame=self.pending.frame, reason="画面不同步，取消待确认提议")
            self.pending = None
            self.resume_note = "原提议已取消"
        if not self.hidden:
            self.result = ("画面延迟 · 同步后执行本次动作" if self.waiting else
                           "画面延迟 · 正在暂停动作" if self.running else "画面延迟 · 等待双路同步")
        self.log("camera_skew", source=source, seq=self.seq,
                 waiting_frame=self.waiting.frame if self.waiting else None,
                 read_ms=round((now-read_started)*1000, 1) if read_started is not None else None,
                 capture_age_ms=round((now-self.last_capture)*1000, 1) if self.last_capture else None,
                 executing=bool(self.running and not self.waiting), **exc.details)

    def visibility(self, visible, view):
        """Visibility can pause live control. It cannot clear a latched stop."""
        if not self.live or self.halted.is_set():
            return
        if type(view) is not int or type(visible) is not bool or view <= self.view:
            raise ValueError("无效的页面状态")
        if visible != self.hidden:
            raise ValueError("页面状态未改变")
        if not self.paused.is_set() and (self.running or self.pending or self.settle is not None) and self.stale():
            self.halt("切换页面前反馈已过期")
            return
        self.paused.set()
        self.hidden = not visible
        self.view = view
        self.visible_since = time.monotonic()
        self.first_pair = self.resume_sample = None
        self.recent.clear()
        self.reply_id = None
        self._cancel_waiting("页面隐藏")
        if self.pending:
            self.log("cancelled", frame=self.pending.frame, reason="页面隐藏")
            self.pending = None
        self.settle = None
        self.result = "正在复核设备和双路新画面" if visible else "页面已隐藏，暂停控制"
        self.log("visibility_return" if visible else "visibility_pause",
                 view=view, executing=bool(self.running), count=self.count)

    async def check_resume(self):
        if self.phase() != "checking" or not self.resume_sample or self.running:
            return
        view = self.view
        seq, xyz, frames, quat = self.resume_sample
        last_skew = self.last_skew
        try:
            pose = await asyncio.to_thread(self.device.verify_resume)
            if view != self.view or last_skew != self.last_skew or self.halted.is_set() or not self.owner:
                return
            if self.stale() or not matches_frame(pose, xyz, quat):
                raise RuntimeError("画面过期或 TCP 不一致")
        except Exception as exc:
            self.halt("恢复检查失败 · " + str(exc))
            return
        if self.waiting:
            if self._expired():
                self._cancel_waiting("等待同步超时")
            elif not np.allclose(pose, self.waiting.pose, rtol=0, atol=.0005):
                self._cancel_waiting("等待时位姿变化")
        self.first_pair = self.resume_sample = None
        self.paused.clear()
        if self.sync_since is not None:
            self.log("camera_resumed", view=view, seq=seq, frames=frames,
                     elapsed_ms=round((time.monotonic()-self.sync_since)*1000, 1))
            self.sync_since = None
        else:
            self.log("visibility_resumed", view=view, seq=seq, frames=frames, count=self.count)
        if self.waiting:
            self.result = "画面恢复 · 正在复核动作"
            self.running = asyncio.create_task(self._execute(self.waiting))
            return
        # Require the next click to reference an acknowledged, enabled frame.
        self.recent.clear()
        self.result = "复核通过 · " + (self.resume_note or "等待新指令")
        self.resume_note = ""

    def submit(self, cmd):
        if self.phase() != "ready":
            raise ValueError("当前状态不能接收新动作")
        if cmd.id in self.seen:
            raise ValueError("重复动作")
        xyz, frames, quat = self.frame(cmd.frame)
        self.seen.add(cmd.id)
        if not self.live:
            self.result = f"已记录 {cmd.label} · 未下发"
            self.count += 1
            self.log("shadow", command=cmd.model_dump(), xyz=xyz, tcp_quat=quat, frames=frames)
            return
        if not self.owner or self.stale() or cmd.frame != self.ack_seq:
            raise ValueError("需要已显示的最新画面")
        if cmd.action in TURNS and getattr(self.device, "rotation_enabled", False) is not True:
            raise PermissionError("当前设备不支持 Rz 点动")
        pose = self.device.ready(cmd.action)
        if not matches_frame(pose, xyz, quat):
            raise ValueError("画面与当前 TCP 不一致")
        goal = target(pose, cmd.action, cmd.step, self.device.config)
        details = dict(command=cmd.model_dump(), frames=frames, xyz=xyz, tcp_quat=quat,
                       goal_mm=(goal[:3, 3] * 1000).tolist(),
                       goal_quat=Rotation.from_matrix(goal[:3, :3]).as_quat().tolist())
        if self.mode == "direct":
            self.log("direct_command", **details)
            self._dispatch(Action(cmd.action, cmd.step, pose, cmd.frame))
            return
        code = secrets.token_hex(3)
        self.pending = Proposal(cmd.action, cmd.step, pose, cmd.frame, code, time.monotonic()+15)
        self.result = f"{cmd.label} · 等待操作员确认"
        self.log("proposed", **details)
        position = (f"保持 TCP {xyz} mm" if cmd.action in TURNS else
                    f"TCP {xyz} → {(goal[:3, 3]*1000).round(2).tolist()} mm")
        print(f"\n{cmd.label}  {position}"
              f"\n现场确认后 15 秒内输入 RUN {code}，拒绝输入 NO，停止输入 STOP", flush=True)

    def stale(self):
        now = time.monotonic()
        return now - self.last_capture > CAPTURE_TIMEOUT or now - self.last_ack > ACK_TIMEOUT

    def terminal(self, line):
        if not self.live:
            return
        if line in ("STOP", "Q", ""):
            self.halt("操作员停止")
            return
        if line == "NO" and isinstance(self.waiting, Proposal):
            self._cancel_waiting("操作员取消")
            self.result = "已取消 · 未执行"
            return
        p = self.pending
        if not p or self.halted.is_set():
            return
        if line == "NO" or time.monotonic() >= p.expires:
            self.pending = None
            self.result = "已拒绝或超时 · 未执行"
            self.log("cancelled", frame=p.frame)
            return
        if line != "RUN " + p.code:
            return
        if self.stale() or not self.owner:
            self.halt("反馈过期")
            return
        self.pending = None
        self.log("approved", frame=p.frame, action=p.action, step=p.step)
        self._dispatch(p)

    def _dispatch(self, p: Action):
        self.waiting = p
        self.wait_until = time.monotonic() + ACK_TIMEOUT
        self.result = "检查最新反馈"
        self.running = asyncio.create_task(self._execute(p))

    def _expired(self):
        return (time.monotonic() >= self.wait_until or
                (isinstance(self.waiting, Proposal) and time.monotonic() >= self.waiting.expires))

    async def _execute(self, p):
        paused_during_action = False

        def cancelled():
            nonlocal paused_during_action
            if self.halted.is_set():
                return True
            if self.paused.is_set():
                paused_during_action = True
                return True
            return self.stale()

        try:
            if self.halted.is_set() or self.paused.is_set():
                return
            if self.stale() or not self.owner:
                self.halt("执行前反馈过期")
                return
            try:
                await asyncio.to_thread(self.device.check_feedback)
            except CameraSkew as exc:
                if self.waiting is p:
                    self.camera_delay(exc, "before_action")
                return
            if self.halted.is_set() or self.paused.is_set() or self.waiting is not p:
                return
            if self.stale() or not self.owner:
                self.halt("执行前反馈过期")
                return
            if self._expired():
                self._cancel_waiting("等待反馈超时")
                self.result = "反馈等待超时 · 未执行"
                return
            # No retries beyond this point, even if the driver reports an interruption.
            self.waiting = None
            self.count += 1
            self.result = "执行中"
            try:
                outcome = await asyncio.to_thread(self.device.execute, p.action, p.step, p.pose, cancelled)
            except InterruptedError:
                if not paused_during_action or self.halted.is_set():
                    raise
                await asyncio.to_thread(self.device.finish_pause, p.action)
                reason = "画面不同步" if self.sync_since is not None else "页面隐藏"
                self.log("action_interrupted", frame=p.frame, action=p.action, reason=reason)
                self.resume_note = "动作已中断，未重发"
                if not self.hidden and not self.halted.is_set():
                    self.result = "动作已中断 · 等待复核，不自动重发"
                return
            self.log("driver_result", frame=p.frame, outcome=outcome)
            reason = outcome["stop_reason"]
            if reason not in ("reached", "closure_settled"):
                self.halt("未到位 · " + reason)
            elif not self.halted.is_set() and not self.paused.is_set():
                self.settle = self.recent[-1][3]
                self.settle_after = time.monotonic()
                self.result = "夹爪停止 · 需观察抓取结果" if reason == "closure_settled" else "动作到位"
                if p.action in TURNS:
                    self.result = (f"Rz 实际转动 {outcome['turn_deg']:+.1f}° · "
                                   f"TCP 偏移 {outcome['tcp_drift_mm']:.2f} mm")
        except Exception as exc:
            self.log("driver_error", frame=p.frame, error=str(exc))
            self.halt(str(exc))
        finally:
            self.running = None
            if self.paused.is_set() and not self.halted.is_set():
                self.visible_since = time.monotonic()

    def halt(self, reason):
        if self.halted.is_set():
            return
        self.halted.set()
        self.pending = None
        self._cancel_waiting(reason)
        self.result = "已锁定 · " + reason
        if self.live:
            self.stop_task = asyncio.create_task(self._stop())
        now = time.monotonic()
        self.log("stop_requested", reason=reason, seq=self.seq, ack_seq=self.ack_seq,
                 capture_age_ms=round((now-self.last_capture)*1000,1) if self.last_capture else None,
                 ack_age_ms=round((now-self.last_ack)*1000,1) if self.last_ack else None)

    async def _stop(self):
        try:
            await asyncio.to_thread(self.device.stop)
            self.log("arm_stop_returned")
        except Exception as exc:
            self.result = "未确认机械臂停止 · " + str(exc)
            self.log("arm_stop_failed", error=str(exc))

    async def monitor(self):
        while True:
            if self.pending and time.monotonic() >= self.pending.expires:
                self.terminal("NO")
            if self.waiting and self._expired():
                self._cancel_waiting("等待反馈超时")
                self.result = "反馈等待超时 · 未执行"
            if self.paused.is_set() and not self.halted.is_set():
                # Hidden tabs intentionally send no display acknowledgements.
                last = self.last_capture or self.sync_since
                if last is not None and time.monotonic()-last > CAPTURE_TIMEOUT:
                    self.halt("双路画面持续不同步，采集反馈超时" if self.sync_since is not None
                              else "暂停期间采集反馈超时")
                elif not self.hidden and not self.running and time.monotonic()-self.visible_since > 3:
                    self.halt("恢复检查超时")
            elif self.live and (self.running or self.pending or self.settle is not None) and self.stale():
                which = "采集反馈" if time.monotonic()-self.last_capture > CAPTURE_TIMEOUT else "浏览器画面回执"
                self.halt(which + "超时")
            await asyncio.sleep(.05)

    def disconnect(self):
        self.owner = None
        self.recent.clear()
        if self.live:
            self.halt("控制页面断开")
        else:
            self.halted.clear()
            self.reply_id = None
            self.seen.clear()
            self.count = self.last_ack = self.ack_seq = 0
            self.result = "双路画面就绪"
