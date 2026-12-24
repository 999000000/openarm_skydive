"""50 Hz TCP 伺服。每拍在上一安全解附近求带关节边界的微分 IK。"""

import threading
import time
import daqp
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation
from .motion import J, SIDES

DT = 0.02
UP = np.array([0.0, 0.0, 1.0])
LINEAR = {
    axis + sign: np.eye(3)[i] * v
    for i, axis in enumerate("xyz")
    for sign, v in (("+", 1), ("-", -1))
}
PITCH = {"pitchDown", "pitchUp"}
# 两臂镜像安装，按观察位固定方向，越过竖直位也能原路反转。
J7_DOWN = {"right": -1, "left": 1}
ROTARY = {"yawL": 1, "yawR": -1, "pitchDown": 1, "pitchUp": -1}


class Servo:
    def __init__(self, motion, q, side, offset):
        self.m = motion
        self.q = q.copy()
        self.side = side
        self.j = J[side]
        self.offset = np.asarray(offset) * 0.001
        p, self.r = motion.pose(q, side)
        self.tcp = p + self.r @ self.offset
        self.axis = np.cross(UP, self.r[:, 2])
        if np.linalg.norm(self.axis) < 1e-5:
            self.axis = self.r[:, 1].copy()
        self.axis /= np.linalg.norm(self.axis)
        i = SIDES.index(side) * 7
        self.cols = motion.m.jnt_dofadr[motion.idx[i : i + 7]]
        self.bounds = motion.soft[i : i + 7]
        self.body = motion.m.body(f"openarm_{side}_hand_tcp").id
        self.jac = np.zeros((6, motion.m.nv))

    def advance(self, action, dist, live):
        m = self.m
        q = live.copy()
        q[self.j] = self.q[self.j]
        if action in PITCH:
            wrist = self.j.stop - 1
            q[wrist] += J7_DOWN[self.side] * ROTARY[action] * dist
            m.check(q)
            # 同时检查实测姿态下的腕部运动，避免其余轴跟踪偏差掩盖碰撞。
            measured = live.copy()
            measured[wrist] = q[wrist]
            m.check(measured)
            self.q = q
            return q[self.j].copy()
        p, r = m.pose(q, self.side)
        tcp = p + r @ self.offset
        origin = m.d.site("arm_origin")
        base = origin.xmat.reshape(3, 3)
        mj.mj_jac(
            m.m, m.d, self.jac[:3], self.jac[3:], origin.xpos + base @ tcp, self.body
        )
        jp = base.T @ self.jac[:3, self.cols]
        jr = base.T @ self.jac[3:, self.cols]
        k = self.axis
        xyz = action in LINEAR
        if xyz:
            self.tcp += LINEAR[action] * dist
        else:
            axis = UP
            # 旋转接近奇异位时先按关节速度预算缩小角步，避免 TCP 漂移。
            twist = np.r_[np.zeros(3), axis * ROTARY[action] * dist]
            joint_step = np.linalg.lstsq(np.vstack((jp, jr)), twist, rcond=1e-6)[0]
            scale = min(1.0, 0.56 * DT / max(1e-9, np.max(abs(joint_step))))
            if scale < 0.05:
                raise ValueError("IK 接近奇异位，已停止")
            self.r = Rotation.from_rotvec(twist[3:] * scale).as_matrix() @ self.r
        dr = Rotation.from_matrix(self.r @ r.T).as_rotvec()
        lo, hi = self.bounds.T - q[self.j]
        if xyz:
            # 横轴方向柔顺，另两轴维持初始朝向；接近 J4/J7 限位时进一步释放俯仰。
            clearance = min(-lo[3], hi[3], -lo[6], hi[6])
            pitch = 0.03 * np.clip(clearance / 0.3, 0.12, 1.0)
            if action == "z-":
                pitch *= 0.55
                dr += k * min(dist * 5.0, max(0.0, np.arccos(np.clip(-r[2, 2], -1, 1))))
            w = 0.18 * np.eye(3) + (pitch - 0.18) * np.outer(k, k)
        else:
            w = 0.12 * np.eye(3)
        a = np.vstack((jp, w @ jr))
        b = np.r_[self.tcp - tcp, w @ dr]
        # 关节速度不超过 CAN 线程的 0.65 rad/s，留出调度余量。
        limit = 0.60 * DT
        lower = np.maximum(lo + 1e-7, -limit)
        upper = np.minimum(hi - 1e-7, limit)
        if np.any(lower > upper):
            raise ValueError("关节超出软限位")
        dq, _, ok, _ = daqp.solve(
            a.T @ a + np.eye(7) * 0.000015, -a.T @ b, np.eye(7), upper, lower
        )
        if ok <= 0:
            raise ValueError("IK 无解 · 关节限位")
        q[self.j] += dq
        m.check(q)
        pp, rr = m.pose(q, self.side)
        err = np.linalg.norm(pp + rr @ self.offset - self.tcp)
        residual = Rotation.from_matrix(rr @ self.r.T).as_rotvec()
        if xyz:
            self.r = Rotation.from_rotvec(k * (residual @ k)).as_matrix() @ self.r
            residual -= k * (residual @ k)
        if err > (0.0015 if xyz else 0.0006) or np.linalg.norm(residual) > 0.012:
            gaps = np.minimum(hi - dq, dq - lo)
            if gaps.min() < 0.003:
                raise ValueError(f"J{gaps.argmin() + 1} 软限位 · 已停止")
            raise ValueError(
                f"IK 跟踪超差 · {err * 1000:.2f} mm / {np.degrees(np.linalg.norm(residual)):.2f}°"
            )
        self.q = q
        return q[self.j].copy()


def ramp(action, speed, maximum, brake):
    linear = action in LINEAR
    cap = maximum * 0.001 if linear else np.deg2rad(15.0)
    if brake:
        return max(0.0, speed - cap * DT / 0.15)
    return min(cap, speed + DT * (0.04 if linear else cap / 0.4))


class Jog:
    def __init__(self, robot):
        self.robot = robot
        self.lock = threading.Lock()
        self.wake = threading.Event()
        self.idle = threading.Event()
        self.idle.set()
        self.shutdown = threading.Event()
        self.thread = None
        self.wanted = self.active = self.error = None
        self.speed = 0.0
        self.servo = None
        self.deadline = 0.0

    def start(self):
        self.shutdown.clear()
        self.thread = threading.Thread(target=self.run, daemon=True, name="TCP-50Hz")
        self.thread.start()

    def close(self):
        self.shutdown.set()
        self.wake.set()
        if self.thread:
            self.thread.join(1)

    def status(self):
        with self.lock:
            return dict(
                action=self.active or self.wanted,
                requested=self.wanted,
                speed=self.speed,
                error=self.error,
            )

    def ready(self, arms):
        if self.robot.fault.is_set() or not all(
            a["online"] and a["control_enabled"] and not a["teach"] and not a["safety"]
            for a in arms.values()
        ):
            raise ValueError("请确认双臂已使能、反馈正常并退出拖动")

    def toggle(self, action, side):
        if action not in LINEAR and action not in ROTARY:
            raise ValueError("未知方向")
        with self.lock:
            if self.robot.busy.locked():
                raise ValueError("离散操作中，请等待")
            if side != self.robot.side:
                raise ValueError("操控臂已改变，请重试")
            self.ready(self.robot.snapshot()["arms"])
            self.wanted = None if action == self.wanted else action
            if self.wanted:
                self.deadline = time.monotonic() + 12
                self.idle.clear()
            self.error = None
            self.wake.set()

    def stop(self, wait=False):
        with self.lock:
            self.wanted = None
        if wait and not self.idle.wait(0.6):
            raise ValueError("连续运动尚未停止")

    def finish(self, reason=None):
        self.active = self.wanted = self.servo = None
        self.speed = 0.0
        self.error = reason
        self.robot.message = reason or "已停止 · 姿态保持"
        self.wake.clear()
        self.idle.set()

    def tick(self, now):
        with self.lock:
            if now >= self.deadline:
                self.wanted = None
                self.error = "连续运动已达 12 秒，自动刹停"
            if not self.active:
                self.active = self.wanted
            if not self.active:
                self.finish(self.error)
                return
            a = self.active
            speed = ramp(a, self.speed, self.robot.cfg["speed_mm_s"], self.wanted != a)
            if speed == 0:
                if self.wanted:
                    self.active = self.servo = None
                    self.speed = 0.0
                else:
                    self.finish(self.error)
                return
            self.speed = speed
        # 计算期间不持指令锁，stop 不必等待 QP 或 CAN。
        robot = self.robot
        arms = robot.snapshot()["arms"]
        self.ready(arms)
        q = robot.joints(arms)
        s = robot.side
        if self.servo is None:
            seed = q.copy()
            if a in PITCH:
                # 从上次下发的目标开始，保持 J1–J6，不将实测跟踪误差写回目标。
                seed[J[s]] = arms[s].get("q_command", arms[s]["q"])
            self.servo = Servo(robot.motion, seed, s, robot.cfg["offset"])
        if np.max(abs(self.servo.q[J[s]] - q[J[s]])) > 0.08:
            raise ValueError("实测关节跟踪滞后，已停止")
        target = self.servo.advance(a, speed * DT, q)
        if time.monotonic() - now > 0.06:
            raise ValueError("IK 计算超时，已停止")
        robot.arms[s].stream(target)

    def run(self):
        while not self.shutdown.is_set():
            self.wake.wait()
            if self.shutdown.is_set():
                break
            now = time.monotonic()
            try:
                self.tick(now)
            except Exception as exc:
                with self.lock:
                    self.finish(str(exc))
            self.shutdown.wait(max(0.0, now + DT - time.monotonic()))
