import threading
import time
from concurrent.futures import ThreadPoolExecutor
import numpy as np
import yaml
from .driver import DriverArm, PRESETS
from .jog import Jog
from .motion import Motion, ROOT, SIDES, J, FeedbackPose

CONFIG = ROOT / "config.yaml"
MOVES = {"open", "home", "grasp", "disable"}


class Controller:
    def __init__(self):
        self.cfg = yaml.safe_load(CONFIG.read_text())
        if self.cfg["hardware"]["left"] == self.cfg["hardware"]["right"]:
            raise ValueError("双臂不能共用 CAN 口")
        self.fault = threading.Event()
        self.arms = {s: DriverArm(s, self.cfg, self.fault, print) for s in SIDES}
        self.side = "right"
        self.message = "展开人工设置栏，连接双臂"
        self.busy = threading.Lock()
        self.cfg.setdefault("stiffness", "medium")
        self.cfg.setdefault("speed_mm_s", 20)
        if (
            self.cfg["stiffness"] not in PRESETS
            or not 5 <= self.cfg["speed_mm_s"] <= 60
        ):
            raise ValueError("刚度或速度配置无效")
        self.motion = Motion(self.cfg)
        self.jog = Jog(self)
        self.telemetry = FeedbackPose(self.motion.m)
        self.read_lock = threading.Lock()

    def save(self, **updates):
        temp = CONFIG.with_suffix(".yaml.tmp")
        temp.write_text(
            yaml.safe_dump(self.cfg | updates, allow_unicode=True, sort_keys=False)
        )
        temp.replace(CONFIG)
        self.cfg.update(updates)

    def snapshot(self):
        arms = {s: a.snapshot() for s, a in self.arms.items()}
        for a in arms.values():
            if time.monotonic() - a["feedback_at"] > 0.12:
                a["online"] = False
        return dict(arms=arms, side=self.side, offset=self.cfg["offset"])

    @staticmethod
    def joints(arms):
        return np.array([v for s in SIDES for v in (*arms[s]["q"], arms[s]["opening"])])

    def state(self):
        snap = self.snapshot()
        arms = snap["arms"]
        side = snap["side"]
        online = all(a["online"] for a in arms.values())
        enabled = all(a["control_enabled"] for a in arms.values())
        teach = any(a["teach"] for a in arms.values())
        with self.read_lock:
            p, r = self.telemetry.pose(self.joints(arms), side)
        tcp = p * 1000 + r @ np.asarray(snap["offset"])
        yaw = np.degrees(np.arctan2(r[1, 0], r[0, 0]))
        error = next(
            (
                a["safety"] or "失能回读未确认"
                for a in arms.values()
                if a["safety"] or a["disable_pending"]
            ),
            None,
        )
        if self.fault.is_set() and not error:
            error = "双臂反馈异常，运动已锁定"
        return dict(
            side=side,
            online=online,
            enabled=enabled,
            teach=teach,
            busy=self.busy.locked(),
            jog=self.jog.status(),
            pitch_mode="j7",
            error=error,
            message=self.message,
            tcp=[*tcp, yaw] if online else None,
            arms={
                s: {
                    k: a[k] for k in ("hz", "can", "phase", "online", "control_enabled")
                }
                for s, a in arms.items()
            },
            **{
                k: self.cfg[k]
                for k in ("speed_mm_s", "stiffness", "offset", "friction", "cameras")
            },
            saved=bool(self.cfg["observation"]),
        )

    def both(self, kind):
        for a in self.arms.values():
            a.command(kind)

    def wait(self, test, timeout, stable=0.0, check=True):
        start = time.monotonic()
        since = None
        while time.monotonic() - start < timeout:
            arms = self.snapshot()["arms"]
            if check and (
                self.fault.is_set()
                or not all(a["online"] and not a["safety"] for a in arms.values())
            ):
                raise ValueError("反馈异常，动作中止")
            now = time.monotonic()
            if test(arms):
                if since is None:
                    since = now
                if now - since >= stable:
                    return
            else:
                since = None
            time.sleep(0.02)
        raise ValueError("等待到位或反馈确认超时")

    def execute(self, action, data):
        s = self.side
        arms = self.snapshot()["arms"]
        if action in SIDES:
            self.side = action
            return "已切换到" + ("右臂" if action == "right" else "左臂")
        if action == "settings":
            speed = data.get("speed_mm_s")
            stiffness = data.get("stiffness")
            o = data.get("offset")
            friction = data.get("friction")
            if not isinstance(speed, (int, float)) or not 5 <= speed <= 60:
                raise ValueError("速度范围 5–60 mm/s")
            if stiffness not in PRESETS:
                raise ValueError("刚度档位无效")
            if (
                not isinstance(o, list)
                or len(o) != 3
                or not all(isinstance(v, (float, int)) and np.isfinite(v) for v in o)
                or type(friction) != bool
            ):
                raise ValueError("参数无效")
            self.save(
                speed_mm_s=speed, stiffness=stiffness, offset=o, friction=friction
            )
            return "控制参数已保存"
        if action == "connect":
            if any(a["control_enabled"] for a in arms.values()):
                raise ValueError("请先回位失能")
            self.fault.clear()
            with ThreadPoolExecutor(2) as pool:
                list(pool.map(lambda a: a.connect(), self.arms.values()))
            self.wait(
                lambda aa: all(
                    a["online"] and a["disable_confirmed"] for a in aa.values()
                ),
                2,
                check=False,
            )
            return "双臂已连接"
        if action in MOVES and data.get("side") != s:
            raise ValueError("操控臂已改变，请确认后重试")
        if action == "disable" and self.fault.is_set():
            raise ValueError("反馈异常，无法执行自动回位，请检查硬件")
        if not all(a["online"] for a in arms.values()) or self.fault.is_set():
            raise ValueError("请先连接双臂并确认反馈正常")
        if action == "enable":
            if not all(
                a["disable_confirmed"] and not a["safety"] for a in arms.values()
            ):
                raise ValueError("请确认双臂均已失能且无故障")
            self.both("enable")
            try:
                self.wait(
                    lambda aa: all(a["control_enabled"] for a in aa.values()), 3, 0.32
                )
            except Exception:
                self.both("disable")
                raise
            return "双臂已使能 · 重力保持"
        if not all(a["control_enabled"] for a in arms.values()):
            raise ValueError("请先使能双臂")
        teaching = any(a["teach"] for a in arms.values())
        if action == "save":
            q = self.joints(arms)
            self.motion.check(q)
            self.save(observation={arm: q[J[arm]].tolist() for arm in SIDES})
            return "已保存双臂观察位"
        if action == "teach" or (action == "disable" and teaching):
            on = not teaching
            self.both("teach" if on else "hold")
            self.wait(lambda aa: all(a["teach"] == on for a in aa.values()), 2, 0.9)
            if action == "teach":
                return "双臂零重力拖动" if on else "已锁定当前双臂姿态"
            arms = self.snapshot()["arms"]
        if teaching and action != "disable":
            raise ValueError("请先退出零重力拖动")
        if action not in MOVES:
            raise ValueError("未知动作")
        q = self.joints(arms)
        path = self.motion.plan(q, s, action, self.cfg)
        live = self.snapshot()["arms"]
        if (
            not all(a["online"] for a in live.values())
            or self.fault.is_set()
            or np.max(abs(q - self.joints(live))) > 0.025
        ):
            raise ValueError("预检期间姿态或反馈变化，请重试")
        if action in ("open", "grasp"):
            self.arms[s].command(action)
            if action == "open":
                self.wait(lambda aa: aa[s]["phase"] == "open", 3, 0.23)
            else:
                self.wait(lambda aa: aa[s]["phase"] == "closing", 1)
                self.wait(lambda aa: aa[s]["phase"] != "closing", 6, 0.23)
                phase = self.arms[s].snapshot()["phase"]
                if phase not in ("holding", "empty", "lost"):
                    raise ValueError("抓取异常 · " + phase)
            return "夹爪动作完成"
        moving = SIDES if action == "disable" else [s]
        pts = np.array(path)
        durations = np.maximum(0.045, np.max(abs(np.diff(pts, axis=0)), axis=1) / 0.42)
        if action == "disable":
            durations[0] = max(
                durations[0] * 1.5, 1.65 * max(q[7], q[15]) * 1.0472 / 0.044, 0.5
            )
        times = np.r_[0, durations.cumsum()]
        start = time.monotonic() + 0.05
        for arm in moving:
            park = action == "disable"
            self.arms[arm].command(
                "park" if park else "path",
                (start, times, pts[:, J[arm]], q[J[arm].stop] if park else None),
            )

        def arrived(aa):
            if time.monotonic() < start + times[-1]:
                return False
            if action == "disable" and any(a["opening"] > 0.0035 for a in aa.values()):
                if time.monotonic() > start + times[-1] + 2:
                    raise ValueError("夹爪未合拢，未失能，请检查夹持物")
                return False
            return all(
                np.max(abs(pts[-1, J[arm]] - aa[arm]["q"]))
                < (0.04 if action == "disable" else 0.045)
                and np.max(abs(pts[-1, J[arm]] - aa[arm]["q_command"])) < 0.001
                and np.max(np.abs(aa[arm]["dq"])) < 0.09
                for arm in moving
            )

        try:
            self.wait(arrived, times[-1] + 3, 0.26)
        except Exception:
            for arm in moving:
                self.arms[arm].command("hold")
            raise
        if action == "disable":
            self.both("disable")
            self.wait(
                lambda aa: all(
                    a["online"] and a["disable_confirmed"] for a in aa.values()
                ),
                3,
                check=False,
            )
            return "双臂已回位 · 16 轴失能已确认"
        return "已到位 · " + action

    def close(self):
        self.jog.close()
        for a in self.arms.values():
            a.stop_event.set()
        for a in self.arms.values():
            a.disconnect()
