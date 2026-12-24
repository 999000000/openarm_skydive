"""单臂线程独占 SingleArmDriver；外部只读缓存/投递命令，不访问 CAN 对象。"""

import copy
import queue
import threading
import time
from pathlib import Path

import numpy as np
from .gravity import GravityModel, Feedforward
from .rates import CounterRate
from collections import deque
from .gripper import Grasp, GripperFeedback, DRIVER_NM_PER_PU, GRASP_MIN_PU
from .motion import XML


class VelocityFilter:
    def __init__(self, tau=0.02):
        self.tau = tau
        self.value = np.zeros(7)

    def reset(self):
        self.value.fill(0.0)

    def update(self, velocity, dt):
        self.value += (-np.expm1(-max(dt, 1e-6) / self.tau)) * (
            np.asarray(velocity) - self.value
        )
        return self.value.copy()


_COMMAND_PERIOD_S = 0.02
_FRIC_FEEDBACK_MAX_AGE_S = 0.06
_FRIC_FILTER_S = 0.04
_FRIC_SLEW_NM_S = 10.0
_FRIC_LIMIT_NM = 3.0
# 略大于各轴电机速度反馈的一个量化步长，按 J1–J7 排列。
_FRIC_DEADBAND_RAD_S = np.array([0.03, 0.03, 0.01, 0.01, 0.02, 0.02, 0.02])
_TEACH_WRIST_KD = (1.0, 1.0, 0.9)
_TEACH_WRIST_FRIC_FRACTION = 0.8
_TEACH_WRIST_CONFIRM_RAD = 0.0011  # DM4310 位置反馈约三个格
_TEACH_WRIST_WINDOW_S = 0.14
_TEACH_WRIST_STOP_S = 0.045
_TEACH_WRIST_ASSIST_NM = np.array([0.025, 0.035, 0.05])
_TEACH_WRIST_ASSIST_FULL_RAD_S = 0.03
_TEACH_WRIST_ASSIST_MAX_RAD_S = 0.08
_TEACH_WRIST_LIMIT_MARGIN_RAD = 0.02
PRESETS = {
    "soft": np.array(
        [[70, 70, 60, 60, 10, 10, 10], [2.75, 2.5, 2.0, 2.0, 0.7, 0.6, 0.5]]
    ),
    "medium": np.array(
        [[150, 150, 130, 130, 22, 22, 22], [2.8, 2.7, 2.2, 2.2, 1.2, 1.2, 1.2]]
    ),
    "high": np.array(
        [[230, 230, 190, 190, 30, 30, 30], [2.7, 2.7, 2.2, 2.2, 1.5, 1.5, 1.5]]
    ),
}
TEACH_GAINS = np.array([[0.5] * 7, [2.7, 2.7, 2.2, 2.2, *_TEACH_WRIST_KD]])
_IMP_SLEW_KP, _IMP_SLEW_KD = 80.0, 3.0
MIT_KP_MAX, MIT_KD_MAX = 500.0, 5.0
GRIP_OPEN_M, GRIP_RAD = 0.044, 1.0472


def _motor_error_value(value):
    """openarm_can.Motor 返回 int；也兼容替身或其他绑定返回枚举的情况。"""
    return int(getattr(value, "value", value))


def _gripper_rad(opening):
    return -float(np.clip(opening, 0, GRIP_OPEN_M)) / GRIP_OPEN_M * GRIP_RAD


def _fix_left_gripper_config(cfg, stiffness="medium"):
    # 结构变更必须失败可见，不能吞异常后带错误限位驱动本机左爪。
    cfg._config["joint_limits"]["left_arm"][7] = [-GRIP_RAD, 0.4]
    cfg._config["gripper_posforce"] = True
    for key, gains in zip(("kps", "kds"), PRESETS[stiffness]):
        cfg._config["control_gains"][key][:7] = gains.tolist()
    for section in ("start", "stop"):
        for move in cfg._config[section]["moves"]:
            move["position"]["left_arm"][7] = move["position"]["right_arm"][7]


def can_ifstate(iface):
    if not (iface.startswith("can") and iface[3:].isdigit()):
        raise ValueError("无效 CAN 接口")
    base = Path("/sys/class/net") / iface
    try:
        return dict(
            exists=base.exists(),
            up=bool(int((base / "flags").read_text().strip(), 16) & 1),
            fd=int((base / "mtu").read_text()) >= 72,
        )
    except (OSError, ValueError):
        return dict(exists=base.exists(), up=False, fd=False)


def limit_target(target, previous, measured, limits, vmax, dt, delta_limits):
    """同一安全链用于 MIT 与普通位置：硬限位/单步/限速/实测±.10。"""
    target = np.asarray(target, float)
    if target.shape != (7,) or not np.isfinite(target).all():
        raise ValueError("非有限关节目标")
    lower = np.maximum(limits[:, 0], measured - 0.25)
    upper = np.minimum(limits[:, 1], measured + 0.25)
    if np.any(lower > upper):
        raise RuntimeError("实测超出关节硬限位超过0.25 rad，请检查零位或机械行程")
    target = np.clip(target, lower, upper)
    # 外力把实臂推离旧命令时，重新定位安全跟随基准，不因此失能退出。
    previous = np.clip(previous, lower, upper)
    step = np.minimum(np.asarray(vmax) * min(max(dt, 0), 0.02), delta_limits[:7])
    result = previous + np.clip(target - previous, -step, step)
    # 实测突变过大应由反馈保护锁存；正常闭环始终满足全部约束。
    return np.clip(result, limits[:, 0], limits[:, 1])


class DriverArm:
    def __init__(self, side, cfg, safety, log=None):
        self.side, self.cfg, self.safety = side, cfg, safety
        self.iface = cfg["hardware"][side]
        self.log = log or (lambda m: None)
        self.lock = threading.RLock()
        self.latest_target = None
        self.commands = queue.Queue(maxsize=32)
        self.stop_event = threading.Event()
        self.disable_requested = threading.Event()
        self.ready = threading.Event()
        self.thread = None
        self.loop_rate, self.tx_rate, self.rx_rate = (
            CounterRate(),
            CounterRate(),
            CounterRate(),
        )
        self.state = dict(
            side=side,
            can=self.iface,
            online=False,
            enabled=False,
            feedback_at=0.0,
            hz=0.0,
            q=[0.0, 0, 0, 1.570796, 0, 0, 0],
            teach=False,
            phase="idle",
            dq=[0.0] * 7,
            tau=[0.0] * 7,
            temperature=[0.0] * 7,
            rotor_temperature=[0.0] * 7,
            opening=0.044,
            safety=None,
            control_enabled=False,
            disable_pending=False,
            disable_confirmed=False,
        )
        self.error = None
        self.enabled_at = 0.0

    def snapshot(self):
        with self.lock:
            return copy.deepcopy(self.state)

    def connect(self):
        if self.thread and self.thread.is_alive():
            return
        self.stop_event.clear()
        self.disable_requested.clear()
        while True:
            try:
                self.commands.get_nowait()
            except queue.Empty:
                break
        self.ready.clear()
        self.thread = threading.Thread(
            target=self._run, name=f"CAN-{self.side}", daemon=True
        )
        self.thread.start()
        if not self.ready.wait(5):
            self.stop_event.set()
            raise TimeoutError(f"{self.side} 连接超时")
        if self.error:
            raise RuntimeError(self.error)

    def disconnect(self):
        self.stop_event.set()
        if self.thread:
            self.thread.join(3)
            if self.thread.is_alive():
                raise RuntimeError(f"{self.side} 驱动线程未退出")

    def stream(self, target):
        with self.lock:
            self.latest_target = (time.monotonic(), target.copy())

    def command(self, kind, payload=None):
        with self.lock:
            self.latest_target = None
        if kind == "disable":
            # 失能不受普通队列满、故障锁存或排队使能命令影响。
            self.disable_requested.set()
            return
        self.commands.put_nowait((kind, payload))

    def _teach_wrist_friction_inputs(
        self,
        now: float,
        velocity: np.ndarray,
        fresh: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray]:
        """用同向编码器位移稳定慢速估计，并给出附加助力的幅值。"""
        corrected = velocity.copy()
        assist = np.zeros(3)
        if len(self._teach_wrist_positions) < 3:
            return corrected, assist
        latest, last_at = self._teach_wrist_positions[-1]
        history = list(self._teach_wrist_positions)[:-1]

        for axis in range(3):
            if not fresh[axis] or not np.isfinite(latest[axis]):
                continue
            speed = abs(velocity[axis])
            if speed >= _TEACH_WRIST_ASSIST_MAX_RAD_S:
                continue
            newer_angle, newer_at = latest[axis], last_at[axis]
            travel, changes = 0.0, 0
            last_change_at = first_change_from = float("-inf")
            for angles, timestamps in reversed(history):
                angle, timestamp = angles[axis], timestamps[axis]
                if (
                    not np.isfinite(angle)
                    or not np.isfinite(timestamp)
                    or last_at[axis] - timestamp > _TEACH_WRIST_WINDOW_S
                ):
                    break
                gap = newer_at - timestamp
                if gap < 0.001:
                    continue  # 同一电机回包被多次采样
                if gap > _FRIC_FEEDBACK_MAX_AGE_S:
                    break
                step = newer_angle - angle
                if step != 0:
                    if travel * step < 0:
                        break
                    if changes == 0:
                        last_change_at = newer_at
                    travel += step
                    changes += 1
                    first_change_from = timestamp
                newer_angle, newer_at = angle, timestamp
            if (
                changes < 2
                or abs(travel) < _TEACH_WRIST_CONFIRM_RAD
                or now - last_change_at >= _TEACH_WRIST_STOP_S
            ):
                continue

            direction = np.sign(travel)
            if velocity[axis] * direction < -_FRIC_DEADBAND_RAD_S[axis + 4]:
                continue  # 速度反馈已经明确显示反向
            position_speed = travel / (last_change_at - first_change_from)
            if abs(position_speed) >= _TEACH_WRIST_ASSIST_MAX_RAD_S:
                continue
            fade_width = _TEACH_WRIST_ASSIST_MAX_RAD_S - _TEACH_WRIST_ASSIST_FULL_RAD_S
            raw_weight = np.clip(
                (speed - _TEACH_WRIST_ASSIST_FULL_RAD_S) / fade_width, 0.0, 1.0
            )
            blended_speed = (1.0 - raw_weight) * position_speed + raw_weight * velocity[
                axis
            ]
            fade = np.clip(
                (abs(blended_speed) - _TEACH_WRIST_ASSIST_FULL_RAD_S) / fade_width,
                0.0,
                1.0,
            )
            scale = 1.0 - fade**2 * (3.0 - 2.0 * fade)
            if self._lim_lo is not None and self._lim_hi is not None:
                joint = axis + 4
                clearance = (
                    self._lim_hi[joint] - latest[axis]
                    if direction > 0
                    else latest[axis] - self._lim_lo[joint]
                )
                if not clearance > 0.0:
                    continue
                scale *= min(clearance / _TEACH_WRIST_LIMIT_MARGIN_RAD, 1.0)
            corrected[axis] = blended_speed
            assist[axis] = scale * _TEACH_WRIST_ASSIST_NM[axis]
        return corrected, assist

    def _friction_tau(
        self,
        now: float,
        dt: float,
        *,
        wrist_kd: tuple[float, ...] | None = None,
    ) -> np.ndarray:
        """由当前有效转速限制助力，再平滑建立或撤回补偿。"""
        if self._fric_feedback is None or self._grav_model is None:
            self._fric_tau = None
            return np.zeros(7)
        if not self._fric_on and self._fric_tau is None:
            return np.zeros(7)

        measured, expires_at = self._fric_feedback
        fresh = (now < expires_at) & np.isfinite(measured)
        velocity = np.where(fresh, measured, 0.0)
        wrist_assist = None
        if wrist_kd is not None:
            wrist_velocity, wrist_assist = self._teach_wrist_friction_inputs(
                now, velocity[4:], fresh[4:]
            )
            velocity[4:] = wrist_velocity
        direction = np.sign(velocity)
        # 从死区边缘平滑过渡到标定模型，压低近零速度的量化噪声。
        speed = np.abs(velocity)
        ramp_width = 2.0 * _FRIC_DEADBAND_RAD_S
        if wrist_kd is not None:
            ramp_width[4:] *= 0.5
        motion = np.clip((speed - _FRIC_DEADBAND_RAD_S) / ramp_width, 0.0, 1.0)
        weight = motion**2 * (3.0 - 2.0 * motion)
        model_tau = self._grav_model.friction(velocity)
        magnitude = (
            np.clip(
                np.where(np.isfinite(model_tau), direction * model_tau, 0.0),
                0.0,
                _FRIC_LIMIT_NM,
            )
            * weight
        )
        if wrist_kd is not None:
            # 按本帧实际下发的阻尼限制助力，阻尼斜坡期间也保留制动力。
            wrist_damping = np.asarray(wrist_kd) * speed[4:]
            magnitude[4:] = np.minimum(
                magnitude[4:], _TEACH_WRIST_FRIC_FRACTION * wrist_damping
            )
            magnitude[4:] += wrist_assist

        previous = np.zeros(7) if self._fric_tau is None else self._fric_tau
        # 丢弃上一方向的助力。减速、静止或反馈失效时，旧力矩不能超过当前允许值。
        previous = direction * np.clip(direction * previous, 0.0, magnitude)
        target = direction * magnitude if self._fric_on else np.zeros(7)
        dt = min(max(dt, 0.0), _COMMAND_PERIOD_S)
        alpha = -np.expm1(-dt / _FRIC_FILTER_S)
        step_limit = _FRIC_SLEW_NM_S * dt
        output = previous + np.clip(
            alpha * (target - previous), -step_limit, step_limit
        )
        output = np.where((target == 0.0) & (np.abs(output) < 0.002), 0.0, output)
        self._fric_tau = output if output.any() else None
        return output

    def _read_gripper_feedback(self, drv) -> GripperFeedback | None:
        try:
            gripper = drv.openarm.get_gripper()
            stats = gripper.get_link_stats(0)
            if stats.is_stale(0.10):
                return None
            motor = gripper.get_motor()
            position = motor.get_position() - drv.joint_offsets[7]
            velocity = motor.get_velocity()
            torque = motor.get_torque()
            if (
                not motor.is_enabled()
                or not np.isfinite([position, velocity, torque]).all()
                or not -GRIP_RAD - 0.05 <= position <= 0.10
            ):
                return None
            return GripperFeedback(position, velocity, torque, stats.responses)
        except (
            AttributeError,
            IndexError,
            OSError,
            RuntimeError,
            TypeError,
            ValueError,
        ) as exc:
            self.log(f"[{self.side}] 夹爪反馈读取失败：{type(exc).__name__}: {exc}")
            return None

    def _run(self):
        drv = None
        enabled = False
        self.error = None
        try:
            if not all(can_ifstate(self.iface).values()):
                raise RuntimeError(f"{self.iface} 未就绪，请先配置CAN-FD")
            from openarm_driver import Config, SingleArmDriver
            import openarm_can as oa

            cfg = Config(self.cfg["hardware"]["config"])
            _fix_left_gripper_config(cfg, self.cfg["stiffness"])
            grav = GravityModel(XML)
            feedforward = Feedforward()
            velocity_filter = VelocityFilter(0.02)
            self.log(f"{self.side} 重力模型：{grav.xml}，SHA256={grav.sha256[:16]}")
            drv = SingleArmDriver(
                f"{self.side}_arm", config=cfg, can_interface=self.iface
            )
            drv._on_start = lambda: True
            drv._on_stop = lambda: True
            limits = np.asarray(cfg.get_joint_limits(f"{self.side}_arm"), float)[:7]
            deltas = np.asarray(cfg.get_joint_delta_position_limits(), float)
            device_vmax = np.asarray(cfg.get_joint_velocity_limits(), float)[:7]
            self._wait_connection_feedback(drv)
            if self.snapshot()["enabled"]:
                drv = None
                raise RuntimeError("检测到已使能电机，拒绝接管")
            stream_end = None
            previous = drv.latest_state["qpos"][:7].copy()
            hold = previous.copy()
            kp, kd = PRESETS["soft"].copy()
            prev_time = time.monotonic()
            last_disable = -float("inf")
            last_disable_warning = -float("inf")
            disable_was_pending = False
            teach = False
            grasp = None
            path = None
            frozen = False
            grip = 0.0
            self._lim_lo, self._lim_hi = limits.T
            self._teach_wrist_positions = deque(maxlen=20)
            self._grav_model = grav
            self._fric_tau = None
            nominal = cfg.get_gripper_posforce_limits()[1] * 0.6
            self.ready.set()
            while not self.stop_event.is_set():
                started = time.monotonic()
                period = 0.01
                elapsed = max(started - prev_time, 0.001)
                dt = min(elapsed, 0.02)
                prev_time = started
                hz = self.loop_rate.update(now=started)
                disabling = self.disable_requested.is_set()
                if disabling:
                    enabled = False
                    self._disable_burst(drv)
                    last_disable = time.monotonic()
                    self.disable_requested.clear()
                # 使能时控制帧已带回反馈，仅补读；空闲时才主动查询。
                if enabled:
                    drv.set_latest_state(timeout_us=800)
                else:
                    drv.openarm.refresh_all()
                    drv.set_latest_state(timeout_us=self.cfg["hardware"]["recv_us"])
                self._cache(drv, enabled, hz)
                state = self.snapshot()
                if not enabled:
                    if state["disable_pending"] and last_disable != -float("inf"):
                        disable_was_pending = True
                        if started - last_disable_warning >= 1.0:
                            self.log(self._disable_warning(state))
                            last_disable_warning = started
                        if started - last_disable >= 0.1:
                            drv.openarm.disable_all()
                            last_disable = started
                            drv.set_latest_state(
                                timeout_us=self.cfg["hardware"]["recv_us"]
                            )
                            self._cache(drv, False, hz)
                            state = self.snapshot()
                    elif disable_was_pending:
                        self.log(f"{self.side} 全部8轴回读确认DISABLED，失能补发结束")
                        disable_was_pending = False
                measured = np.asarray(state["q"])
                if disabling:
                    teach = False
                    grasp = None
                    path = None
                    with self.lock:
                        self.state.update(teach=False, phase="idle")
                if enabled and (not state["online"] or state["safety"]):
                    self.safety.set()
                while not self.commands.empty():
                    kind, payload = self.commands.get_nowait()
                    stream_end = None
                    if disabling or self.safety.is_set():
                        continue
                    if kind == "enable" and not enabled:
                        if (
                            not state["online"]
                            or state["safety"]
                            or not state["disable_confirmed"]
                        ):
                            raise RuntimeError("使能前反馈异常")
                        if not drv.start():
                            raise RuntimeError("驱动使能失败")
                        enabled = True
                        self.enabled_at = time.monotonic()
                        hold = previous = drv.latest_state["qpos"][:7].copy()
                        grip = _gripper_rad(state["opening"])
                        velocity_filter.reset()
                        frozen = False
                    elif enabled:
                        if kind in ("teach", "hold"):
                            teach = kind == "teach"
                            path = None
                            hold = previous = measured.copy()
                            velocity_filter.reset()
                            self._teach_wrist_positions.clear()
                            self._fric_tau = None
                        elif kind in ("path", "park"):
                            path = payload
                            if kind == "park":
                                grasp = None
                        elif kind == "grasp":
                            fb = self._read_gripper_feedback(drv)
                            if fb is None:
                                raise RuntimeError("夹爪反馈异常")
                            grasp = Grasp(started, fb, nominal)
                        elif kind == "open":
                            grasp = None
                            grip = -GRIP_RAD
                if enabled:
                    if not state["online"]:
                        self.stop_event.wait(0.005)
                        continue
                    if self.safety.is_set() and not frozen:
                        frozen = True
                        path = None
                        teach = False
                        hold = previous = measured.copy()
                        velocity_filter.reset()
                        if grasp:
                            grasp.finish("feedback_lost")
                    with self.lock:
                        sample = self.latest_target
                        self.latest_target = None
                    if teach or frozen:
                        stream_end = None
                        if teach:
                            hold = previous = measured.copy()
                    elif sample and started - sample[0] < 0.06:
                        # 50 Hz 的最新目标由两个 100 Hz CAN 周期衔接，不排队。
                        stream_end = sample[1]
                        hold = (previous + stream_end) * 0.5
                    elif stream_end is not None:
                        hold, stream_end = stream_end, None
                    elif path is not None:
                        start, times, points, closing = path
                        t = started - start
                        i = min(len(times) - 1, max(1, np.searchsorted(times, t)))
                        f = np.clip(
                            (t - times[i - 1]) / (times[i] - times[i - 1]), 0.0, 1.0
                        )
                        if closing is not None:
                            f = f * f * (3 - 2 * f)
                        hold = points[i - 1] + f * (points[i] - points[i - 1])
                        if closing is not None:
                            # 与关节共用时间轴，最终持续指向全闭。
                            grip = _gripper_rad(closing * (1 - f))
                        if t >= times[-1]:
                            path = None
                    vmax = np.minimum(0.65, device_vmax)
                    q = limit_target(hold, previous, measured, limits, vmax, dt, deltas)
                    dq = (
                        np.zeros(7)
                        if teach
                        else velocity_filter.update(
                            np.clip((q - previous) / elapsed, -vmax, vmax), dt
                        )
                    )
                    kp_goal, kd_goal = (
                        TEACH_GAINS if teach else PRESETS[self.cfg["stiffness"]]
                    )
                    kp += np.clip(kp_goal - kp, -_IMP_SLEW_KP * dt, _IMP_SLEW_KP * dt)
                    kd += np.clip(kd_goal - kd, -_IMP_SLEW_KD * dt, _IMP_SLEW_KD * dt)
                    vel = drv.latest_state["qvel"][:7]
                    self._fric_on = self.cfg["friction"]
                    g, fr = feedforward.update(
                        grav.gravity(self.side, measured), vel, dq, dt, self._fric_on
                    )
                    if teach:
                        axes = drv.openarm.get_arm()
                        ages = np.array(
                            [
                                axes.get_link_stats(i).seconds_since_response()
                                for i in range(7)
                            ]
                        )
                        self._fric_feedback = (
                            vel.copy(),
                            started + _FRIC_FEEDBACK_MAX_AGE_S - ages,
                        )
                        self._teach_wrist_positions.append(
                            (measured[4:].copy(), started - ages[4:])
                        )
                        fr = self._friction_tau(started, dt, wrist_kd=kd[4:])
                    cap = np.array([40, 40, 27, 27, 7, 7, 7])
                    tau = np.clip(g + fr, -cap, cap)
                    if grasp:
                        grasp.update(started, self._read_gripper_feedback(drv))
                        grip = grasp.target
                    phase = (
                        grasp.phase
                        if grasp
                        else (
                            "open"
                            if state["opening"] > 0.040
                            else "opening"
                            if grip == -GRIP_RAD
                            else "idle"
                        )
                    )
                    if not self.disable_requested.is_set():
                        drv.openarm.get_arm().mit_control_all(
                            [
                                oa.MITParam(
                                    float(np.clip(kp[i], 0, 500)),
                                    float(np.clip(kd[i], 0, 5)),
                                    float(q[i] + drv.joint_offsets[i]),
                                    float(dq[i]),
                                    float(tau[i]),
                                )
                                for i in range(7)
                            ]
                        )
                        drv.openarm.get_gripper().set_position(
                            grip + drv.joint_offsets[7],
                            speed_rad_s=grasp.speed_limit if grasp else 1.0,
                            torque_pu=max(GRASP_MIN_PU, nominal / DRIVER_NM_PER_PU),
                        )
                        previous = q
                        drv.last_command = np.r_[q, grip]
                        drv.last_command_time_s = started
                        with self.lock:
                            self.state.update(
                                teach=teach, phase=phase, q_command=q.tolist()
                            )
                        drv.set_latest_state(timeout_us=800)
                self._cache(drv, enabled, hz)
                self.stop_event.wait(max(0, period - (time.monotonic() - started)))
        except Exception as exc:
            self.error = f"{self.side}: {type(exc).__name__}: {exc}"
            self.log(self.error)
            self.safety.set()
            with self.lock:
                self.state["safety"] = self.error
        finally:
            if drv is not None:
                try:
                    self._disable_burst(drv)
                    self._cache(drv, False, 0.0)
                    state = self.snapshot()
                    if not state["disable_confirmed"]:
                        self.log(
                            self._disable_warning(state)
                            + "；驱动正在退出，请按物理急停"
                        )
                except Exception as exc:
                    self.log(
                        f"{self.side} 退出失能回读失败：{exc}；无法确认硬件已失能，请按物理急停"
                    )
            with self.lock:
                self.state.update(
                    online=False,
                    control_enabled=False,
                    hz=0.0,
                    can_tx_hz=0.0,
                    can_rx_hz=0.0,
                )
                if self.error:
                    self.state["safety"] = self.error
            self.ready.set()

    def _disable_burst(self, drv):
        """每臂IO线程内三次发送并补读；单次错误不取消其余失能尝试。"""
        with self.lock:
            self.state.update(
                control_enabled=False, disable_pending=True, disable_confirmed=False
            )
        failures = []
        for attempt in range(3):
            try:
                drv.openarm.disable_all()
            except Exception as exc:
                failures.append(str(exc))
            try:
                drv.openarm.refresh_all()
                drv.set_latest_state(timeout_us=self.cfg["hardware"]["recv_us"])
            except Exception as exc:
                failures.append(str(exc))
            if attempt < 2:
                time.sleep(0.003)
        drv.started = False
        if failures:
            self.log(
                f"{self.side} 失能三次发送/补读存在失败：{'; '.join(failures)}；请核对电机回包，失联时按物理急停"
            )

    def _disable_warning(self, state):
        missing = [f["axis"] for f in state["axis_feedback"] if not f["fresh"]]
        if missing:
            return f"{self.side} {'、'.join(missing)} 已失联或反馈过期，无法通过 CAN 确认失能；正在补发，请按物理急停"
        axes = "、".join(state["disable_unconfirmed_axes"])
        return f"{self.side} {axes} 尚未确认DISABLED（仍回报ENABLED或异常状态），每100ms补发失能"

    def _wait_connection_feedback(self, drv):
        """只读握手：允许分批回包，所有轴仍须满足原来的100ms新鲜度。"""
        for attempt in range(12):
            if self.stop_event.is_set():
                raise RuntimeError("连接已取消")
            drv.openarm.refresh_all()
            drv.set_latest_state(timeout_us=self.cfg["hardware"]["recv_us"])
            self._cache(drv, False, 0.0)
            state = self.snapshot()
            if state["online"]:
                return
            if attempt < 11:
                self.stop_event.wait(0.003)
        issues = state["feedback_issues"]
        if not state["bus"]["carrier"]:
            issues = issues + ["CAN 链路不可用"]
        if not issues:
            issues = ["反馈数值含 NaN/Inf"]
        raise RuntimeError(
            f"{self.side} {self.iface} 连接反馈未就绪：" + "、".join(issues)
        )

    def _cache(self, drv, enabled, hz):
        arm = drv.openarm.get_arm()
        gripper = drv.openarm.get_gripper()
        stats = [arm.get_link_stats(i) for i in range(7)] + [gripper.get_link_stats(0)]
        feedback = [
            dict(
                axis=f"J{i + 1}" if i < 7 else "J8/夹爪",
                responses=s.responses,
                fresh=bool(
                    s.responses > 0
                    and not s.is_stale(self.cfg["hardware"]["feedback_timeout"])
                ),
            )
            for i, s in enumerate(stats)
        ]
        issues = [
            f"{s['axis']} {'未收到反馈' if s['responses'] == 0 else '反馈超过100ms'}"
            for s in feedback
            if not s["fresh"]
        ]
        fresh = not issues
        now = time.monotonic()
        tx_hz = self.tx_rate.update(
            sum(getattr(s, "commands_sent", 0) for s in stats), now
        )
        rx_hz = self.rx_rate.update(sum(s.responses for s in stats), now)
        statuses, bus = drv.get_health()
        # 实际错误用枚举值判断，避免依赖库的显示文案。
        motors = list(arm.get_motors()) + [gripper.get_motor()]
        import openarm_can as oa

        codes = [_motor_error_value(m.get_error_code()) for m in motors]
        disabled_code = _motor_error_value(oa.MotorError.DISABLED)
        enabled_code = _motor_error_value(oa.MotorError.ENABLED)
        unconfirmed = [
            feedback[i]["axis"]
            for i, code in enumerate(codes)
            if not feedback[i]["fresh"] or code != disabled_code
        ]
        hardware_enabled = any(
            code == enabled_code and feedback[i]["responses"] > 0
            for i, code in enumerate(codes)
        )
        errors = [
            f"{'J' + str(i + 1) if i < 7 else 'J8/夹爪'} {oa.motor_error_to_string(code)}"
            for i, code in enumerate(codes)
            if code not in (disabled_code, enabled_code)
        ]
        if (
            enabled
            and time.monotonic() - self.enabled_at > 0.2
            and disabled_code in codes
        ):
            errors.append("使能期间有电机失能")
        s = drv.latest_state
        finite = all(np.isfinite(s[k]).all() for k in ("qpos", "qvel", "qtorque"))
        with self.lock:
            self.state.update(
                online=bool(fresh and finite and bus["carrier"]),
                enabled=bool(enabled or hardware_enabled),
                control_enabled=enabled,
                disable_pending=bool(not enabled and unconfirmed),
                disable_confirmed=bool(not enabled and not unconfirmed),
                disable_unconfirmed_axes=unconfirmed,
                motor_codes=codes,
                hz=float(hz),
                can_tx_hz=tx_hz,
                can_rx_hz=rx_hz,
                q=s["qpos"][:7].tolist(),
                dq=s["qvel"][:7].tolist(),
                tau=s["qtorque"][:7].tolist(),
                temperature=s["tmos"][:7].tolist(),
                rotor_temperature=s["trotor"][:7].tolist(),
                opening=float(
                    np.clip(-s["qpos"][7] / GRIP_RAD * GRIP_OPEN_M, 0, GRIP_OPEN_M)
                ),
                safety=drv.safety_stop_reason
                or ("; ".join(errors) if errors else None),
                statuses=statuses,
                bus=bus,
                axis_feedback=feedback,
                feedback_issues=issues,
            )
            if fresh and finite:
                self.state["feedback_at"] = time.monotonic()
