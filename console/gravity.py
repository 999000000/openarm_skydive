"""官方 v1 重力 + 官方 teleop tanh 摩擦；每控制线程独享 MjData。"""

import mujoco
import numpy as np
from pathlib import Path
import hashlib

FC = np.array([0.306, 0.306, 0.40, 0.166, 0.050, 0.083, 0.172])
K = np.array([28.417, 28.417, 29.065, 130.038, 151.771, 242.287, 7.888])
FV = np.array([0.063, 0.063, 0.604, 0.813, 0.029, 0.072, 0.084])


class GravityModel:
    def __init__(self, xml):
        self.xml = str(Path(xml).resolve())
        self.sha256 = hashlib.sha256(Path(self.xml).read_bytes()).hexdigest()
        self.model = mujoco.MjModel.from_xml_path(str(xml))
        self.data = mujoco.MjData(self.model)
        self.indices = {}
        for side in ("left", "right"):
            ids = [self.model.joint(f"openarm_{side}_joint{i}").id for i in range(1, 8)]
            self.indices[side] = (
                self.model.jnt_qposadr[ids],
                self.model.jnt_dofadr[ids],
            )

    def gravity(self, side, q):
        qa, da = self.indices[side]
        self.data.qpos[qa] = q
        self.data.qvel[:] = 0
        mujoco.mj_forward(self.model, self.data)
        return self.data.qfrc_bias[da].copy()

    @staticmethod
    def friction(velocity):
        v = np.asarray(velocity, float)[:7]
        return FC * np.tanh(0.1 * K * v) + FV * v


class Feedforward:
    """保持时不助推编码器速度噪声；运动时保留官方tanh并平滑限幅。"""

    DEADBAND = np.array([0.03, 0.03, 0.01, 0.01, 0.02, 0.02, 0.02])

    def __init__(self):
        self.g = None
        self.f = np.zeros(7)

    def update(self, gravity, velocity, target_velocity, dt, friction=True, fresh=True):
        dt = float(np.clip(dt, 0.001, 0.02))
        raw = np.asarray(gravity, float)
        self.g = (
            raw.copy()
            if self.g is None
            else self.g + (-np.expm1(-dt / 0.04)) * (raw - self.g)
        )
        v = np.asarray(velocity, float)
        intended = np.abs(target_velocity) > 0.01
        ramp = np.clip((np.abs(v) - self.DEADBAND) / (2 * self.DEADBAND), 0, 1)
        weight = ramp * ramp * (3 - 2 * ramp)
        target = np.clip(GravityModel.friction(v), -3, 3) * weight
        target = np.where(intended & fresh & friction, target, 0.0)
        # 没有目标运动时立即撤去助力，避免静止时的正反馈漂移。
        self.f = np.where(target == 0, 0.0, self.f)
        self.f += np.clip(
            (-np.expm1(-dt / 0.04)) * (target - self.f), -10 * dt, 10 * dt
        )
        return self.g.copy(), self.f.copy()
