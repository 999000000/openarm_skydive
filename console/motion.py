from pathlib import Path
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation
from openarm_control import Kinematics, IKParams
from openarm_control.config import ArmSetup
from openarm_driver import Config

ROOT = Path(__file__).resolve().parents[1]
XML = str(ROOT / "assets/openarm_mujoco/v1/openarm_bimanual.xml")
SIDES = ("right", "left")
J = {s: slice(i * 8, i * 8 + 7) for i, s in enumerate(SIDES)}
HOME = np.tile([0.0, 0, 0, np.pi / 2, 0, 0, 0, 0.044], 2)


def target(p, r, offset, action, fraction=1.0):
    tcp = p + r @ offset
    if isinstance(action, str):
        angle = {"yawL": 15, "yawR": -15}[action]
        r = Rotation.from_euler("z", angle * fraction, degrees=True).as_matrix() @ r
    else:
        tcp = tcp + np.asarray(action) * fraction
    return tcp - r @ offset, r


class FeedbackPose:
    def __init__(self, model):
        self.m = model
        self.d = mj.MjData(model)

    def forward(self, q):
        self.d.qpos[:] = np.r_[q[8:], q[15], q[:8], q[7]]
        mj.mj_forward(self.m, self.d)

    def pose(self, q, s):
        self.forward(q)
        b = self.d.body(f"openarm_{s}_hand_tcp")
        origin = self.d.site("arm_origin")
        a = origin.xmat.reshape(3, 3).T
        return a @ (b.xpos - origin.xpos), a @ b.xmat.reshape(3, 3)


class Motion(FeedbackPose):
    def __init__(self, cfg):
        setup = ArmSetup.from_args(
            xml=XML,
            mode="bimanual",
            frame_right="openarm_right_hand_tcp",
            frame_left="openarm_left_hand_tcp",
            frame_type_right="body",
            frame_type_left="body",
            keyframe="home",
            origin_frame="arm_origin",
            origin_frame_type="site",
        )
        self.kin = Kinematics(
            setup,
            IKParams(
                joint_braking_distance=0.06,
                nullspace_cost=0.1,
                dt=0.04,
                max_iters=5,
                orientation_cost=4.0,
                lm_damping=0.02,
                damping=0.1,
                velocity_limits={
                    f"openarm_{s}_joint{i}": 2.0 for s in SIDES for i in range(1, 8)
                },
            ),
        )
        m = mj.MjModel.from_xml_path(XML)
        super().__init__(m)
        self.idx = np.array(
            [m.joint(f"openarm_{s}_joint{i}").id for s in SIDES for i in range(1, 8)]
        )
        self.hard = m.jnt_range[self.idx]
        driver = Config(cfg["hardware"]["config"])
        limits = np.vstack([driver.get_joint_limits(s + "_arm")[:7] for s in SIDES])
        self.soft = (
            np.column_stack(
                (
                    np.maximum(self.hard[:, 0], limits[:, 0]),
                    np.minimum(self.hard[:, 1], limits[:, 1]),
                )
            )
            + np.array([1, -1]) * cfg["soft_margin"]
        )
        self.park = np.clip(
            np.zeros(14), self.soft[:, 0] + 0.01, self.soft[:, 1] - 0.01
        ).reshape(2, 7)

    def check(self, q):
        if not np.isfinite(q).all():
            raise ValueError("关节目标无效")
        angles = np.r_[q[:7], q[8:15]]
        for kind, limits in [("硬", self.hard), ("软", self.soft)]:
            bad = np.flatnonzero((angles < limits[:, 0]) | (angles > limits[:, 1]))
            if bad.size:
                i = bad[0]
                raise ValueError(f"{'右左'[i // 7]}臂 J{i % 7 + 1} 超出{kind}限位")
        self.forward(q)
        mj.mj_collision(self.m, self.d)
        # MJCF 的 exclude 和 MuJoCo 的 parent filter 已过滤合法相邻连杆。
        for c in self.d.contact:
            ids = self.m.geom_bodyid[c.geom]
            names = [self.m.body(i).name for i in ids]
            if any(
                all(
                    n.startswith("openarm_" + s + "_") and n.endswith("_finger")
                    for n in names
                )
                for s in SIDES
            ):
                continue
            if c.dist <= 0:
                raise ValueError(
                    "自碰撞 · " + " / ".join(n.replace("openarm_", "") for n in names)
                )

    def segment(self, q, end):
        self.check(end)
        count = max(1, int(np.ceil(np.max(abs(end - q)) / 0.012)))
        for i in range(1, count):
            self.check(q + (end - q) * i / count)

    def plan(self, q, s, action, cfg):
        path = [q.copy()]
        if action in ("home", "disable", "open", "grasp"):
            end = q.copy()
            if action == "disable":
                for arm in SIDES:
                    end[J[arm]] = self.park[SIDES.index(arm)]
                    end[J[arm].stop] = 0.0
            elif action == "home":
                if not cfg["observation"]:
                    raise ValueError("请先保存观察位")
                end[J[s]] = cfg["observation"][s]
            else:
                end[J[s].stop] = 0.044 if action == "open" else 0.0
            self.segment(q, end)
            return [q, end]
        p, r = self.pose(q, s)
        offset = np.asarray(cfg["offset"]) * 0.001
        if action in ("yawL", "yawR"):
            n = 10
        else:
            n = int(np.ceil(cfg["step"] / 5))
            action = (
                np.eye(3)["xyz".index(action[0])]
                * (1 if action[1] == "+" else -1)
                * cfg["step"]
                * 0.001
            )
        kin = self.kin
        kin.sync(q)
        for arm in SIDES:
            kin.set_gripper(arm, float(q[J[arm].stop]))
        for arm, pose in zip(SIDES, kin.fk_bimanual(q[:8], q[8:])):
            kin.set_target(arm, pose.copy())
        cur = q.copy()
        for i in range(1, n + 1):
            pos, rot = target(p, r, offset, action, i / n)
            goal = np.r_[pos, np.roll(Rotation.from_matrix(rot).as_quat(), 1)]
            for _ in range(16):
                kin.update_measured_state(cur)
                kin.set_target(s, goal)
                result = kin.solve()
                if result is None:
                    raise ValueError("IK 无解")
                cur[J[s]] = result[J[s]]
                self.check(cur)
                a, b = self.pose(cur, s)
                if (
                    np.linalg.norm(a - pos) < 0.00015
                    and Rotation.from_matrix(b.T @ rot).magnitude() < 0.001
                ):
                    break
            else:
                raise ValueError("IK 未收敛，目标不可达或接近限位")
            self.segment(path[-1], cur)
            path.append(cur.copy())
        return path
