import unittest
import numpy as np
import yaml
from scipy.spatial.transform import Rotation
from fastapi.testclient import TestClient
from console.motion import HOME, J, ROOT, SIDES, Motion, target
from console.app import app, robot
from console.gripper import Grasp, GripperFeedback


class Core(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = yaml.safe_load((ROOT / "config.yaml").read_text()) | dict(
            step=10, offset=[25, -10, 45]
        )
        cls.m = Motion(cls.cfg)

    def test_translation(self):
        for i, axis in enumerate("xyz"):
            for sign, scale in [("+", 0.01), ("-", -0.01)]:
                for s in SIDES:
                    q = self.m.plan(HOME, s, axis + sign, self.cfg)[-1]
                    p, r = self.m.pose(HOME, s)
                    a, b = self.m.pose(q, s)
                    np.testing.assert_allclose(a, p + np.eye(3)[i] * scale, atol=0.0002)
                    np.testing.assert_allclose(b, r, atol=0.001)
                    other = J["left" if s == "right" else "right"]
                    np.testing.assert_array_equal(q[other], HOME[other])

    def test_tilted_tcp(self):
        r = Rotation.from_euler("xyz", [25, 56, -15], degrees=True).as_matrix()
        p = np.array([0.4, 0.2, 0.1])
        o = np.array([0.015, 0.02, 0.09])
        a, b = target(p, r, o, "yawL")
        np.testing.assert_allclose(a + b @ o, p + r @ o)
        np.testing.assert_allclose(b[2], r[2])

    def test_yaw_path(self):
        o = np.array(self.cfg["offset"]) * 0.001
        for s in SIDES:
            p, r = self.m.pose(HOME, s)
            for name, deg in [("yawL", 15), ("yawR", -15)]:
                for q in self.m.plan(HOME, s, name, self.cfg):
                    a, b = self.m.pose(q, s)
                    np.testing.assert_allclose(a + b @ o, p + r @ o, atol=0.00025)
                np.testing.assert_allclose(
                    b,
                    Rotation.from_euler("z", deg, degrees=True).as_matrix() @ r,
                    atol=0.001,
                )

    def test_collision_and_limits(self):
        self.m.check(HOME)
        q = HOME.copy()
        q[:7] = [1.301, -0.1228, -1.079, 1.7292, -0.1033, 0.6164, 0.6571]
        with self.assertRaisesRegex(ValueError, "自碰撞"):
            self.m.check(q)
        q[0] = 4
        with self.assertRaisesRegex(ValueError, "硬限位"):
            self.m.check(q)
        q[0] = 3.49
        with self.assertRaisesRegex(ValueError, "软限位"):
            self.m.check(q)

    def test_grasp(self):
        fb = lambda frame, p: GripperFeedback(p, 0, 1, frame)
        g = Grasp(0, fb(0, -1), 0.6)
        for i in range(1, 9):
            g.update(i * 0.05, fb(i, -0.6))
        self.assertEqual(g.phase, "holding")
        for i in range(9, 15):
            g.update(i * 0.05, fb(i, -0.04))
        self.assertEqual((g.phase, g.target), ("lost", 0))

    def test_api(self):
        c = TestClient(app, client=("127.0.0.1", 80))
        self.assertFalse(c.get("/api/state").json()["enabled"])
        self.assertEqual(
            c.post("/api/command", json={"action": "x+", "side": "right"}).status_code,
            400,
        )
        with robot.busy:
            self.assertEqual(
                c.post("/api/command", json={"action": "left"}).status_code, 409
            )
        self.assertEqual(
            TestClient(app, client=("8.8.8.8", 80)).get("/").status_code, 403
        )
        self.assertEqual(
            TestClient(app, client=("192.168.1.5", 80)).get("/").status_code, 200
        )


class Continuous(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = yaml.safe_load((ROOT / "config.yaml").read_text())
        cls.m = Motion(cls.cfg)
        cls.q = np.hstack([np.r_[cls.cfg["observation"][s], 0.044] for s in SIDES])

    def test_park(self):
        end = self.m.plan(self.q, "right", "disable", self.cfg)[-1]
        np.testing.assert_allclose(end, np.tile([0, 0, 0, 0.02, 0, 0, 0, 0], 2))
        self.m.check(end)

    def test_probe(self):
        from console.jog import Servo, ramp, DT

        v = Servo(self.m, self.q, "right", self.cfg["offset"])
        start = v.tcp.copy()
        speed = 0.0
        for i in range(420):
            speed = ramp("z-", speed, 20, False)
            v.advance("z-", speed * DT, v.q)
        p, r = self.m.pose(v.q, "right")
        np.testing.assert_allclose(
            p + r @ v.offset - start, [0, 0, -0.1632], atol=0.0002
        )
        self.assertLess(r[2, 2], -0.7)
        np.testing.assert_array_equal(v.q[8:], self.q[8:])

    def test_pitch_j7_only(self):
        from console.jog import Servo, DT

        for side, sign in [("right", -1), ("left", 1)]:
            j = J[side].stop - 1
            for action, d in [("pitchDown", 1), ("pitchUp", -1)]:
                v = Servo(self.m, self.q, side, self.cfg["offset"])
                start = v.tcp.copy()
                z = v.r[2, 2]
                for i in range(20):
                    v.advance(action, DT * np.deg2rad(15), v.q)
                    expected = self.q.copy()
                    expected[j] += sign * d * np.deg2rad(0.3 * (i + 1))
                    np.testing.assert_allclose(v.q, expected, atol=1e-12)
                p, r = self.m.pose(v.q, side)
                self.assertLess(d * (r[2, 2] - z), 0)
                self.assertGreater(np.linalg.norm(p + r @ v.offset - start), 0.005)

    def test_pitch_limit(self):
        from console.jog import Servo

        q = self.q.copy()
        q[6] = self.m.soft[6, 1] - 0.001
        v = Servo(self.m, q, "right", self.cfg["offset"])
        with self.assertRaisesRegex(ValueError, "J7.*软限位"):
            v.advance("pitchUp", 0.005, q)
        np.testing.assert_array_equal(v.q, q)

    def test_yaw(self):
        from console.jog import Servo, DT

        for a, sign in [("yawL", 1), ("yawR", -1)]:
            v = Servo(self.m, HOME, "right", [15, 0, 30])
            start = v.tcp.copy()
            rot = v.r.copy()
            axis = np.array([0.0, 0.0, 1.0])
            for i in range(40):
                v.advance(a, DT * np.deg2rad(15), v.q)
            p, r = self.m.pose(v.q, "right")
            np.testing.assert_allclose(p + r @ v.offset, start, atol=0.0002)
            delta = Rotation.from_matrix(r @ rot.T).as_rotvec()
            np.testing.assert_allclose(delta, axis * sign * np.deg2rad(12), atol=0.001)

    def test_ramps(self):
        from console.jog import ramp

        for a, n, cap in [("z-", 25, 0.02), ("yawL", 20, np.deg2rad(15))]:
            speed = 0.0
            for i in range(n):
                speed = ramp(a, speed, 20, False)
                self.assertAlmostEqual(speed, (i + 1) * cap / n)
            for _ in range(8):
                speed = ramp(a, speed, 20, True)
            self.assertEqual(speed, 0)

    def test_gains(self):
        from console.driver import PRESETS, TEACH_GAINS

        for name, kp, kd in [
            ("soft", 70, 2.75),
            ("medium", 150, 2.8),
            ("high", 230, 2.7),
        ]:
            np.testing.assert_allclose(PRESETS[name][:, 0], [kp, kd])
        np.testing.assert_allclose(TEACH_GAINS[0], 0.5)

    def test_toggle_and_watchdog(self):
        import time
        from unittest.mock import patch
        from console.control import Controller

        c = Controller()
        for s in SIDES:
            c.arms[s].state.update(
                q=self.q[J[s]].tolist(),
                online=True,
                control_enabled=True,
                feedback_at=time.monotonic(),
            )
        jog = c.jog
        with patch.object(c.arms["right"], "stream") as sink:
            jog.toggle("z-", "right")
            for i in range(25):
                jog.tick(time.monotonic())
            self.assertAlmostEqual(jog.speed, 0.02)
            self.assertEqual(sink.call_count, 25)
            jog.toggle("x+", "right")
            for i in range(9):
                jog.tick(time.monotonic())
            self.assertEqual(jog.active, "x+")
            jog.toggle("x+", "right")
            jog.tick(time.monotonic())
            self.assertTrue(jog.idle.is_set())
            jog.toggle("z-", "right")
            jog.tick(time.monotonic())
            jog.tick(jog.deadline + 0.01)
            self.assertTrue(jog.idle.is_set())
            self.assertIn("12", jog.error)

    def test_stop_while_busy(self):
        c = TestClient(app, client=("127.0.0.1", 80))
        with robot.busy:
            self.assertEqual(c.post("/api/stop", json={}).status_code, 200)
            self.assertEqual(
                c.post("/api/jog", json={"side": "right", "action": "x+"}).status_code,
                409,
            )
