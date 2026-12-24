"""EGL 创建、渲染和销毁在同一线程；多浏览器共享 latest-only JPEG。"""

import queue
import threading
import time
import cv2
import mujoco
import numpy as np
from .scene import load_scene
from .motion import SIDES


class FrameRenderer:
    def __init__(self, cfg, snapshot, log):
        self.cfg, self.snapshot, self.log = cfg, snapshot, log
        self.lock = threading.Lock()
        self.frame = None
        self.sequence = 0
        self.error = None
        self.fps = 0.0
        self.commands = queue.Queue(maxsize=32)
        self.stop_event = threading.Event()
        self.ready = threading.Event()

    def start(self):
        self.thread = threading.Thread(target=self._run, name="MuJoCo-EGL", daemon=True)
        self.thread.start()

    def close(self):
        self.stop_event.set()
        if hasattr(self, "thread"):
            self.thread.join(4)

    def latest(self):
        with self.lock:
            return self.sequence, self.frame

    def camera(self, cmd):
        if cmd.get("action") not in ("reset", "rotate", "pan", "zoom"):
            raise ValueError("未知视角操作")
        if any(not np.isfinite(float(cmd.get(k, 0))) for k in ("dx", "dy", "delta")):
            raise ValueError("相机参数必须为有限数")
        try:
            self.commands.put_nowait(cmd)
        except queue.Full:
            pass

    @staticmethod
    def reset_camera(cam):
        cam.lookat[:] = [0.0, 0.0, 0.34]
        cam.distance, cam.azimuth, cam.elevation = 1.55, 135.0, -18.0

    def _run(self):
        renderer = None
        try:
            cfg = self.cfg["render"]
            model, data = load_scene(
                self.cfg["model"]["xml"], cfg["width"], cfg["height"]
            )
            camera = mujoco.MjvCamera()
            self.reset_camera(camera)
            opt = mujoco.MjvOption()
            opt.geomgroup[3] = 0
            opt.sitegroup[:] = 0
            renderer = mujoco.Renderer(model, height=cfg["height"], width=cfg["width"])
            while not self.stop_event.is_set():
                started = time.monotonic()
                state = self.snapshot()
                for side in SIDES:
                    a = state["arms"][side]
                    for i, q in enumerate(a["q"], 1):
                        data.qpos[model.joint(f"openarm_{side}_joint{i}").qposadr] = q
                    for i in (1, 2):
                        data.qpos[
                            model.joint(f"openarm_{side}_finger_joint{i}").qposadr
                        ] = a["opening"]
                mujoco.mj_forward(model, data)
                while not self.commands.empty():
                    c = self.commands.get_nowait()
                    action = c["action"]
                    if action == "reset":
                        self.reset_camera(camera)
                    elif action == "rotate":
                        camera.azimuth += (
                            np.clip(float(c.get("dx", 0)), -200, 200) * 0.3
                        )
                        camera.elevation = np.clip(
                            camera.elevation + float(c.get("dy", 0)) * 0.3, -89, 0
                        )
                    elif action == "pan":
                        az = np.deg2rad(camera.azimuth)
                        right = np.array([-np.sin(az), np.cos(az), 0])
                        camera.lookat[:] += (
                            camera.distance
                            * 0.001
                            * (
                                -float(c.get("dx", 0)) * right
                                + float(c.get("dy", 0)) * np.array([0, 0, 1])
                            )
                        )
                    elif action == "zoom":
                        camera.distance = np.clip(
                            camera.distance
                            * np.exp(np.clip(float(c.get("delta", 0)) * 0.001, -1, 1)),
                            0.3,
                            5.0,
                        )
                renderer.update_scene(data, camera=camera, scene_option=opt)
                scene = renderer.scene
                scene.flags[mujoco.mjtRndFlag.mjRND_SKYBOX] = 1
                side = state["side"]
                tcp = data.body(f"openarm_{side}_hand_tcp")
                pos = (
                    tcp.xpos
                    + tcp.xmat.reshape(3, 3) @ np.asarray(state["offset"]) * 0.001
                )
                rot = data.site("arm_origin").xmat.reshape(3, 3)
                active = True
                for axis, color in enumerate(
                    (
                        (1.0, 0.05, 0.05, 1.0),
                        (0.03, 0.9, 0.24, 1.0),
                        (0.06, 0.35, 1.0, 1.0),
                    )
                ):
                    if scene.ngeom >= scene.maxgeom:
                        break
                    geom = scene.geoms[scene.ngeom]
                    mujoco.mjv_initGeom(
                        geom,
                        mujoco.mjtGeom.mjGEOM_ARROW,
                        np.zeros(3),
                        np.zeros(3),
                        np.eye(3).ravel(),
                        np.array(color if active else (*color[:3], 0.6)),
                    )
                    mujoco.mjv_connector(
                        geom,
                        mujoco.mjtGeom.mjGEOM_ARROW,
                        0.011,
                        pos,
                        pos + rot[:, axis] * 0.14,
                    )
                    self._finish_marker(scene, geom)
                rgb = renderer.render()
                ok, jpeg = cv2.imencode(
                    ".jpg",
                    cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR),
                    [cv2.IMWRITE_JPEG_QUALITY, cfg["jpeg_quality"]],
                )
                if not ok:
                    raise RuntimeError("JPEG 编码失败")
                with self.lock:
                    self.frame = jpeg.tobytes()
                    self.sequence += 1
                    self.fps = 1 / max(time.monotonic() - started, 1 / cfg["fps"])
                self.ready.set()
                self.stop_event.wait(
                    max(0, 1 / cfg["fps"] - (time.monotonic() - started))
                )
        except Exception as exc:
            self.error = f"{type(exc).__name__}: {exc}"
            self.log(f"EGL 渲染不可用：{self.error}")
            self.ready.set()
        finally:
            if renderer is not None:
                renderer.close()

    @staticmethod
    def _finish_marker(scene, geom):
        geom.category = int(mujoco.mjtCatBit.mjCAT_DECOR)
        geom.objtype = int(mujoco.mjtObj.mjOBJ_UNKNOWN)
        geom.objid = -1
        geom.segid = -1
        geom.matid = -1
        geom.texid = -1
        geom.texcoord = 0
        # 目标轴以颜色亮度区分离合状态，使用不透明物体确保深度排序稳定。
        intensity = float(geom.rgba[3])
        geom.rgba[:3] = np.asarray(geom.rgba[:3]) * intensity + 0.65 * (1 - intensity)
        geom.rgba[3] = 1.0
        geom.transparent = 0
        scene.geomorder[scene.ngeom] = scene.ngeom
        scene.ngeom += 1
