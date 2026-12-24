"""三路相机插件、V4L2 USB/ZED扫描、稳定物理口绑定与RGB/JPEG双缓存。"""

from abc import ABC, abstractmethod
import copy
from pathlib import Path
import re
import subprocess
import threading
import time
import cv2
import numpy as np

CAMERAS = ("global", "right_wrist", "left_wrist")


def source_shape(cfg):
    return (cfg["height"], cfg["width"], 3)


BACKENDS = {}
ALIASES = {"left": "left_wrist", "right": "right_wrist"}


def rotate_rgb(rgb, rotation):
    rotations = {
        90: cv2.ROTATE_90_CLOCKWISE,
        180: cv2.ROTATE_180,
        270: cv2.ROTATE_90_COUNTERCLOCKWISE,
    }
    return cv2.rotate(rgb, rotations[rotation]) if rotation else rgb


def register_backend(name, cls):
    BACKENDS[name] = cls


class CameraSource(ABC):
    @abstractmethod
    def open(self, config): ...
    @abstractmethod
    def read(self): ...  # RGB uint8
    @abstractmethod
    def close(self): ...


def camera_eye(config):
    eye = config.get("eye", "left")
    if eye not in ("left", "right", "sbs"):
        raise ValueError("eye 仅允许 left/right/sbs")
    return eye


class OpenCVCameraSource(CameraSource):
    def _open_v4l2(self, config, codec, width):
        device = config.get("device")
        if not device:
            raise ValueError("未配置相机物理口")
        self.cap = cv2.VideoCapture(str(device), cv2.CAP_V4L2)
        if not self.cap.isOpened():
            self.close()
            raise RuntimeError(f"{device} 无法打开")
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*codec))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, config["height"])
        self.cap.set(cv2.CAP_PROP_FPS, config["fps"])
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 2)

    def open(self, config):
        self._open_v4l2(config, "MJPG", config["width"])
        try:
            subprocess.run(
                [
                    "v4l2-ctl",
                    "--device",
                    str(config["device"]),
                    "--set-ctrl=exposure_dynamic_framerate=0",
                ],
                capture_output=True,
                timeout=1,
            )
        except (OSError, subprocess.TimeoutExpired):
            pass
        fourcc = int(self.cap.get(cv2.CAP_PROP_FOURCC))
        if fourcc != cv2.VideoWriter_fourcc(*"MJPG"):
            self.close()
            raise RuntimeError("设备未协商为MJPG，拒绝以YUYV挤占共享USB总线")
        self.actual = dict(
            width=int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
            height=int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)),
            fps=self.cap.get(cv2.CAP_PROP_FPS),
            format="MJPG",
        )
        return self.actual

    def read(self):
        ok, bgr = self.cap.read()
        if not ok:
            raise RuntimeError("相机断流，未收到图像")
        return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)

    def close(self):
        if getattr(self, "cap", None) is not None:
            self.cap.release()
            self.cap = None


class ZedUVCCameraSource(OpenCVCameraSource):
    def open(self, config):
        self.eye = camera_eye(config)
        self._open_v4l2(config, "YUYV", 2 * config["width"])
        if int(self.cap.get(cv2.CAP_PROP_FOURCC)) != cv2.VideoWriter_fourcc(*"YUYV"):
            self.close()
            raise RuntimeError("ZED 未协商为 YUYV")
        raw_w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        raw_h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        if raw_w <= 0 or raw_w % 2 or raw_h <= 0:
            self.close()
            raise RuntimeError("ZED 双目拼接尺寸无效")
        self.raw_shape = (raw_h, raw_w, 3)
        self.actual = dict(
            width=raw_w if self.eye == "sbs" else raw_w // 2,
            height=raw_h,
            fps=self.cap.get(cv2.CAP_PROP_FPS),
            format="YUYV",
            eye=self.eye,
        )
        return self.actual

    def read(self):
        rgb = super().read()
        if rgb.shape != self.raw_shape:
            raise RuntimeError(f"ZED 拼接帧尺寸异常 {rgb.shape}，预期 {self.raw_shape}")
        mid = rgb.shape[1] // 2
        if self.eye == "left":
            return rgb[:, :mid]
        if self.eye == "right":
            return rgb[:, mid:]
        return rgb


class UnavailableCameraSource(CameraSource):
    def open(self, config):
        raise RuntimeError(f"{config['backend']}插件未安装，请注册对应CameraSource后端")

    def read(self):
        raise RuntimeError("相机插件未安装")

    def close(self):
        pass


register_backend("usb", OpenCVCameraSource)
register_backend("zed", ZedUVCCameraSource)
for _name in ("realsense", "orbbec"):
    register_backend(_name, UnavailableCameraSource)


def parse_mjpg_modes(output):
    return _parse_modes(output, "MJPG")


def _parse_modes(output, pixel_format):
    modes = []
    matched = False
    size = None
    for line in output.splitlines():
        codec = re.search(r"\[\d+\]:\s+'([^']+)'", line)
        if codec:
            matched = codec[1] == pixel_format
            size = None
        if not matched:
            continue
        found = re.search(r"Size:\s+Discrete\s+(\d+)x(\d+)", line)
        if "Size:" in line:
            size = None
        if found:
            width, height = map(int, found.groups())
            if pixel_format == "YUYV":
                if width % 2:
                    continue
                width //= 2
            size = (width, height)
        fps = re.search(r"\(([\d.]+) fps\)", line)
        if fps and size:
            mode = dict(width=size[0], height=size[1], fps=round(float(fps[1]), 3))
            if mode not in modes:
                modes.append(mode)
    return modes


def scan_devices(dev_root="/dev"):
    root = Path(dev_root)
    bindings = {}
    for p in sorted((root / "v4l/by-path").glob("*")):
        if p.is_symlink():
            bindings.setdefault(str(p.resolve()), str(p))
    devices = []
    errors = []
    for node in sorted(root.glob("video*")):
        try:
            info = subprocess.run(
                ["v4l2-ctl", "--device", str(node), "--all"],
                capture_output=True,
                text=True,
                timeout=3,
            )
            # 非图像metadata节点即便有video编号也不列入。
            caps = info.stdout.rsplit("Device Caps", 1)[-1].split("Priority:", 1)[0]
            if info.returncode or "Video Capture" not in caps:
                continue
            fmt = subprocess.run(
                ["v4l2-ctl", "--device", str(node), "--list-formats-ext"],
                capture_output=True,
                text=True,
                timeout=3,
            )
            zed = bool(
                re.search(r"^\s*Card type\s*:[^\n]*ZED", info.stdout, re.I | re.M)
            )
            modes = _parse_modes(fmt.stdout, "YUYV" if zed else "MJPG")
            if not modes:
                continue
            device = bindings.get(str(node.resolve()), str(node))
            devices.append(
                dict(
                    device=device,
                    node=str(node),
                    backend="zed" if zed else "usb",
                    label="ZED" if zed else "USB",
                    stable=device.startswith(str(root / "v4l/by-path")),
                    modes=modes,
                )
            )
        except FileNotFoundError:
            errors.append("未安装v4l2-ctl，请安装v4l-utils后重新扫描")
            break
        except subprocess.TimeoutExpired:
            errors.append(f"{node} 探测超时")
    return dict(
        devices=devices,
        errors=errors,
        backends=[
            dict(id=n, available=c is not UnavailableCameraSource)
            for n, c in BACKENDS.items()
        ],
    )


class CameraPreviews:
    def __init__(self, config=None):
        self.lock = threading.RLock()
        self.lifecycle = threading.Lock()
        self.workers = {}
        self.frames = {}
        self.errors = {}
        self.actual = {}
        self.rates = {}
        self.warnings = {}
        self.config = {
            name: (
                dict(
                    backend="usb",
                    device=None,
                    width=640,
                    height=480,
                    fps=30,
                    rotation=0,
                    eye="left",
                )
                | ((config or {}).get(name) or {})
            )
            for name in CAMERAS
        }
        self.scan_result = dict(
            devices=[],
            errors=[],
            backends=[
                dict(id=n, available=c is not UnavailableCameraSource)
                for n, c in BACKENDS.items()
            ],
        )

    def scan(self):
        result = scan_devices()
        with self.lock:
            self.scan_result = result
        return result

    def configure(self, devices):
        with self.lifecycle:
            updated = copy.deepcopy(self.config)
            assigned = set()
            if set(devices) - set(CAMERAS) - set(ALIASES):
                raise ValueError("未知相机")
            for key, value in devices.items():
                name = ALIASES.get(key, key)
                if value is None or value == "":
                    value = {"device": None}
                if not isinstance(value, dict):
                    raise ValueError(
                        "请使用相机backend/device/width/height/fps配置对象"
                    )
                if "device" in value:
                    assigned.add(name)
                if set(value) - {
                    "backend",
                    "device",
                    "width",
                    "height",
                    "fps",
                    "rotation",
                    "eye",
                }:
                    raise ValueError("未知相机配置项")
                if value.get("device"):
                    # 单路选择已占用的物理口时，视角与采集模式随设备换位。
                    for old in self.config.values():
                        if old["device"] == value["device"]:
                            updated[name] = old.copy()
                            break
                updated[name].update(value)
                cfg = updated[name]
                camera_eye(cfg)
                if (
                    isinstance(cfg["rotation"], bool)
                    or not isinstance(cfg["rotation"], int)
                    or cfg["rotation"] not in (0, 90, 180, 270)
                ):
                    raise ValueError("旋转角度仅允许0/90/180/270")
                if cfg["backend"] not in BACKENDS:
                    raise ValueError("未知相机后端")
                if not all(
                    isinstance(cfg[k], (int, float))
                    and np.isfinite(cfg[k])
                    and low <= cfg[k] <= high
                    for k, low, high in [
                        ("width", 16, 4096),
                        ("height", 16, 4096),
                        ("fps", 1, 120),
                    ]
                ):
                    raise ValueError("相机分辨率/FPS超出范围")
                if cfg["device"] is not None and not isinstance(cfg["device"], str):
                    raise ValueError("相机设备须为稳定物理路径")
            requested = {ALIASES.get(key, key) for key in devices}
            identity = lambda device: str(Path(device).resolve()) if device else None
            usb_ports = {
                identity(d["device"])
                for d in self.scan_result["devices"]
                if d.get("backend") == "usb"
            }
            for name in requested:
                cfg = updated[name]
                if cfg["backend"] == "zed" and identity(cfg["device"]) in usb_ports:
                    raise ValueError("普通 USB 相机仅允许 MJPG，不能使用 ZED 后端")
            targets = [
                identity(updated[n]["device"]) for n in assigned if updated[n]["device"]
            ]
            if len(set(targets)) != len(targets):
                raise ValueError("三路相机必须绑定不同物理设备")
            freed = [
                self.config[n].copy()
                for n in CAMERAS
                if n in assigned and identity(self.config[n]["device"]) not in targets
            ]
            affected = set(requested)
            for name in CAMERAS:
                if (
                    name not in assigned
                    and updated[name]["device"]
                    and identity(updated[name]["device"]) in targets
                ):
                    if freed:
                        updated[name] = freed.pop(0)
                    else:
                        updated[name]["device"] = None
                    affected.add(name)
            # 先释放全部受影响的设备，再启动，避免互换时同时打开同一物理口。
            for name in affected:
                self._close_one(name)
            for name in affected:
                with self.lock:
                    self.config[name] = updated[name]
                    self.errors[name] = (
                        "未配置相机" if not updated[name].get("device") else "正在打开"
                    )
                if updated[name].get("device"):
                    event = threading.Event()
                    thread = threading.Thread(
                        target=self._run,
                        args=(name, updated[name], event),
                        daemon=True,
                        name=f"camera-{name}",
                    )
                    self.workers[name] = (event, thread)
                    thread.start()

    def _run(self, name, cfg, event):
        source = BACKENDS[cfg["backend"]]()
        last_preview = 0.0
        last_frame = None
        rate = 0.0
        try:
            negotiated = dict(source.open(cfg))
            actual = negotiated.copy()
            expected = source_shape(cfg)
            requested = dict(height=expected[0], width=expected[1], fps=cfg["fps"])
            warning = []
            for k in ("width", "height", "fps"):
                if abs(float(negotiated.get(k, 0)) - requested[k]) > 0.5:
                    warning.append(f"{k}请求{requested[k]}，实际{actual.get(k)}")
            actual.update(
                source_width=negotiated["width"],
                source_height=negotiated["height"],
                rotation=cfg["rotation"],
            )
            if cfg["rotation"] in (90, 270):
                actual["width"], actual["height"] = actual["height"], actual["width"]
            with self.lock:
                self.actual[name] = actual
                self.warnings[name] = "；".join(warning)
            while not event.is_set():
                started = time.monotonic()
                frame = source.read()
                read_duration = time.monotonic() - started
                rgb = np.array(frame, dtype=np.uint8, copy=True, order="C")
                if rgb.shape != expected:
                    raise RuntimeError(
                        f"实际图像{rgb.shape}与配置不符，请按协商分辨率重新应用"
                    )
                rgb = rotate_rgb(rgb, cfg["rotation"])
                rgb.setflags(write=False)
                if last_frame is not None:
                    rate = 0.8 * rate + 0.2 / max(started - last_frame, 1e-6)
                last_frame = started
                jpeg = None
                if started - last_preview >= 1 / 12:
                    ok, data = cv2.imencode(
                        ".jpg",
                        cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR),
                        [cv2.IMWRITE_JPEG_QUALITY, 75],
                    )
                    if ok:
                        jpeg = data.tobytes()
                        last_preview = started
                with self.lock:
                    old = self.frames.get(name, {})
                    self.frames[name] = dict(
                        timestamp=started, rgb=rgb, jpeg=jpeg or old.get("jpeg")
                    )
                    self.errors[name] = None
                    self.rates[name] = rate
                if read_duration < 0.002:
                    event.wait(max(0, 1 / cfg["fps"] - (time.monotonic() - started)))
        except Exception as exc:
            with self.lock:
                self.errors[name] = str(exc)
        finally:
            source.close()

    def capture(self, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            missing = [
                name
                for name in CAMERAS
                if name not in self.workers
                or name not in self.frames
                or not 0 <= now - self.frames[name]["timestamp"] < 0.5
                or self.errors.get(name)
            ]
            if missing:
                raise ValueError("三机未就绪/断流：" + ", ".join(missing))
            return {
                name: (self.frames[name]["timestamp"], self.frames[name]["rgb"])
                for name in CAMERAS
            }

    def latest(self, name):
        with self.lock:
            f = self.frames.get(ALIASES.get(name, name))
            return (
                f["jpeg"]
                if f
                and time.monotonic() - f["timestamp"] < 0.5
                and not self.errors.get(ALIASES.get(name, name))
                else None
            )

    def status(self):
        with self.lock:
            now = time.monotonic()
            values = {
                name: dict(
                    config=copy.deepcopy(self.config[name]),
                    actual=self.actual.get(name),
                    online=name in self.workers
                    and name in self.frames
                    and 0 <= now - self.frames[name]["timestamp"] < 0.5
                    and not self.errors.get(name),
                    fps=self.rates.get(name, 0.0),
                    age_s=now - self.frames[name]["timestamp"]
                    if name in self.frames
                    else None,
                    error=self.errors.get(name, "尚未应用"),
                    warning=self.warnings.get(name, ""),
                )
                for name in CAMERAS
            }
            return dict(
                cameras=values,
                ready=all(v["online"] for v in values.values()),
                scan=copy.deepcopy(self.scan_result),
            )

    def _close_one(self, name):
        worker = self.workers.pop(name, None)
        if worker:
            worker[0].set()
            worker[1].join(2)
        with self.lock:
            for cache in (self.frames, self.actual, self.warnings, self.rates):
                cache.pop(name, None)

    def close(self):
        with self.lifecycle:
            for name in list(self.workers):
                self._close_one(name)
