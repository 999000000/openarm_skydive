import asyncio
from contextlib import asynccontextmanager
import ipaddress
from fastapi import FastAPI, WebSocket, WebSocketDisconnect, HTTPException
from fastapi.responses import JSONResponse
from fastapi.staticfiles import StaticFiles
from .motion import ROOT, XML
from .control import Controller
from .cameras import CameraPreviews, CAMERAS
from .view import FrameRenderer

robot = Controller()
cams = CameraPreviews(robot.cfg["cameras"])
view = FrameRenderer(
    dict(render=robot.cfg["render"], model={"xml": XML}), robot.snapshot, print
)


@asynccontextmanager
async def lifespan(app):
    robot.jog.start()
    view.start()
    cams.configure(robot.cfg["cameras"])
    try:
        yield
    finally:
        robot.close()
        cams.close()
        view.close()


app = FastAPI(lifespan=lifespan, docs_url=None, redoc_url=None, openapi_url=None)
networks = [
    ipaddress.ip_network(n)
    for n in ("127.0.0.1/32", "::1/128", "10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16")
]


def allowed(host):
    try:
        return any(ipaddress.ip_address(host) in n for n in networks)
    except ValueError:
        return False


@app.middleware("http")
async def access(req, call_next):
    origin = req.headers.get("origin")
    if (
        not req.client
        or not allowed(req.client.host)
        or (origin and origin != "http://" + req.headers.get("host", ""))
    ):
        return JSONResponse({"detail": "拒绝访问"}, 403)
    if (
        req.method == "POST"
        and req.headers.get("content-type", "").split(";")[0] != "application/json"
    ):
        return JSONResponse({"detail": "仅接受 JSON"}, 415)
    return await call_next(req)


@app.get("/api/state")
def state():
    return robot.state() | dict(
        video={
            n: v["error"] or (None if v["online"] else "等待图像")
            for n, v in cams.status()["cameras"].items()
        }
        | {"twin": view.error}
    )


@app.get("/api/scan")
def scan():
    return cams.scan()


def camera(data):
    if data["action"] == "rotate":
        name = data.get("name")
        if name not in CAMERAS:
            raise ValueError("未知相机")
        with cams.lock:
            cams.config[name]["rotation"] = (cams.config[name]["rotation"] + 90) % 360
    else:
        mapping = data.get("cameras", {})
        if set(mapping) != set(CAMERAS):
            raise ValueError("请指定三路相机")
        devices = {d["device"]: d for d in cams.scan_result["devices"]}
        updates = {}
        for name, item in mapping.items():
            backend = "zed" if name == "global" else "usb"
            device = item.get("device") or None
            if device and (
                device not in devices or devices[device]["backend"] != backend
            ):
                raise ValueError("请扫描并选择匹配的物理口")
            updates[name] = dict(
                device=device, backend=backend, rotation=item["rotation"], eye="left"
            )
            if device:
                modes = devices[device]["modes"]
                updates[name].update(
                    min(
                        modes,
                        key=lambda m: (
                            abs(m["width"] - (1280 if backend == "zed" else 640))
                            + abs(m["height"] - (720 if backend == "zed" else 480))
                            + abs(m["fps"] - 30)
                        ),
                    )
                )
        cams.configure(updates)
    robot.save(cameras={n: c.copy() for n, c in cams.config.items()})
    return "相机配置已保存"


@app.post("/api/jog")
async def jog(data: dict):
    try:
        robot.jog.toggle(data.get("action"), data.get("side"))
    except ValueError as exc:
        raise HTTPException(409, str(exc)) from exc
    return robot.jog.status()


@app.post("/api/stop")
async def stop():
    robot.jog.stop()
    return robot.jog.status()


@app.post("/api/command")
def command(data: dict):
    if not robot.busy.acquire(False):
        raise HTTPException(409, "MOVING · 请等待")
    try:
        action = data.get("action")
        robot.jog.stop(wait=True)
        robot.jog.error = None
        robot.message = (
            camera(data)
            if action in ("rotate", "bind")
            else robot.execute(action, data)
        )
        return dict(message=robot.message)
    except Exception as e:
        robot.message = str(e)
        raise HTTPException(400, str(e)) from e
    finally:
        robot.busy.release()


@app.post("/api/view")
def change(data: dict):
    view.camera(data)
    return True


@app.websocket("/ws/{name}")
async def stream(ws: WebSocket, name: str):
    if (
        not ws.client
        or not allowed(ws.client.host)
        or name not in (*CAMERAS, "twin")
        or ws.headers.get("origin")
        not in (None, "http://" + ws.headers.get("host", ""))
    ):
        await ws.close(1008)
        return
    await ws.accept()
    last = None
    disconnected = asyncio.create_task(ws.receive())
    try:
        while not disconnected.done():
            frame = view.latest()[1] if name == "twin" else cams.latest(name)
            if frame and frame is not last:
                await ws.send_bytes(frame)
                last = frame
            await asyncio.sleep(0.035)
    except (WebSocketDisconnect, OSError):
        pass
    finally:
        disconnected.cancel()


app.mount("/", StaticFiles(directory=ROOT / "static", html=True))
