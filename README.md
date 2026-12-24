# OpenArm Skydive Console

**OpenArm v1.0 双臂真机的掌机风格网页控制台** —— 专为配合桌面视觉代理（如 OpenAI Skydive）或浏览器遥操完成抓取与堆叠任务而设计，基于 SocketCAN 直连真机，无需 ROS 2，开箱即用。

A handheld-console-style web controller for the **OpenArm v1.0** bimanual robotic arm, built for browser-based teleoperation and real-time computer-use agents (such as OpenAI Skydive). Connects directly over SocketCAN with no ROS 2 required.

![OpenArm Skydive Console UI](docs/console_ui.png)

---

## 核心特性

- **掌机手柄风格网页界面（纯原生 HTML/CSS/JS，零构建、离线可用）**：
  - 左侧青蓝握把：世界系 `±X / ±Y` 十字方向键 + 中央红色 `■ 停` 急刹键 + `L · Yaw 左转` + `J7 低头/抬头` + `回到观察位`。
  - 中央 2×2 实时大屏：**ZED 左目全局相机** + **MuJoCo 3D 数字孪生**（实时显示红 `+X` / 绿 `+Y` / 蓝 `+Z` 坐标轴与 TCP 位置）+ **右腕 / 左腕 USB 相机**（每路支持 `↻ 90°` 旋转）。
  - 右侧珊瑚红握把：`R · Yaw 右转` + `左臂 / 右臂` 实时切换 + ABXY 彩色大圆键（`+Z 升 / -Z 降 / 张开夹爪 / 智能抓取 60%`）+ 智能抓取状态指示灯。
  - 底部可折叠 **「人工设置栏」**：隔离双臂连接/使能/失能、零重力拖动、保存观察位、刚度/速度/摩擦/TCP 偏移与相机绑定，任务中折叠以防止 AI 误触。
- **50Hz 连续匀速伺服 + 斜夹自适应低头**：
  - 方向与旋转键采用 Toggle 模式：点一下缓加速（约 0.5s 升至默认 `20 mm/s`，可调 `5–60 mm/s`），再点原键或按 `■ 停` 平滑刹停，内置 12 秒单次防呆看门狗。
  - 支持**工具系 3D TCP 偏移 `(dx, dy, dz)`**，任意倾斜抓取姿态下 `Yaw` 绕 TCP 处世界竖直 Z 轴原地旋转；向下移动（`-Z`）时自动放松俯仰约束，避免腕部撞限位卡死。
- **100Hz CAN-FD 底层控制与安全保护**：
  - 内置官方 OpenArm v1 MuJoCo 模型（`assets/openarm_mujoco/v1/`），提供重力前馈、三档刚度（`soft / medium / high`）渐变切换、静止自动撤回的摩擦补偿、双臂零重力拖动与回全零位合爪失能。
  - 复用电流限幅 **智能抓取状态机**（60% 电流上限，实时反馈 `open / closing / holding / empty / lost`）。
  - 每次运动前执行 URDF/MJCF 软硬限位与 MuJoCo 双臂自碰撞预检，并带有 `0.08 rad` 关节跟踪滞后自动停机保护。
- **跨机局域网直连**：
  - Ubuntu 端连真机与相机并监听 `0.0.0.0:8000`（仅允许本机及局域网私网 IP 访问）；Windows 端浏览器直接打开即可配合 Skydive 操控。

---

## 安全须知（上真机前必读）

1. **手边常备硬件物理急停**：本控制台不提供软件断电面板；CAN 断线或主机异常时电机可能保持最后指令，必须依赖物理急停切断动力。
2. **首次部署先核对左右臂接口**：连接双臂后（先不要点使能），用手轻动右臂，确认 3D 数字孪生中同步运动的是右臂；如相反请调整 `config.yaml` 中的 `hardware.right / left` 或互换 CAN 接口。
3. **新机器从中等刚度开始**：默认 `config.yaml` 使用 `stiffness: medium`，确认稳定后再按需切至 `high`（对应官方 `higher_pd` 增益）。
4. **不要与 `ros2_control` 同时占用同一条 CAN 总线**。

---

## 环境要求与安装（Ubuntu 22.04 / 24.04）

### 1. 系统依赖与相机权限

```bash
sudo apt update
sudo apt install -y build-essential cmake ninja-build libcli11-dev \
  v4l-utils can-utils iproute2 libegl1 libgl1-mesa-dri
# 如无硬件 GPU，建议一并安装软件渲染兜底：
# sudo apt install -y libosmesa6

sudo usermod -aG video "$USER"
# 加入 video 组后请重新登录使权限生效
```

### 2. Python 环境（Python 3.12）

```bash
conda create -n openarm_skydive python=3.12 pip -y
conda activate openarm_skydive

export CLI11_DIR="$(dpkg -L libcli11-dev | sed -n 's#/CLI11Config.cmake$##p' | head -n 1)"
pip install -r requirements.txt \
  --config-settings="cmake.args=-DCLI11_DIR=$CLI11_DIR"
```

### 3. 拉起双路 CAN-FD（仲裁 1M / 数据 5M）

```bash
sudo bash tools/can_reset.sh
# 只读自检（不使能、不动臂）
python3 tools/check_can.py --can can0 --duration 3 --no-report
python3 tools/check_can.py --can can1 --duration 3 --no-report
```

> **USB 接线建议**：请将 **ZED 相机**直插主板蓝色 **USB 3.0** 接口（解锁 `1280×720 @ 30fps`），并将 **PCAN-USB FD** 与摄像头分接在不同 USB 控制器/接口上，避免视频流挤占实时 CAN 总线。

---

## 快速启动与跨机使用

```bash
./run.sh
```

启动脚本会自动检测 MuJoCo 离屏渲染后端（硬件 EGL → Mesa 软 EGL → OSMesa），并在终端打印本机与局域网地址：

```text
本机 http://127.0.0.1:8000
局域网 http://<ubuntu-lan-ip>:8000
```

若 Ubuntu 启用了 UFW 防火墙，放行 8000 端口供局域网 Windows 端访问：

```bash
sudo ufw allow 8000/tcp
```

### 首次操作流程
1. 在浏览器打开 `http://<ubuntu-lan-ip>:8000`（若 Windows 端开了代理软件，请将局域网段如 `192.168.0.0/16` 设为直连）。
2. 展开底部 **「⚙ 人工设置栏」→ 扫描相机 → 绑定 ZED 左目全局与左右腕 USB 相机及旋转角度 → 保存**。
3. 点击 **连接双臂**，确认双臂在线与孪生左右一致后点击 **使能双臂**。
4. 可开启 **零重力拖动** 手摆合适的抓取观察位，点击 **保存当前双臂为观察位**，再关闭零重力拖动并收起人工设置栏，即可开始手动或由 Skydive 操控。

---

## 目录结构

```text
openarm_skydive/
├── run.sh                    # 启动脚本（自动探测渲染后端并打印局域网地址）
├── config.yaml               # 运行参数、观察位与相机绑定配置
├── requirements.txt          # Python 依赖清单
├── console/
│   ├── app.py                # FastAPI 服务、局域网白名单与 WebSocket 推流
│   ├── control.py            # 双臂生命周期与离散动作编排
│   ├── jog.py                # 50Hz 连续匀速伺服与 daqp 微分 IK（含软俯仰）
│   ├── motion.py             # 运动学、URDF/MJCF 限位与 MuJoCo 自碰撞预检
│   ├── driver.py             # 100Hz 单臂 CAN-FD 控制线程、刚度预设与零重力拖动
│   ├── gravity.py            # 官方 v1 MuJoCo 重力矩与静止撤回摩擦前馈
│   ├── gripper.py            # 60% 电流上限智能抓取状态机
│   ├── cameras.py            # V4L2 扫描、USB MJPG 与 ZED 左目切片
│   ├── view.py / scene.py    # MuJoCo 3D 数字孪生离屏渲染
│   └── rates.py              # 频率统计
├── static/                   # 掌机风格纯原生前端（index.html / app.js / style.css）
├── tools/                    # CAN-FD 初始化（can_reset.sh）与只读体检（check_can.py）
├── assets/openarm_mujoco/v1/ # 内置官方 OpenArm v1 MuJoCo 模型与网格
└── tests/test_core.py        # 核心运动学、自碰撞、伺服、夹爪与 API 单元测试
```

## 运行单元测试（无需硬件）

```bash
python -m pytest tests/ -v
```

## 许可与致谢

本项目原创代码采用 [MIT License](LICENSE) 发布；内置的官方模型与第三方参考归属详见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。
