# Third-Party Notices

This repository includes or builds upon the following third-party components:

1. **OpenArm MuJoCo v1 Model Assets (`assets/openarm_mujoco/v1/`)**
   - Source: `https://github.com/enactic/openarm_mujoco` (commit `ffe8f68a378e4ef3343afab6264a58a147c50db0`)
   - Copyright 2025 Enactic, Inc.
   - License: Apache License 2.0 (see `assets/openarm_mujoco/LICENSE`)

2. **OpenArm Studio References (`console/driver.py`, `console/gripper.py`, `console/gravity.py`, `tools/check_can.py`)**
   - Portions of the SocketCAN driver handling, left-gripper limit fix, MIT gain constraints, smart grasping state machine (`Grasp`), zero-gravity wrist drag assistance, and read-only CAN diagnostic utility are adapted from or inspired by OpenArm Studio (`https://github.com/2993845045zhy/openarm_studio`).
   - Copyright (c) 2026 2993845045zhy
   - License: MIT License

3. **OpenArm Friction Model Parameters (`console/gravity.py`)**
   - Per-joint `tanh` friction compensation parameters originate from the official `enactic/openarm_teleop` configuration.

4. **External Python Dependencies**
   - `openarm_driver`, `openarm_can`, `openarm_control`, `mujoco`, `daqp`, `fastapi`, `uvicorn`, `opencv-python`, `numpy`, `scipy`, and `pyyaml` are installed via `requirements.txt` under their respective open-source licenses.
