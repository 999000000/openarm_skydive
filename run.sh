#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")"
py="$HOME/miniconda3/envs/openarm_skydive/bin/python"
[[ -x "$py" ]] || py="$HOME/miniconda3/envs/openarm_teleoperat/bin/python"
[[ -x "$py" ]] || py=python3
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
probe() {
  "$py" -c 'import mujoco as m; r=m.Renderer(m.MjModel.from_xml_string("<mujoco/>")); r.close()' >/dev/null 2>&1
}
export MUJOCO_GL=${MUJOCO_GL:-egl}
if ! probe; then
  export LIBGL_ALWAYS_SOFTWARE=1 MUJOCO_GL=egl
  export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/50_mesa.json
  if ! probe; then
    export MUJOCO_GL=osmesa
    if ! probe; then echo "缺少软件渲染库，请安装 libosmesa6"; exit 1; fi
  fi
fi
echo "本机 http://127.0.0.1:8000"
for ip in $(hostname -I); do
  case "$ip" in 10.*|192.168.*|172.1[6-9].*|172.2[0-9].*|172.3[01].*) echo "局域网 http://$ip:8000";; esac
done
exec "$py" -m uvicorn console.app:app --host 0.0.0.0 --port 8000 --no-proxy-headers --no-access-log
