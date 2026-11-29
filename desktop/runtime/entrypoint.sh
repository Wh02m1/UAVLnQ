#!/bin/sh
set -eu

app=/opt/uavlnq-workspace/UAVLnQ
workspace=${app%/*}

if [ "${1:-}" = "--check" ]; then
    "$app/.venv/bin/python" -c 'import dronekit, pymavlink, zmq'
    mavproxy.py --version
    PYTHONPATH="$app" /usr/bin/python3 -m unittest discover -s "$app/tests"
    PYTHONPATH="$app" /usr/bin/python3 -c 'import uavlnq_gui'
    PYTHONPATH="$app" /usr/bin/python3 - "$workspace" <<'PY'
import os
from pathlib import Path
import subprocess
import sys
from launcher_runtime import MULTI_MESH, managed_ns3_arguments

workspace = Path(sys.argv[1])
executables = sorted((workspace / "ns-3-dev/build/scratch").glob("*/ns3-*"))
if len(executables) != 2:
    raise RuntimeError(f"Expected two ns-3 desktop scenarios, got {executables}")
for binary in executables:
    parameters = ["--simTime=1", "--n=3"] if binary.parent.name == MULTI_MESH else ["--simTime=1"]
    managed_ns3_arguments(binary, parameters, 3)
    subprocess.run([binary, "--PrintHelp"], stdout=subprocess.DEVNULL, check=True)
qgc = workspace / "QGroundControl/app/usr"
for binary in (workspace / "ardupilot/build/sitl/bin/arducopter",
               qgc / "bin/QGroundControl", qgc / "plugins/platforms/libqxcb.so"):
    env = {**os.environ, "LD_LIBRARY_PATH": f"{qgc / 'lib'}:{os.environ.get('LD_LIBRARY_PATH', '')}"}
    dependencies = subprocess.check_output(["ldd", str(binary)], env=env, text=True)
    missing = sorted({line.strip() for line in dependencies.splitlines() if "not found" in line})
    if missing:
        raise RuntimeError(f"Missing libraries for {binary}\n" + "\n".join(missing))
PY
    exit 0
fi

: "${UAVLNQ_DATA_DIR:=/data}"
export UAVLNQ_DATA_DIR
export HOME="$UAVLNQ_DATA_DIR/home" XDG_CONFIG_HOME="$UAVLNQ_DATA_DIR/home/.config"
XDG_RUNTIME_DIR=$(mktemp -d /tmp/uavlnq-runtime.XXXXXX)
export XDG_RUNTIME_DIR
mkdir -p "$HOME" "$UAVLNQ_DATA_DIR/mission"
cp --update=none "$app/mission/mission-drone-1.pln" "$UAVLNQ_DATA_DIR/mission/"
GDK_SCALE=1 /usr/bin/python3 "$app/window-layout.py" &
exec dbus-run-session -- /usr/bin/python3 "$app/uavlnq_gui.py" "$@"
