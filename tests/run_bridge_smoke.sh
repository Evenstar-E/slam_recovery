#!/usr/bin/env bash
# Run solely against a private test master with no estimator or device.
set -euo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
port=${FIELD_TEST_PORT:-11381}
export ROS_MASTER_URI="http://127.0.0.1:$port"
unset ROS_HOSTNAME
export ROS_IP=127.0.0.1
python3 - "$port" <<'PY'
import socket
import sys
with socket.socket() as probe:
    probe.bind(("127.0.0.1", int(sys.argv[1])))
PY
bridge_pid=""
export ROS_LOG_DIR="$2"
roscore -p "$port" >"$2/master.log" 2>&1 &
master_pid=$!
finish() {
  if [[ -n "$bridge_pid" ]]; then kill -INT "$bridge_pid" 2>/dev/null || true; fi
  kill -INT "$master_pid" 2>/dev/null || true
  if [[ -n "$bridge_pid" ]]; then wait "$bridge_pid" 2>/dev/null || true; fi
  wait "$master_pid" 2>/dev/null || true
}
trap finish EXIT
for attempt in {1..25}; do
  if rosparam get /rosversion >/dev/null 2>&1; then break; fi
  kill -0 "$master_pid"
  sleep .2
done
rosparam get /rosversion >/dev/null
"$1" >"$2/adapter.log" 2>&1 &
bridge_pid=$!
python3 -B "$root/tests/bridge_smoke.py"
