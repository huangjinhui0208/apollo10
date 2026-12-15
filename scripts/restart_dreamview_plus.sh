#!/usr/bin/env bash
# Clean restart DreamView Plus when UI shows "Websocket Connect" failed.
# Cause: stale process still holding port 8888; new dreamview_plus cannot bind (CivetException).
set -euo pipefail

source /opt/apollo/neo/setup.sh 2>/dev/null || true
export APOLLO_DISTRIBUTION_VERSION="${APOLLO_DISTRIBUTION_VERSION:-10.0}"

echo "[1/4] stop bootstrap services..."
aem bootstrap stop 2>/dev/null || true
sleep 2

echo "[2/4] free port 8888..."
if command -v lsof >/dev/null 2>&1; then
  for pid in $(lsof -t -i:8888 2>/dev/null || true); do
    echo "  kill pid $pid ($(ps -p "$pid" -o comm= 2>/dev/null || echo ?))"
    kill -9 "$pid" 2>/dev/null || true
  done
fi
pkill -9 -f "cyber_launch.*dreamview" 2>/dev/null || true
sleep 2
if lsof -i :8888 >/dev/null 2>&1; then
  echo "ERROR: port 8888 still in use:" >&2
  lsof -i :8888 >&2
  exit 1
fi

echo "[3/4] start dreamview_plus + monitor..."
aem bootstrap restart --plus

echo "[4/4] verify..."
sleep 6
if grep -q CivetException /apollo_workspace/data/log/dreamview_plus.log 2>/dev/null; then
  echo "WARN: check dreamview_plus.log for CivetException (port conflict)" >&2
  tail -5 /apollo_workspace/data/log/dreamview_plus.log >&2
fi
pgrep -af "dreamview_plus|monitor.dag" | grep -v bash || true
curl -s -o /dev/null -w "HTTP %{http_code}\n" http://127.0.0.1:8888/
echo "Open: http://$(hostname -I 2>/dev/null | awk '{print $1}'):8888  (from LAN use this IP, not localhost on PC)"
