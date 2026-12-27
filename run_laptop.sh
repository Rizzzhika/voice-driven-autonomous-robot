#!/usr/bin/env bash
# Laptop side: voice service + dashboard at http://localhost:8000
#   ./run_laptop.sh              connect to the real robot (raspberrypi.local; change it in the ⚙ menu)
#   ./run_laptop.sh mock         also start the mock robot (navigation mode)
#   ./run_laptop.sh mock mapping mock robot in mapping mode
set -euo pipefail
cd "$(dirname "$0")"
PY=.venv/bin/python
[ -x "$PY" ] || { echo "Run setup first (see SETUP.md): python3 -m venv .venv --system-site-packages && .venv/bin/pip install -r requirements.txt"; exit 1; }
[ -f frontend/dist/index.html ] || npm --prefix frontend run build

# Old copies still running would block the ports.
for port in 8000 $([ "${1:-}" = "mock" ] && echo "8765 8889"); do
  if ss -ltn 2>/dev/null | grep -q ":$port "; then
    echo "Port $port is already in use — an old copy is still running."
    echo "Stop it with:  pkill -f '[m]ock_robot.py'; pkill -f '[v]oice_service/app.py'"
    exit 1
  fi
done

pids=()
trap 'kill "${pids[@]}" 2>/dev/null' EXIT
if [ "${1:-}" = "mock" ]; then
  "$PY" mock_robot/mock_robot.py --mode "${2:-navigation}" & pids+=($!)
fi
"$PY" voice_service/app.py & pids+=($!)
for _ in $(seq 30); do curl -s -o /dev/null localhost:8000 && break; sleep 0.3; done
URL="http://localhost:8000"
[ "${1:-}" = "mock" ] && URL="$URL/?robot=localhost"   # the mock robot runs on this laptop
echo
echo "  Dashboard: $URL   (add ?dev=1 for test tools)   — Ctrl+C to stop"
echo
(command -v google-chrome >/dev/null && google-chrome "$URL" >/dev/null 2>&1 || xdg-open "$URL" >/dev/null 2>&1) &
wait
