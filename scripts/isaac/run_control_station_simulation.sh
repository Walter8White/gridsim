#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
isaac_sim_dir="${ISAAC_SIM_DIR:-${ISAAC_SIM_PATH:-}}"
station_python="${CONTROL_STATION_PYTHON:-python3}"

if [[ -z "$isaac_sim_dir" ]]; then
  for candidate in \
    "$HOME/.local/share/ov/pkg/isaac-sim"* \
    "$HOME/isaacsim/_build/linux-x86_64/release" \
    "$HOME/isaacsim" \
    "/opt/isaacsim"; do
    if [[ -x "$candidate/python.sh" ]]; then
      isaac_sim_dir="$candidate"
      break
    fi
  done
fi

if [[ -z "$isaac_sim_dir" || ! -x "$isaac_sim_dir/python.sh" ]]; then
  echo "Isaac Sim runtime not found; set ISAAC_SIM_DIR to the directory containing python.sh." >&2
  exit 2
fi

cd "$repo_root"
"$station_python" scripts/control_station.py --simulation --host 127.0.0.1 &
station_pid=$!
cleanup() {
  kill "$station_pid" 2>/dev/null || true
  wait "$station_pid" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

sleep 2
if ! kill -0 "$station_pid" 2>/dev/null; then
  echo "Control Station exited before the Simulation server became ready." >&2
  exit 1
fi

"$isaac_sim_dir/python.sh" "$repo_root/scripts/isaac/run_control_station_simulation.py"
