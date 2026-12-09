#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
isaac_sim_dir="${ISAAC_SIM_DIR:-${ISAAC_SIM_PATH:-}}"
desktop_launcher=""

if [[ -z "${isaac_sim_dir}" ]]; then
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

if [[ -z "${isaac_sim_dir}" && -r "$HOME/.local/share/applications/IsaacSim.desktop" ]]; then
  desktop_launcher="$(sed -n 's/^Exec=//p' "$HOME/.local/share/applications/IsaacSim.desktop" | awk '{print $1}' | head -n 1)"
  if [[ -x "$desktop_launcher" ]]; then
    desktop_dir="$(dirname "$desktop_launcher")"
    if [[ -x "$desktop_dir/python.sh" ]]; then
      isaac_sim_dir="$desktop_dir"
    fi
  fi
fi

if [[ -z "${isaac_sim_dir}" || ! -x "$isaac_sim_dir/python.sh" ]]; then
  echo "Isaac Sim runtime was not found (the launcher needs its python.sh)." >&2
  if [[ -n "$desktop_launcher" && ! -x "$desktop_launcher" ]]; then
    echo "Desktop shortcut points to a missing file: $desktop_launcher" >&2
  fi
  if [[ -d "$HOME/isaacsim/source" ]]; then
    echo "Found the Isaac Sim source checkout at $HOME/isaacsim, but its _build/linux-x86_64/release runtime is missing." >&2
  fi
  echo "If Isaac Sim is installed elsewhere, set ISAAC_SIM_DIR to the directory containing python.sh." >&2
  exit 2
fi

cd "$repo_root"
"$isaac_sim_dir/python.sh" "$repo_root/scripts/isaac/run_a_lst1500x_e.py"
