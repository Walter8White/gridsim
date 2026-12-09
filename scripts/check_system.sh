#!/usr/bin/env bash
set -u

printf 'gridsim system check\n'
printf '%s\n' '--------------------'

if [[ -r /etc/os-release ]]; then
  # shellcheck disable=SC1091
  . /etc/os-release
  printf 'Ubuntu: %s %s\n' "${NAME:-unknown}" "${VERSION_ID:-unknown}"
else
  printf 'Ubuntu: not detectable\n'
fi

if command -v nvidia-smi >/dev/null 2>&1; then
  GPU_NAME="$(nvidia-smi --query-gpu=name --format=csv,noheader 2>/dev/null | head -n 1)"
  if [[ -n "${GPU_NAME}" && "${GPU_NAME}" != *"Failed to initialize NVML"* ]]; then
    printf 'NVIDIA GPU: available (%s)\n' "${GPU_NAME}"
  else
    printf 'NVIDIA GPU: nvidia-smi found, but the driver/GPU is unavailable\n'
    if [[ -r /proc/driver/nvidia/version ]]; then
      LOADED_NVIDIA_VERSION="$(awk '/NVRM version/ { for (i = 1; i <= NF; i++) if ($i == "Release") { print $(i - 1); exit } }' /proc/driver/nvidia/version)"
      INSTALLED_NVIDIA_VERSION="$(modinfo -F version nvidia 2>/dev/null | head -n 1)"
      if [[ -n "${LOADED_NVIDIA_VERSION}" && -n "${INSTALLED_NVIDIA_VERSION}" ]]; then
        printf 'NVIDIA driver: loaded module %s; installed module %s\n' "${LOADED_NVIDIA_VERSION}" "${INSTALLED_NVIDIA_VERSION}"
        if [[ "${LOADED_NVIDIA_VERSION}" != "${INSTALLED_NVIDIA_VERSION}" ]]; then
          printf 'NVIDIA driver: versions differ; reboot to load the installed module\n'
        fi
      fi
    fi
  fi
else
  printf 'NVIDIA GPU: nvidia-smi not found\n'
fi

if command -v python3 >/dev/null 2>&1; then
  printf 'Python: %s (%s)\n' "$(python3 --version 2>&1)" "$(command -v python3)"
else
  printf 'Python: python3 not found\n'
fi

if command -v ros2 >/dev/null 2>&1; then
  printf 'ROS 2: available (%s)\n' "$(command -v ros2)"
elif [[ -r /opt/ros/jazzy/setup.bash ]]; then
  printf 'ROS 2: Jazzy detected at /opt/ros/jazzy; source setup.bash to use it\n'
else
  printf 'ROS 2: not detected\n'
fi

ISAAC_PATH=""
ISAAC_LAUNCHER=""
ISAAC_PYTHON=""
for candidate in \
  "${ISAAC_SIM_DIR:-}" \
  "${ISAAC_SIM_PATH:-}" \
  "${HOME}/.local/share/ov/pkg/isaac-sim"* \
  "/opt/isaacsim"; do
  if [[ -n "${candidate}" && -e "${candidate}" ]]; then
    ISAAC_PATH="${candidate}"
    for runtime_dir in \
      "${candidate}" \
      "${candidate}/_build/linux-x86_64/release"; do
      if [[ -x "${runtime_dir}/python.sh" ]]; then
        ISAAC_PATH="${runtime_dir}"
        ISAAC_PYTHON="${runtime_dir}/python.sh"
        if [[ -x "${runtime_dir}/isaac-sim.sh" ]]; then
          ISAAC_LAUNCHER="${runtime_dir}/isaac-sim.sh"
        fi
        break
      fi
    done
    [[ -n "${ISAAC_PYTHON}" ]] && break
  fi
done

if [[ -n "${ISAAC_PYTHON}" ]]; then
  ISAAC_VERSION_FILE="${ISAAC_PATH}/VERSION"
  ISAAC_VERSION="unknown version"
  if [[ -r "${ISAAC_VERSION_FILE}" ]]; then
    ISAAC_VERSION="$(tr -d '\n' < "${ISAAC_VERSION_FILE}")"
  fi
  printf 'Isaac Sim: runtime available (%s, %s)\n' "${ISAAC_VERSION}" "${ISAAC_PYTHON}"
elif [[ -d "${HOME}/isaacsim/source" ]]; then
  printf 'Isaac Sim: source checkout at %s, but no built runtime was found\n' "${HOME}/isaacsim"
  if [[ -r "${HOME}/.local/share/applications/IsaacSim.desktop" ]]; then
    DESKTOP_LAUNCHER="$(sed -n 's/^Exec=//p' "${HOME}/.local/share/applications/IsaacSim.desktop" | awk '{print $1}' | head -n 1)"
    if [[ -n "${DESKTOP_LAUNCHER}" && ! -x "${DESKTOP_LAUNCHER}" ]]; then
      printf 'Isaac Sim desktop shortcut is stale: %s\n' "${DESKTOP_LAUNCHER}"
    fi
  fi
elif [[ -n "${ISAAC_PATH}" ]]; then
  printf 'Isaac Sim files found at %s, but no runnable python.sh was found\n' "${ISAAC_PATH}"
else
  printf 'Isaac Sim: not detected; install it separately\n'
fi
