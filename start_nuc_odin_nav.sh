#!/usr/bin/env bash
# NUC Odin1 Mapping / Localization (Odin or ICP) / Nav2 / Foxglove launcher.
# Usage:
#   ./start_nuc_odin_nav.sh mapping <world>
#   ./start_nuc_odin_nav.sh save <world> [grid_resolution]
#   ./start_nuc_odin_nav.sh reloc <world> [odin|icp]
#   ./start_nuc_odin_nav.sh nav <world> [odin|icp]
#   ./start_nuc_odin_nav.sh foxglove [world] [odin|icp]
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="${SCRIPT_DIR}/rm_navigation_ws"
MAP_DIR="${ODIN_MAP_DIR:-${HOME}/.ros/odin_maps}"
IMU_TO_BASE="${ODIN_IMU_TO_BASE:--0.12 0 -0.40 0 0 3.141592653589793}"
RADAR_PTY="${SENTRY_RADAR_PTY:-/tmp/nyush-rm-sentry-radar}"
ROBOT_PROFILE="${ODIN_ROBOT_PROFILE:-sentry_swerve_dual_yaw}"
SEND_RGB="${ODIN_SEND_RGB:-true}"
RECORD_NAV_BAG="${RECORD_NAV_BAG:-false}"
NAV_BAG_DIR="${NAV_BAG_DIR:-${HOME}/.ros/nav_bags}"

export PATH="${HOME}/.local/bin:${PATH}"
# Strip Hikvision MVS lib paths whose bundled old libusb-1.0.so.0 breaks Odin1 host_sdk_sample.
if [[ -n "${LD_LIBRARY_PATH:-}" ]]; then
  LD_LIBRARY_PATH="$(echo "${LD_LIBRARY_PATH}" | tr ':' '\n' | grep -v '^/opt/MVS/' | paste -sd ':' -)"
  export LD_LIBRARY_PATH
fi
set +u
source /opt/ros/humble/setup.bash
source "${WS_DIR}/install/setup.bash"
set -u

CMD="${1:-}"
WORLD="${2:-nuc_map}"
LOC_MODE="${3:-odin}"

case "${CMD}" in
  mapping)
    exec ros2 launch rm_nav_bringup bringup_odin.launch.py \
      mode:=mapping world:="${WORLD}" map_dir:="${MAP_DIR}" imu_to_base:="${IMU_TO_BASE}"
    ;;
  save)
    RES="${3:-0.05}"
    exec ros2 run rm_nav_bringup finish_odin_mapping.py \
      --map-dir "${MAP_DIR}/${WORLD}" --world "${WORLD}" --grid-resolution "${RES}"
    ;;
  reloc)
    exec ros2 launch rm_nav_bringup bringup_odin.launch.py \
      mode:=relocalization localization_mode:="${LOC_MODE}" world:="${WORLD}" \
      map_dir:="${MAP_DIR}" imu_to_base:="${IMU_TO_BASE}" radar_pty:="${RADAR_PTY}"
    ;;
  nav)
    exec ros2 launch rm_nav_bringup bringup_odin.launch.py \
      mode:=nav localization_mode:="${LOC_MODE}" robot_profile:="${ROBOT_PROFILE}" world:="${WORLD}" \
      map_dir:="${MAP_DIR}" imu_to_base:="${IMU_TO_BASE}" radar_pty:="${RADAR_PTY}" \
      enable_chassis_output:="${ENABLE_CHASSIS_OUTPUT:-true}" \
      send_rgb:="${SEND_RGB}" \
      record_nav_bag:="${RECORD_NAV_BAG}" nav_bag_dir:="${NAV_BAG_DIR}"
    ;;
  foxglove)
    FG_WORLD="${2:-}"
    FG_LOC="${3:-odin}"
    if [[ "${FG_WORLD}" == "odin" || "${FG_WORLD}" == "icp" ]]; then
      FG_LOC="${FG_WORLD}"
      FG_WORLD=""
    fi
    FG_ARGS=(
      localization_mode:="${FG_LOC}"
      robot_profile:="${ROBOT_PROFILE}"
      map_dir:="${MAP_DIR}"
      imu_to_base:="${IMU_TO_BASE}"
      radar_pty:="${RADAR_PTY}"
      send_rgb:="${SEND_RGB}"
      record_nav_bag:="${RECORD_NAV_BAG}"
      nav_bag_dir:="${NAV_BAG_DIR}"
    )
    if [[ -n "${FG_WORLD}" ]]; then
      FG_ARGS=(world:="${FG_WORLD}" "${FG_ARGS[@]}")
    fi
    exec ros2 launch rm_nav_bringup odin_foxglove.launch.py "${FG_ARGS[@]}"
    ;;
  *)
    echo "Usage: $0 {mapping|save|reloc|nav|foxglove} <world> [odin|icp|grid_resolution]" >&2
    exit 2
    ;;
esac
