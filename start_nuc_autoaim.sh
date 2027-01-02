#!/usr/bin/env bash
# NUC Hikvision (MV-CA013-A0UC) + OpenVINO YOLO auto-aim launcher for nyush_rm_sentry.
# Coexists safely with start_nuc_odin_nav.sh by isolating /opt/MVS/lib/64 to the vision process
# and sharing the STM32 USB CDC port through rm-cboard-control/scripts/sentry_bridge.py.
#
# Usage:
#   ./start_nuc_autoaim.sh bridge                       # Start unified vision+radar C-board bridge
#   ./start_nuc_autoaim.sh preview [--web-port 8888]    # Live Hikvision + OpenVINO detection (no TX)
#   ./start_nuc_autoaim.sh aim [--web-port 8888]        # Live Hikvision + OpenVINO auto-aim (--send)
#   ./start_nuc_autoaim.sh arm [--duration SEC]         # Arm C-board autonomy (chassis=0, auto-disarm on exit)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VISION_ROOT="${VISION_ROOT:-${HOME}/Codespace/nyush-rm-vision}"
CBOARD_ROOT="${CBOARD_ROOT:-${HOME}/Codespace/rm-cboard-control}"
VISION_CONFIG="${VISION_CONFIG:-${VISION_ROOT}/configs/sentry.yaml}"
VISION_BIN="${VISION_BIN:-${VISION_ROOT}/build/auto_aim_camera_test}"
VISION_PTY="${SENTRY_VISION_PTY:-/tmp/nyush-rm-sentry-vision}"
RADAR_PTY="${SENTRY_RADAR_PTY:-/tmp/nyush-rm-sentry-radar}"
WEB_PORT="${VISION_WEB_PORT:-8888}"
LOG_INTERVAL="${VISION_LOG_INTERVAL:-30}"

CMD="${1:-}"
if [[ -z "${CMD}" ]]; then
  echo "Usage: $0 {bridge|preview|aim|arm} [extra args]" >&2
  exit 2
fi
shift || true

run_bridge() {
  local bridge_script="${CBOARD_ROOT}/scripts/sentry_bridge.py"
  if [[ ! -f "${bridge_script}" ]]; then
    echo "ERROR: sentry_bridge.py not found at ${bridge_script}" >&2
    exit 1
  fi
  if [[ -f /opt/ros/humble/setup.bash ]]; then
    set +u
    source /opt/ros/humble/setup.bash
    set -u
  fi
  local port_args=()
  local has_port=0
  for arg in "$@"; do
    case "${arg}" in
      --port|--port=*) has_port=1 ;;
    esac
  done
  if [[ ${has_port} -eq 0 ]]; then
    shopt -s nullglob
    local cdc_ports=(/dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_*-if00)
    shopt -u nullglob
    if [[ ${#cdc_ports[@]} -ge 1 ]]; then
      port_args=(--port "${cdc_ports[0]}")
    fi
  fi
  echo "[sentry-autoaim] Starting unified C-board bridge (vision=${VISION_PTY}, radar=${RADAR_PTY})"
  exec /usr/bin/python3 -u "${bridge_script}" \
    "${port_args[@]}" \
    --vision-link "${VISION_PTY}" \
    --radar-link "${RADAR_PTY}" \
    "$@"
}

run_vision() {
  local send_flag="$1"
  shift || true

  if [[ ! -x "${VISION_BIN}" ]]; then
    echo "ERROR: vision binary not found: ${VISION_BIN}" >&2
    echo "Build it first: cd ${VISION_ROOT} && cmake --build build --target auto_aim_camera_test -j\$(nproc)" >&2
    exit 1
  fi
  if [[ ! -f "${VISION_CONFIG}" ]]; then
    echo "ERROR: vision config not found: ${VISION_CONFIG}" >&2
    exit 1
  fi
  if [[ "${send_flag}" == "true" && ! -e "${VISION_PTY}" ]]; then
    echo "ERROR: Vision PTY not found: ${VISION_PTY}" >&2
    echo "Start the unified bridge first in another terminal: $0 bridge" >&2
    exit 1
  fi

  # Isolate Hikvision MVS and OpenVINO runtime libs to this process only.
  local extra_ld=""
  for libdir in /opt/MVS/lib/64 /opt/intel/openvino_2024.6.0/runtime/lib/intel64 /opt/intel/openvino_2024.6.0/runtime/3rdparty/tbb/lib; do
    if [[ -d "${libdir}" ]]; then
      extra_ld="${extra_ld:+${extra_ld}:}${libdir}"
    fi
  done
  if [[ -n "${extra_ld}" ]]; then
    export LD_LIBRARY_PATH="${extra_ld}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
  fi

  local args=("${VISION_CONFIG}" "--web" "--web-port=${WEB_PORT}" "--log-interval=${LOG_INTERVAL}")
  if [[ "${send_flag}" == "true" ]]; then
    args+=("--send")
  fi
  args+=("$@")

  echo "[sentry-autoaim] Starting $(basename "${VISION_BIN}") (send=${send_flag}, config=${VISION_CONFIG}, web=http://0.0.0.0:${WEB_PORT})"
  cd "${VISION_ROOT}"
  exec "${VISION_BIN}" "${args[@]}"
}

run_arm() {
  local duration="0"
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --duration)
        duration="${2:-0}"
        shift 2
        ;;
      --duration=*)
        duration="${1#*=}"
        shift
        ;;
      *)
        echo "ERROR: Unknown arm argument: $1 (supported: --duration SEC)" >&2
        exit 2
        ;;
    esac
  done
  if [[ ! -e "${RADAR_PTY}" ]]; then
    echo "ERROR: Radar PTY not found: ${RADAR_PTY}" >&2
    echo "Start the unified bridge first: $0 bridge" >&2
    exit 1
  fi
  echo "[sentry-autoaim] Arming C-board autonomy via ${RADAR_PTY} (duration=${duration}s, 0=until Ctrl+C; chassis=0, auto-disarm on exit)"
  exec /usr/bin/python3 -u - "${RADAR_PTY}" "${duration}" "${SCRIPT_DIR}/rm_navigation_ws/src/rm_nav_bringup/scripts" <<'PY'
import os
import signal
import sys
import time

pty_path = sys.argv[1]
duration = float(sys.argv[2])
proto_dir = sys.argv[3]
sys.path.insert(0, proto_dir)

from odin_chassis_protocol import odin_autonomy_frame, radar_frame, write_all_nonblocking

stop = False

def handle_signal(signum, frame):
    global stop
    stop = True

signal.signal(signal.SIGINT, handle_signal)
signal.signal(signal.SIGTERM, handle_signal)

fd = os.open(pty_path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
arm_payload = odin_autonomy_frame(True) + radar_frame(0.0, 0.0, 0.0)
disarm_payload = odin_autonomy_frame(False) + radar_frame(0.0, 0.0, 0.0)
start = time.monotonic()
try:
    while not stop:
        if duration > 0.0 and (time.monotonic() - start) >= duration:
            break
        write_all_nonblocking(fd, arm_payload, timeout_sec=0.05)
        time.sleep(0.05)
finally:
    for _ in range(3):
        try:
            write_all_nonblocking(fd, disarm_payload, timeout_sec=0.05)
        except Exception:
            pass
        time.sleep(0.02)
    os.close(fd)
    print(f"[sentry-autoaim] Disarmed C-board cleanly after {time.monotonic() - start:.1f}s", flush=True)
PY
}

case "${CMD}" in
  bridge)
    run_bridge "$@"
    ;;
  preview)
    run_vision false "$@"
    ;;
  aim)
    run_vision true "$@"
    ;;
  arm)
    run_arm "$@"
    ;;
  *)
    echo "Usage: $0 {bridge|preview|aim|arm} [extra args]" >&2
    exit 2
    ;;
esac
