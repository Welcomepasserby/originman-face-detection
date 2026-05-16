#!/usr/bin/env bash
set -euo pipefail

CAM_TYPE="${1:-usb}"
TROS_SETUP="/opt/tros/humble/setup.bash"
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [[ "${CAM_TYPE}" != "mipi" && "${CAM_TYPE}" != "usb" ]]; then
  echo "Usage: $0 [mipi|usb]"
  exit 1
fi

if [[ ! -f "${TROS_SETUP}" ]]; then
  echo "Cannot find ${TROS_SETUP}. Please run this script on the RDK/tros.b system."
  exit 1
fi

source "${TROS_SETUP}"
export CAM_TYPE

WORKSPACE_SETUP="${ROOT_DIR}/../../install/setup.bash"
if [[ -f "${WORKSPACE_SETUP}" ]]; then
  source "${WORKSPACE_SETUP}"
fi

cd "${ROOT_DIR}"

ros2 launch face_detection face_tracking.launch.py camera_type:="${CAM_TYPE}"
