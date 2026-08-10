#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

source /opt/ros/humble/setup.bash
if [[ ! -f "${SCRIPT_DIR}/install/setup.bash" ]]; then
  echo "Not built yet. Run: cd ${SCRIPT_DIR} && colcon build --packages-select minicpm_realtime --symlink-install" >&2
  exit 1
fi
source "${SCRIPT_DIR}/install/setup.bash"
export ROS_LOG_DIR="${ROS_LOG_DIR:-${SCRIPT_DIR}/log}"
FUNASR_RUNTIME_DIR="/home/wzc/projects/RobotPro/voiceInterrupt/voicews/my_funasr_demo/third_party/funasr_runtime/lib"
export LD_LIBRARY_PATH="${FUNASR_RUNTIME_DIR}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
set -u

# This deployment is intentionally pinned to HUAWEI Sound Joy. Failing early
# is safer than ALSA/Pulse silently routing robot speech to the laptop codec.
HUAWEI_ALSA_CARD="${HUAWEI_ALSA_CARD:-Joy}"
HUAWEI_PLAYBACK_VOLUME_PERCENT="${HUAWEI_PLAYBACK_VOLUME_PERCENT:-58}"
if [[ ! "${HUAWEI_PLAYBACK_VOLUME_PERCENT}" =~ ^[0-9]+$ ]] ||
   (( HUAWEI_PLAYBACK_VOLUME_PERCENT < 0 || HUAWEI_PLAYBACK_VOLUME_PERCENT > 100 )); then
  echo "Invalid HUAWEI_PLAYBACK_VOLUME_PERCENT=${HUAWEI_PLAYBACK_VOLUME_PERCENT}; expected 0..100" >&2
  exit 1
fi
PLAYBACK_DEVICE_LIST="$(aplay -l 2>/dev/null)"
if [[ "${PLAYBACK_DEVICE_LIST}" != *": ${HUAWEI_ALSA_CARD} [HUAWEI Sound Joy],"* ]]; then
  echo "HUAWEI Sound Joy playback device is missing; reconnect USB before startup." >&2
  exit 1
fi
CAPTURE_DEVICE_LIST="$(arecord -l 2>/dev/null)"
if [[ "${CAPTURE_DEVICE_LIST}" != *": ${HUAWEI_ALSA_CARD} [HUAWEI Sound Joy],"* ]]; then
  echo "HUAWEI Sound Joy capture device is missing; reconnect USB before startup." >&2
  exit 1
fi
amixer -c "${HUAWEI_ALSA_CARD}" set PCM "${HUAWEI_PLAYBACK_VOLUME_PERCENT}%" >/dev/null
echo "HUAWEI Sound Joy ready: card=${HUAWEI_ALSA_CARD}, playback volume=${HUAWEI_PLAYBACK_VOLUME_PERCENT}%"

exec ros2 launch minicpm_realtime minicpm_realtime.launch.py "$@"
