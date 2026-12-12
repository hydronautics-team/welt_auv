#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo_dir="$(dirname "$script_dir")"
cd "$repo_dir"

mode=--dry-run
build=false
for argument in "$@"; do
  case "$argument" in
    --dry-run|--real) mode="$argument" ;;
    --build) build=true ;;
    *) echo "Usage: $0 [--dry-run|--real] [--build]" >&2; exit 2 ;;
  esac
done

export ROS_DOMAIN_ID=1
export SAUVC_VIDEO_BAG_DIR="${SAUVC_VIDEO_BAG_DIR:-$repo_dir/bags/qualification-video}"
mkdir -p "$SAUVC_VIDEO_BAG_DIR"

if [[ "$mode" == "--real" ]]; then
  if [[ "${SAUVC_VIDEO_REAL_CONTROL:-}" != "YES" ]]; then
    echo "Refusing real control. Run dry first, then explicitly use:" >&2
    echo "SAUVC_VIDEO_REAL_CONTROL=YES $0 --real" >&2
    exit 2
  fi
  export SAUVC_VIDEO_CONTROL_TOPIC=/control/data
  export SAUVC_VIDEO_MODE_TOPIC=/control/mode
  export SAUVC_VIDEO_FLAGS_TOPIC=/control/loop_flags
  export SAUVC_VIDEO_ODOMETRY_TOPIC=/core/state/odometry
  export SAUVC_VIDEO_IMU_TOPIC=/core/sensors/imu
  export SAUVC_VIDEO_REAL_CONTROL_BOOL=true
else
  export SAUVC_VIDEO_CONTROL_TOPIC=/control/data_test
  export SAUVC_VIDEO_MODE_TOPIC=/control/mode_test
  export SAUVC_VIDEO_FLAGS_TOPIC=/control/loop_flags_test
  export SAUVC_VIDEO_ODOMETRY_TOPIC=/qualification_video/dry/odometry
  export SAUVC_VIDEO_IMU_TOPIC=/qualification_video/dry/imu
  export SAUVC_VIDEO_REAL_CONTROL_BOOL=false
fi

if [[ "$build" == true ]]; then
  docker compose -f docker/docker-compose.yml \
    --profile qualification-video build qualification-video
fi

docker compose -f docker/docker-compose.yml \
  --profile qualification-video up -d --no-build qualification-video

echo "Mode: $mode"
echo "Autonomous start delay: ${SAUVC_VIDEO_START_DELAY:-15.0} s"
echo "Command topic: $SAUVC_VIDEO_CONTROL_TOPIC"
echo "Bags: $SAUVC_VIDEO_BAG_DIR"
echo "Logs: docker compose -f docker/docker-compose.yml logs -f qualification-video"
