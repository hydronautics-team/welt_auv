#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$script_dir"

if [[ -f .env ]]; then
  set -a
  source .env
  set +a
fi

build=false
if [[ "${1:-}" == "--build" ]]; then
  build=true
elif [[ $# -gt 0 ]]; then
  echo "Usage: $0 [--build]" >&2
  exit 2
fi

mkdir -p ../data/rtabmap

if [[ "$build" == "true" ]]; then
  docker compose --profile slam build rtabmap
fi

docker compose --profile slam up -d zed rtabmap
docker compose --profile slam ps zed rtabmap

cat <<'EOF'

RTAB-Map is using ZED RGB-D data and ZED positional tracking.
Database: data/rtabmap/rtabmap.db

Check input topics:
  docker compose -f docker/docker-compose.yml exec rtabmap \
    bash -lc 'source /opt/ros/humble/setup.bash && ros2 topic list | grep /zed/'

Follow logs:
  docker compose -f docker/docker-compose.yml --profile slam logs -f zed rtabmap
EOF
