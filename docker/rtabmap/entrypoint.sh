#!/usr/bin/env bash
set -eo pipefail

source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-1}"

mkdir -p /data/rtabmap

exec "$@"
