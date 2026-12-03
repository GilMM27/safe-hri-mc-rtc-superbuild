#!/usr/bin/env bash
set -e

source /opt/ros/jazzy/setup.bash
source /opt/install/setup_mc_rtc.sh
# Jazzy discovery settings take precedence over the superbuild's legacy setting.
unset ROS_LOCALHOST_ONLY

exec "$@"
