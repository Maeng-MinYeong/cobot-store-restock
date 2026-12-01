#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
source /store_ws/install/setup.bash
exec "$@"
