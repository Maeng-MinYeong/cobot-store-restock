#!/bin/bash
set -e
umask 000   # 컨테이너(root)가 만든 파일도 호스트 사용자가 고치고 지울 수 있게
source /opt/ros/humble/setup.bash
source /store_ws/install/setup.bash
exec "$@"
