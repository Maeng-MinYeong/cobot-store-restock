FROM osrf/ros:humble-desktop

ARG DRCF_VER=2
ARG DSR_COMMIT=0e72958
ENV DEBIAN_FRONTEND=noninteractive \
    STORE_WS=/store_ws \
    ROS_LOG_DIR=/tmp/ros_log

RUN apt-get update && apt-get install -y --no-install-recommends \
        git python3-pip libpoco-dev libyaml-cpp-dev libxcb-cursor0 fonts-nanum \
        ros-humble-control-msgs ros-humble-realtime-tools ros-humble-xacro \
        ros-humble-joint-state-publisher-gui ros-humble-ros2-control ros-humble-ros2-controllers \
        ros-humble-moveit-msgs ros-humble-kdl-parser ros-humble-backward-ros \
        ros-humble-cv-bridge ros-humble-tf2-ros ros-humble-realsense2-camera \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir "numpy<2" opencv-contrib-python==4.11.0.86 mediapipe==1.2.3 PyQt6==6.12.1 scipy pyyaml pytest

ENV HAND_LANDMARKER_MODEL=/opt/mediapipe/hand_landmarker.task
RUN mkdir -p /opt/mediapipe && curl -fsSL --retry 3 \
    https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task \
    -o "$HAND_LANDMARKER_MODEL" && \
    echo "fbc2a30080c3c557093b5ddfc334698132eb341044ccee322ccf8bcf3607cde1  $HAND_LANDMARKER_MODEL" | sha256sum -c -

WORKDIR /store_ws
RUN git clone -b humble https://github.com/doosan-robotics/doosan-robot2.git src/doosan-robot2 \
    && git -C src/doosan-robot2 checkout ${DSR_COMMIT}

COPY store_ws/src/store_robot_interfaces src/store_robot_interfaces
COPY store_ws/src/store_robot src/store_robot

RUN . /opt/ros/humble/setup.sh \
    && colcon build --symlink-install \
        --packages-up-to dsr_bringup2 dsr_controller2 dsr_description2 store_robot \
        --cmake-args -DDRCF_VER=${DRCF_VER} -DCMAKE_BUILD_TYPE=Release \
    && rm -rf build/doosan* log

COPY docker/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
