# cobot-store-restock

편의점 진열대 자동 보충 협동로봇 (광운대 협동로봇 실습 최종 프로젝트, 두산 M0609)

키오스크에서 결제하면 로봇이 손목 카메라(RealSense D435)로 진열대를 확인하고 재고 박스에서 상품 케이스를 꺼내 빈 칸을 채운다.

## 구성

| 폴더 | 내용 |
|---|---|
| `ros2_ws/src/store_robot` | ROS 2 노드 (store_server, wrist_vision, robot_link, task_planner, safety, owner_ui), 도구 (teach, handeye), 키오스크 (`kiosk/`) |
| `ros2_ws/src/store_robot_interfaces` | 메시지, 서비스, 액션 |
| `final_project` | 기획안, 구조도, 케이스 모델, 카메라 마운트, 마커 인쇄물, 화면 캡처, 실습실 체크리스트, 잡기 시험 (`lab_tests/`) |

## 환경

- Ubuntu 22.04, ROS 2 Humble, Python 3.10
- 두산 ROS 2 드라이버 (저장소에 포함하지 않음)
  ```bash
  cd ~/ros2_ws/src && git clone -b humble https://github.com/doosan-robotics/doosan-robot2.git
  cd doosan-robot2 && git checkout 0e72958
  ```
- RealSense: `sudo apt install ros-humble-realsense2-camera`

## 빌드와 실행

```bash
cp -r ros2_ws/src/* ~/ros2_ws/src/
cd ~/ros2_ws && colcon build --packages-select store_robot_interfaces store_robot && source install/setup.bash

ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py mode:=real host:=192.168.137.100 model:=m0609
ros2 launch store_robot store_robot.launch.py
```

시험: `cd ros2_ws/src/store_robot && python3 -m pytest test`, `cd kiosk && python3 -m pytest test_kiosk_logic.py`

## 키오스크 (고객용 PC)

```bash
python3 -m virtualenv ~/.venvs/kiosk && ~/.venvs/kiosk/bin/pip install mediapipe opencv-python pyyaml PyQt6
curl -L --create-dirs -o ros2_ws/src/store_robot/kiosk/models/pose_landmarker_lite.task \
  https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_lite/float16/latest/pose_landmarker_lite.task
cd ros2_ws/src/store_robot/kiosk && ~/.venvs/kiosk/bin/python kiosk.py --host <사장용 PC IP> --fullscreen
```

MediaPipe가 numpy 2를 설치하므로 ROS와 분리된 가상환경에서 실행한다.

## 마커

ArUco DICT_4X4_50, 검은 부분 30 mm. 케이스 0~15 (종류 = ID // 4), 칸 바닥 20~23. 인쇄용 PDF는 `final_project/markers/`.
