# cobot-store-restock

편의점 진열대 자동 보충 협동로봇 (광운대 협동로봇 실습 최종 프로젝트, 두산 M0609)

키오스크에서 결제하면 로봇이 손목 카메라(RealSense D435)로 진열대를 확인하고 재고 박스에서 상품 케이스를 꺼내 빈 칸을 채운다.

## 구성

| 경로 | 내용 |
|---|---|
| `store_ws/src/store_robot` | ROS 2 노드 (store_server, wrist_vision, robot_link, task_planner, safety, owner_ui), 도구 (teach, handeye), 키오스크 (`kiosk/`) |
| `store_ws/src/store_robot_interfaces` | 메시지, 서비스, 액션 |
| `final_project` | 기획안, 구조도, 케이스 모델, 카메라 마운트, 마커 인쇄물, 화면 캡처, 실습실 체크리스트, 잡기 시험 (`lab_tests/`) |
| `Dockerfile`, `docker/`, `compose.yaml` | 도커 실행 환경 |

## 도커로 실행

이미지에 ROS 2 Humble, 두산 드라이버(doosan-robot2 `0e72958`), RealSense 드라이버, 이 프로젝트가 들어간다.

```bash
xhost +local:                       # 컨테이너 GUI (관리 화면, RViz)
docker compose build                # 처음 한 번 (컨트롤러 3.x면 DRCF_VER=3 docker compose build)

docker compose up driver            # 두산 드라이버 (ROBOT_IP=192.168.137.100 기본)
docker compose up store             # 매장 노드 + RealSense + 관리 화면
```

도구와 시험:

```bash
docker compose run --rm store ros2 run store_robot teach
docker compose run --rm store ros2 run store_robot handeye --ros-args -p mode:=auto
docker compose run --rm store bash -c "cd src/store_robot && python3 -m pytest test"
docker compose exec store python3 /store_ws/lab_tests/grab_test.py onetake 0   # 마커 0번 잡기 시험 (store 실행 중)
```

- `store_ws/src/store_robot`는 컨테이너에 그대로 연결되어 코드와 `config/`(티칭값, 카메라 보정값) 수정이 바로 반영된다.
- DB, 보정 기준, 손-눈 보정 결과(`~/.ros`)는 `data/`에 남는다.
- 이미지는 `DRCF_VER`별로 따로 만들어진다 (`humble-drcf2` 실습실 로봇, `humble-drcf3` 에뮬레이터).
- 에뮬레이터 연습:
  ```bash
  DRCF_VER=3 docker compose build driver
  docker compose --profile emulator up -d emulator      # 30초쯤 기다린다
  DRCF_VER=3 ROBOT_IP=127.0.0.1 docker compose up driver
  DRCF_VER=3 docker compose run --rm store ros2 launch store_robot store_robot.launch.py camera:=false
  ```
- 실습실 진행 순서는 `final_project/실습실_체크리스트_최종프로젝트.md`.

## 도커 없이

```bash
mkdir -p ~/store_ws/src && cp -r store_ws/src/* ~/store_ws/src/
cd ~/store_ws/src && git clone -b humble https://github.com/doosan-robotics/doosan-robot2.git && git -C doosan-robot2 checkout 0e72958
sudo apt install ros-humble-realsense2-camera
cd ~/store_ws && colcon build --symlink-install --packages-up-to dsr_bringup2 dsr_controller2 dsr_description2 store_robot && source install/setup.bash
```


## 키오스크 (고객용 Windows PC)

ROS 없이 같은 네트워크의 사장용 PC(TCP 21000)에 접속한다. Python 3.10~3.12, 저장소 전체를 받아 둔다.

```powershell
cd store_ws\src\store_robot\kiosk
py -3.10 -m venv .venv
.venv\Scripts\pip install -r requirements.txt
curl.exe -L --create-dirs -o models\pose_landmarker_lite.task https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_lite/float16/latest/pose_landmarker_lite.task
.venv\Scripts\python kiosk.py --host <사장용 PC IP> --fullscreen
```

사장용 PC 방화벽에서 TCP 21000을 열어 둔다 (`sudo ufw allow 21000/tcp`, ufw를 쓸 때).

## 마커

ArUco DICT_4X4_50, 검은 부분 30 mm. 케이스 0~15 (종류 = ID // 4), 칸 바닥 20~23. 인쇄용 PDF는 `final_project/markers/`.
