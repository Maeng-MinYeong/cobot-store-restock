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

처음이면 실습실 진행 순서를 담은 [`final_project/실습실_체크리스트_최종프로젝트.md`](final_project/실습실_체크리스트_최종프로젝트.md)부터 본다.

## 준비

- Ubuntu PC (22.04 또는 24.04). 드라이버·관리 화면·RealSense를 컨테이너에서 쓰므로 Windows·Mac은 안 된다 (키오스크만 Windows)
- Docker Engine + compose 플러그인: https://docs.docker.com/engine/install/ubuntu/ 설치 후
  `sudo usermod -aG docker $USER` 하고 다시 로그인
- 저장소 받기
  ```bash
  git clone https://github.com/Maeng-MinYeong/cobot-store-restock.git
  cd cobot-store-restock
  ```
- 로봇 연결: 랜선을 로봇 공유기에 꽂고 유선 연결을 자동(DHCP)으로 → `ip -4 addr` 에 `192.168.137.x`, `ping 192.168.137.100`

## 도커로 실행

이미지에 ROS 2 Humble, 두산 드라이버(doosan-robot2 `0e72958`), RealSense 드라이버, 이 프로젝트가 들어간다.
처음 빌드는 인터넷이 필요하고 약 5 GB, 10~20분 걸린다.

```bash
docker compose build                # 처음 한 번 (컨트롤러 3.x면 DRCF_VER=3 docker compose build)

xhost +local:                       # 컨테이너 화면(관리 화면, RViz) 허용. 재부팅·로그인마다 다시
docker compose up driver            # 터미널 1: 두산 드라이버 (ROBOT_IP=192.168.137.100 기본)
docker compose up store             # 터미널 2: 매장 노드 + RealSense + 관리 화면
```

- 카메라 없이: `docker compose run --rm store ros2 launch store_robot store_robot.launch.py camera:=false`
- 관리 화면·RViz가 안 뜨고 `process has died` 가 나오면 `xhost +local:` 을 빠뜨린 것
- 끄기: 각 터미널에서 Ctrl+C, 남은 컨테이너는 `docker compose down`

도구와 시험:

```bash
docker compose run --rm store ros2 run store_robot teach
docker compose run --rm store ros2 run store_robot handeye --ros-args -p mode:=auto
docker compose run --rm store bash -c "cd src/store_robot && python3 -m pytest test"
docker compose exec store python3 /store_ws/lab_tests/grab_test.py onetake 0   # 마커 0번 잡기 시험 (store 실행 중)
```

호스트(저장소 폴더)와 컨테이너의 연결:

| 호스트 폴더 | 컨테이너 안 | 호스트에서 고치면 |
|---|---|---|
| `store_ws/src/store_robot` (코드, `config/`, launch, 키오스크) | `/store_ws/src/store_robot` | 노드를 다시 켜면 바로 반영 (티칭값·카메라 보정값도 여기에 저장) |
| `final_project/lab_tests` | `/store_ws/lab_tests` | 바로 반영 |
| `data/` | `/root/.ros` | DB, 보정 기준, 손-눈 보정 결과가 남는 곳 |
| `store_ws/src/store_robot_interfaces` (메시지 정의) | 이미지 안에 복사 | `docker compose build` 후 반영 |

- 읽기·쓰기로 연결되어 있어 컨테이너에서 지운 파일은 호스트에서도 지워진다 (git에 있는 파일은 `git checkout` 으로 복구).
- `setup.py` 에 실행 파일을 추가했거나 메시지를 바꿨을 때만 `docker compose build` 를 다시 한다 (마지막 단계만 다시 해서 3분 정도).
- 두산 드라이버는 이미지 안에만 있다 (공식 코드, 수정하지 않음).
- 이미지는 `DRCF_VER`별로 따로 만들어진다 (`humble-drcf2` 실습실 로봇, `humble-drcf3` 에뮬레이터).
- 에뮬레이터 연습:
  ```bash
  DRCF_VER=3 docker compose build driver
  docker compose --profile emulator up -d emulator      # 30초쯤 기다린다
  DRCF_VER=3 ROBOT_IP=127.0.0.1 docker compose up driver
  DRCF_VER=3 docker compose run --rm store ros2 launch store_robot store_robot.launch.py camera:=false
  ```

## 도커 없이 (Ubuntu 22.04 + ROS 2 Humble 설치된 PC)

```bash
mkdir -p ~/store_ws/src && cp -r store_ws/src/* ~/store_ws/src/
cd ~/store_ws/src && git clone -b humble https://github.com/doosan-robotics/doosan-robot2.git && git -C doosan-robot2 checkout 0e72958
cd ~/store_ws && sudo rosdep init 2>/dev/null; rosdep update
rosdep install --from-paths src --ignore-src -y
sudo apt install ros-humble-realsense2-camera libpoco-dev libyaml-cpp-dev
pip3 install "numpy<2" opencv-python==4.11.0.86 PyQt6==6.12.1 scipy pyyaml
colcon build --symlink-install --packages-up-to dsr_bringup2 dsr_controller2 dsr_description2 store_robot && source install/setup.bash
```

이후 명령은 위의 `docker compose run --rm store` 를 빼고 그대로 쓴다. 정확한 패키지 목록은 `Dockerfile` 참고.


## 키오스크 (고객용 Windows PC)

ROS 없이 같은 네트워크의 사장용 PC(TCP 21000)에 접속한다. Python 3.10 이상(python.org 설치본)과 저장소 전체(git clone 또는 GitHub의 Code → Download ZIP)를 준비한다.
설치된 Python이 다른 버전이면 `py -3.10` 을 `py -3.12` 처럼 바꾼다. `--host` 는 사장용 PC의 `192.168.137.x` 주소(`ip -4 addr` 로 확인).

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
