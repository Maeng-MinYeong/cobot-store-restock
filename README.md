# cobot-store-restock

편의점 진열대 자동 보충 협동로봇 (광운대 협동로봇 실습 최종 프로젝트, 두산 M0609)

1. **재고 확인**. 상품별 **입고 예정 수량**을 입력하고 누르면 S1~S4에서 실제로 확인한 상품 수와 비교한 뒤 HOME으로 돌아온다. 0개도 직접 입력할 수 있다. 불일치는 작업 로그에 빨간색으로 표시하며, 부족하면 부족분과 ‘추가 주문 필요’를 표시한다. 입력한 수량과 확인 여부는 재시작 후에도 보존한다.
2. **자동 순찰**. 재고 확인이 끝난 뒤 누르면 HOME에서 판매대를 감시한다. 같은 상품이 잘못된 칸에서 3초 연속 확인되면 제자리로 옮긴다. 한 칸이 3초 연속 비어 있으면 해당 보관함에서만 가져와 채운다. 보관함에 재고가 없으면 다음 입고를 기다린다. 인식이 바뀌거나 영상이 끊기면 해당 칸의 시간을 다시 센다.
3. **작업 정지**. 자동 감시와 새 집기를 중단하고 HOME으로 복귀한다. 운반 중이면 먼저 해당 상품을 놓는다. 정지 후 감시는 **자동 순찰**을 눌러 재개한다. 기본 관절 이동 속도(`vel_j`)는 55°/s, 직선 이동 속도(`vel_l`)는 90 mm/s이며, 운전 속도 비율(`operation_speed_percent`)은 90%다.

자동 순찰을 시작할 때 HOME에서 그리퍼 출력을 한 번 읽는다. 두 출력이 모두 꺼져 있으면 HOME에서 1초 간격으로 다시 읽는다. 열기 또는 닫기 출력 하나가 확인되면 판매대를 새로 관측해 순찰을 이어간다.

판매대와 보관함의 실측 수량은 마지막으로 확인한 마커 수다. 같은 마커를 반복해서 봐도 한 개로 센다. 첫 확인 전에는 ‘확인 전’, 빈 것을 확인하면 ‘0개’가 표시된다.

| HOME 영상 위치 | BOX | 정상 마커 | 보충 위치 |
|---|---|---|---|
| 오른쪽 아래 | BOX1 | 0~2 | S1 |
| 왼쪽 아래 | BOX2 | 3~5 | S2 |
| 오른쪽 위 | BOX3 | 6~8 | S3 |
| 왼쪽 위 | BOX4 | 9~11 | S4 |

HOME에서 **손목 카메라** 화면에 BOX 경계, 허용 마커 범위, 인식한 ID가 표시된다. 초록은 정상, 빨강은 오배치, 노랑은 빈 칸, 회색은 판정 대기 또는 인식 불가다. ROI 좌표는 [home_rois.yaml](store_ws/src/store_robot/config/home_rois.yaml)에서 640×480 기준으로 조정한다. 마커 중심이 영역 밖에 있으면 해당 칸의 상품으로 세지 않는다.

매장 관리 화면에는 손목 영상과 **Top View**가 나란히 표시된다. Top View의 민트색 선은 화면에 보이는 책상 상판의 경계다. 전용 D435의 컬러 영상은 `/camera/top_view/color/image_raw`로 발행한다. 두 카메라의 RealSense 시리얼과 책상 ROI 꼭짓점은 [store.yaml](store_ws/src/store_robot/config/store.yaml)에 저장한다.

Top View의 **손 감지**를 켜면 MediaPipe가 각 손의 21개 랜드마크가 둘러싼 영역과 책상 ROI의 겹침을 확인한다. 겹치면 두산 제어기에 현재 동작의 일시정지를 요청한다. 1초 연속 손이 없는 새 영상이 들어오고 키오스크 정지 조건도 풀리면 진행하던 동작을 이어간다. 영상이나 추론 결과가 0.5초 넘게 끊기면 정지를 유지한다. 기본값은 OFF이며 끄면 영상 구독과 모델을 해제한다. 손 때문에 동작이 일시정지된 중에 끄면, 다시 켜서 손이 없음을 확인한 뒤 재개한다. 가려진 손이나 검출 누락에 대비해 로봇의 하드웨어 보호장치와 비상정지를 함께 사용한다.

DROP 보기 자세에서는 가운데 바구니 안쪽에 DROP 테두리가 표시된다. 순찰은 이 영역에서 세 장 연속 일치한 상품 마커만 DROP 점유 및 회수에 사용한다. 좌표는 같은 설정 파일의 `drop` 항목에 있다.

오배치 상품을 BOX3·BOX4에서 집으면 손목 방향을 유지한 채 선반 앞까지 대각선으로 한 번에 빠진다. 후퇴하는 동안 베이스 Z가 집기 위치보다 총 10mm 올라간다. 손잡이가 원래 자리에 남았는지는 후퇴한 위치에서 깊이 영상으로 확인한다. BOX1·BOX2와 DROP에서는 기존 보기 자세에서 확인한다. 놓은 뒤 목적지 판정이 불확실하면 목적지와 HOME을 한 번 더 촬영한다. 상품이 출발지에 남고 목적지가 비었다고 확인되면 좌표를 다시 측정해 한 번 재집기한다. 두 번째 집기도 놓치거나 위치를 구분할 수 없으면 순찰을 보류하고 확인한 마커를 로그에 남긴다.

예를 들어 BOX1에 3번, BOX2에 1번이 있으면 **3번 BOX1 → DROP**, **1번 BOX2 → BOX1**, **3번 DROP → BOX2** 순서로 옮긴다. 물건을 잡은 뒤 HOME을 거쳐 목적지에 놓고, 보기 자세로 빠져 HOME에서 네 칸을 다시 확인한다. DROP에 보관한 마커 번호는 재시작 후에도 확인한다. 집을 때는 출발 위치의 보기 자세에서 손잡이 마커와 정렬 깊이를 측정한다. BOX에서는 해당 칸의 앞쪽에서, DROP에서는 가운데 바구니 ROI 안에서 마커 중심과 손잡이의 회전에 맞춰 집는다. S에서는 같은 마커를 가까이서 다시 측정해 위에서 집는다. BOX3·BOX4에 놓을 때는 티칭한 놓기 위치보다 베이스 Z로 10mm 높은 곳에서 수평으로 진입해 그리퍼를 열고 같은 높이로 빠진다. BOX1·BOX2와 DROP에는 티칭한 자세로 놓는다.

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
pip3 install "numpy<2" opencv-contrib-python==4.11.0.86 mediapipe==1.2.3 PyQt6==6.12.1 scipy pyyaml
mkdir -p ~/.local/share/store_robot
export HAND_LANDMARKER_MODEL=~/.local/share/store_robot/hand_landmarker.task
curl -fL https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task -o "$HAND_LANDMARKER_MODEL"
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

키오스크가 서버로 보내는 것은 결제뿐이다. 오른쪽 위 "고객 인식" 버튼(또는 `--people`)으로 사람 인식을 켜면 화면에만 표시하고 로봇에는 알리지 않는다.

사장용 PC 방화벽에서 TCP 21000을 열어 둔다 (`sudo ufw allow 21000/tcp`, ufw를 쓸 때).

## 마커

ArUco DICT_4X4_50, 검은 부분 30 mm. 상품 케이스 0~11 (종류 = ID // 3). 보충에는 상품 마커만 사용한다. 마커 도안은 `final_project/markers/`.
