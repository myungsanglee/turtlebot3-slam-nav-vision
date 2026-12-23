# Remote PC(서버) 환경 구축 가이드

> 새 서버에서 이 프로젝트의 연산 쪽 환경을 재구축하는 절차.
> 서버는 Pi 와 달리 **Docker 가 환경 재현을 담당**하므로 절차가 짧다 —
> 호스트에 필요한 건 Docker·GPU 드라이버·Tailscale·방화벽 규칙 정도이고,
> ROS/SLAM/Nav2 등은 전부 컨테이너 이미지(docker/Dockerfile)가 구축한다.

## 구성 요약

```
[호스트: Ubuntu 24.04]
  Docker + NVIDIA Container Toolkit + Tailscale + UFW 규칙
  └─ docker compose
       ├─ zenoh-bridge  : Pi<->서버 통신 (tcp/7447 listen, eclipse/zenoh-bridge-ros2dds)
       └─ remote-pc     : ROS 2 Humble 컨테이너 (SLAM/Nav2/Vision AI/RViz, /overlay_ws=./remote_pc,
                          ./description → /overlay_ws/src/my_description 중첩 마운트 = URDF·CAD 메시)
                          이미지 tb3-remote-pc:vision = ROS + PyTorch CUDA + RF-DETR
```

## 0. 전제 (호스트)

- Ubuntu 24.04 (다른 버전도 무방 — 컨테이너가 22.04/Humble 을 제공)
- NVIDIA 드라이버 + [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
  — RViz GPU 가속 + **Vision AI 추론(필수)**. 컨테이너 안 PyTorch 는 CUDA 12.8 휠이라 호스트
  드라이버가 CUDA 12.8 을 지원해야 한다 (드라이버 ≥ 570; 현재 580).
- Docker Engine + docker compose v2
- Tailscale 설치·로그인 — Pi 와 **같은 tailnet** 필수. 서버 IP 예: `100.95.193.1`

## 1. 방화벽 (★ git 에 안 남는 설정 — 잊기 쉬움)

UFW 를 쓰는 서버라면 tailscale 인터페이스를 통째로 허용해야 한다.
없으면 "토픽은 보이는데 데이터 0" 증상 (troubleshooting 2026-08-25 참고):

```bash
sudo ufw allow in on tailscale0 comment 'ROS2 / Tailscale trusted overlay'
```

zenoh 의 tcp/7447 도 이 규칙으로 커버된다 (LAN 에서 오는 7447 은 기본 deny —
tailnet 을 통해서만 접근 가능한 것이 의도된 동작).

## 2. 레포 clone + 컨테이너 빌드/기동

```bash
git clone <레포 URL> turtlebot3-slam-nav-vision
cd turtlebot3-slam-nav-vision

docker compose build          # 최초 1회: tb3-remote-pc:vision 이미지 빌드
                              #   (ROS/Nav2 + PyTorch cu128 ~2.5GB + rfdetr — 수십 분, 디스크 ~10GB)
docker compose up -d          # zenoh-bridge + remote-pc 기동
docker compose ps             # 두 서비스 Up 확인
```

- 재시작 정책: zenoh-bridge `always`, remote-pc `unless-stopped` → **서버 재부팅 후 자동 기동**
  (호스트 `systemctl is-enabled docker` 가 enabled 여야 함). 직접 `docker compose stop` 한 컨테이너는 유지.

- 서버 Tailscale IP 가 다르면 갱신할 곳: `robot/config/zenoh-bridge-pi.json5` 의
  connect 주소 (Pi 쪽에 배포되는 파일).
- zenoh-bridge 이미지 태그(현재 1.10.0)는 **Pi 바이너리 버전과 동일**해야 한다.

## 3. 오버레이 워크스페이스 빌드 (컨테이너 안)

`./remote_pc` 가 컨테이너의 `/overlay_ws` 로, 레포 최상위 `./description` 이
`/overlay_ws/src/my_description` 으로 마운트된다 (docker-compose.yml volumes —
`my_description` 은 RViz RobotModel 이 `package://my_description/meshes/*.stl` 로
CAD 메시를 읽기 위한 패키지, docs/description.md 3.4). 우리 패키지 빌드:

```bash
docker compose exec remote-pc bash
colcon build --symlink-install        # /overlay_ws 에서 (my_slam, my_navigation, my_localization, my_vision, my_bringup, my_web_api, my_description)
exit && docker compose exec remote-pc bash   # 재진입하면 자동 source 됨
```

### 3-1. 웹 콘솔 (web-api 서비스 + 프론트엔드 빌드)

프론트엔드(`web/`)는 **호스트**에서 빌드한다 (Node.js 20 이상 — 현재 v22, npm 10). 빌드 결과 `web/dist` 를
`web-api` 컨테이너가 그대로 제공한다.

```bash
cd web && npm ci && npm run build && cd ..   # web/dist 생성 (package-lock.json 고정 버전)
docker compose up -d web-api                 # 위 3단계의 colcon build(my_web_api) 가 먼저 돼 있어야 함
curl -s localhost:8080/api/status | head -c 200   # 상태 JSON
```
- 접속: `http://<서버 Tailscale IP>:8080` (UFW 는 tailscale0 전체 허용이라 추가 규칙 불필요), API 문서 `/docs`.
- 이미지에는 `fastapi`·`uvicorn` 이 pip 로 들어 있다 (Dockerfile vision 스테이지 마지막 레이어).
- web-api 는 `restart: unless-stopped`·`stop_signal: SIGINT`·`stop_grace_period: 45s` (정상 종료 순서는
  docs/my_web_api.md 4.6 — 웹에서 띄운 SLAM·Nav2·Vision 까지 정리할 시간).
- web-api 는 웹 「운용 모드」 로 Vision(TensorRT) 까지 띄우므로 **GPU 를 받는다** (compose `deploy` — remote-pc 와 같은 설정).
- 저장 지도는 `remote_pc/maps/` (컨테이너 `/overlay_ws/maps`, git 제외 — 사용자 데이터).

### 3-2. 로봇 전원 버튼용 SSH 키 (웹 콘솔 → Pi)

웹의 대기·켜기·재부팅·끄기는 web-api 가 전용 키로 Pi 에 SSH 해서 `robot/tools/robot_power.sh` 만 실행한다
(docs/my_web_api.md 4.19). 키는 레포의 `secrets/`(**git 제외**)에 두고 compose 가 `/secrets` 로 읽기 전용 마운트한다.

```bash
mkdir -p secrets && chmod 700 secrets
ssh-keygen -q -t ed25519 -N '' -C tb3-web-power -f secrets/robot_power_key
ssh-keygen -F 100.71.74.81 -f ~/.ssh/known_hosts | grep -v '^#' > secrets/known_hosts   # Pi 호스트 키 고정 (먼저 한 번 ssh 접속해 둘 것)
cat secrets/robot_power_key.pub     # → Pi authorized_keys 에 command= 제한으로 등록 (docs/pi_setup.md 9-2 ②)
docker compose up -d web-api        # 마운트 반영
```
키가 없으면 전원 칩이 '전원 제어 미설정' 으로 보이고 버튼이 비활성 (나머지 기능은 그대로).

> RViz 에서 로봇 모델이 안 보이고 로그에 `Package [my_description] does not exist` 가
> 나오면 overlay 가 source 안 된 셸이다 (`source /overlay_ws/install/setup.bash`).

## 4. RViz 원격 확인 (VNC)

컨테이너 RViz 는 호스트 X 서버(`/tmp/.X11-unix` 마운트)에 표시된다.
서버 물리 세션을 x11vnc 로 미러링해 맥/노트북에서 VNC 로 접속하는 구성:

```bash
# 호스트에서 (물리 세션 번호는 `who` 로 확인 — 현재 :0)
x11vnc -display :0 -forever -shared
# 컨테이너에서 RViz/뷰어 실행 시 같은 번호로
export DISPLAY=:0
```

## 5. 최종 검증

Pi 쪽(bringup·카메라·브리지)이 떠 있는 상태에서, 컨테이너 안:

```bash
ros2 topic list                                            # 브리지 allow 토픽들이 보임
ros2 topic hz /scan                                        # ~5Hz
ros2 topic hz /camera/color/compressed                     # ~6fps (기본값; 자체 카메라 노드)
ros2 topic hz /camera/depth/compressed                     # ~6fps (컬러 정렬 depth)
ros2 launch my_slam slam.launch.py                         # SLAM + RViz
ros2 launch my_vision vision.launch.py                     # Vision AI (첫 실행 시 가중치 다운로드 → remote_pc/models/)
ros2 launch my_bringup system.launch.py                    # 통합 (SLAM+Nav2+Vision+RViz, DISPLAY 필요)
ros2 run my_vision camera_viewer --color-topic /vision/annotated/compressed   # 검출 결과 영상 (DISPLAY 필요)
```

브라우저에서 `http://<서버>:8080` — 로봇 연결·배터리·센서 수신 상태가 "정상", 카메라 영상이 보이면 끝.

## 6. (대안) 도커 없이 — 네이티브 Ubuntu 22.04 + ROS 2 Humble

GPU 없는 노트북·VM(예: 맥북 UTM 의 Ubuntu 22.04 arm64)에서 **SLAM·Nav2·웹 콘솔**을 돌리는 구성.
compose 의 세 서비스를 `native/` 스크립트가 대신한다 (환경값은 compose 와 동일 — `native/env.sh`).

| compose 서비스 | 네이티브 대체 |
|---|---|
| zenoh-bridge | `native/run_zenoh_bridge.sh` — `~/.local/bin/zenoh-bridge-ros2dds` (1.10.0 standalone 바이너리) |
| remote-pc | `source native/env.sh` 한 셸 (ROS + `~/turtlebot3_ws` + `remote_pc/install`) |
| web-api | `native/run_web_api.sh` — 지도·SSH 키 경로를 컨테이너 마운트 대신 레포 경로로 (`maps_dir`·`secrets_dir` 런치 인자) |

**제약**: Vision AI(RF-DETR·TensorRT)는 NVIDIA GPU 전용 → 끄고 쓴다 (웹 모드 전환 시 vision=false,
직접 실행 시 `system.launch.py vision:=false`). 카메라 depth 장애물(depth_cloud_node)·웹 카메라 영상은 GPU 불필요.

```bash
# 0) 전제: ROS 2 Humble(desktop) + slam_toolbox + navigation2 + nav2_bringup (apt),
#    ROBOTIS 소스 워크스페이스 ~/turtlebot3_ws (DynamixelSDK·turtlebot3_msgs·turtlebot3 humble, colcon build)
sudo bash native/setup_sudo.sh          # vision_msgs·image-transport-plugins·Tailscale (관리자 권한 필요한 것만)
sudo tailscale up                       # Pi 와 같은 tailnet 에 로그인 → tailscale ip -4 로 이 머신 IP 확인

# 1) 사용자 설치 (sudo 불필요)
#    pip: python3 get-pip.py --user  (Ubuntu 기본엔 pip 없음)
python3 -m pip install --user "fastapi==0.115.12" "uvicorn[standard]==0.34.2" "numpy==1.21.5"   # numpy 1.x 유지 (cv2 4.5.4 호환)
#    zenoh-bridge-ros2dds 1.10.0: GitHub 릴리스 zenoh-plugin-ros2dds-1.10.0-<arch>-unknown-linux-gnu-standalone.zip
#      → zenoh-bridge-ros2dds 를 ~/.local/bin 에 (★ Pi 와 같은 버전)
#    Node.js 22 LTS: nodejs.org 의 linux-<arch>.tar.xz 를 ~/.local/opt/node 로 (Vite 8 은 Node ≥ 20.19)

# 2) 빌드 — 컨테이너의 description 중첩 마운트 대신 --base-paths 로 함께 빌드
source native/env.sh
cd remote_pc && colcon build --symlink-install --base-paths src ../description && cd ..
cd web && npm ci && npm run build && cd ..

# 3) 실행 — 아래 "6-1. 매번 실행하는 법"
```

**★ Pi 쪽 설정**: Pi 브리지는 `robot/config/zenoh-bridge-pi.json5` 의 `connect` 주소(기존 서버
`100.95.193.1`)로만 접속한다. 이 머신을 서버로 쓰려면 그 목록에 이 머신의 Tailscale IP 를 넣고
Pi 에서 `sudo systemctl restart zenoh-bridge`. (UTM 맥 호스트의 Tailscale 만으로는 VM 이 tailnet 에
보이지 않으므로 **VM 안에 Tailscale** 을 설치한다.)

로봇 없이 검증한 내용 (2026-12-10, UTM arm64 4코어·8GB): web-api·브리지 기동, 웹에서 「지도 만들기」 →
slam_toolbox + Nav2 10개 노드 오류 없이 기동, 가짜 odom TF·라이다로 /map 생성까지 확인 (부하 load 0.25).
실기 연결 (2026-12-10): Pi 브리지 접속, /odom 20Hz·/scan 5Hz·카메라 6fps 수신, 웹 전원 버튼(「켜기」) 동작.

### 6-1. 매번 실행하는 법 (자동 실행 없음 — 머신을 켤 때마다 직접)

Tailscale 은 시스템 서비스라 자동으로 켜진다. 브리지와 웹 서버는 터미널 하나에서 함께 실행한다.

```bash
cd ~/projects/turtlebot3-slam-nav-vision
native/run.sh          # zenoh 브리지 + 웹 서버(:8080). 종료는 Ctrl+C
```

`run.sh` 는 켤 때 브리지 → 웹, 끌 때 웹(+SLAM·Nav2) → 브리지 순서를 지킨다. 브리지가 먼저 꺼지면 주행 중
정지 명령이 로봇에 닿지 않기 때문이다 (`ros2 launch` 로 묶으면 둘이 동시에 꺼져 이 순서를 보장할 수 없다).
브리지가 죽으면 다시 띄우고, 이미 떠 있으면 중복 실행을 막는다. 브리지 로그는 `~/.ros/zenoh-bridge.log`.
따로 켜고 싶으면 터미널 두 개에서 `native/run_zenoh_bridge.sh`, `native/run_web_api.sh`.

1. 브라우저에서 `http://<이 머신 IP>:8080` (맥북 UTM VM 이면 맥에서 `http://192.168.64.2:8080`,
   Tailscale 로는 `http://100.119.125.36:8080`).
2. 로봇이 대기 상태면 전원 메뉴 **「켜기」** (Pi 는 부팅 시 대기 — 라이다 정지).
3. 모드 전환(지도 만들기·저장 지도로 주행) 시 **Vision 은 끈다** (GPU 없음).
4. 종료는 `Ctrl+C` 한 번 — 웹에서 띄운 SLAM·Nav2 까지 정리하느라 몇 초 걸린다.

**ROS 명령을 직접 쓸 때** (`ros2 topic hz` 등) — 새 터미널마다 먼저:
```bash
source ~/projects/turtlebot3-slam-nav-vision/native/env.sh   # 도메인 30·localhost 전용·fastrtps 를 서버와 같게
```

**문제가 생길 때**

| 증상 | 조치 |
|---|---|
| 토픽은 보이는데 데이터 0 | **양쪽 브리지 재시작** — `native/run.sh` 를 `Ctrl+C` 후 다시 실행 + Pi 브리지: `ssh michael@100.71.74.81 'kill $(pgrep -f "zenoh-bridge-ros2dd[s]")'` (systemd 가 3초 뒤 자동 재시작) |
| 주기가 2배 (웹에서 odom 40Hz·scan 10Hz) | 브리지 세션 이중화 (troubleshooting 2026-09-08) — 위와 같이 양쪽 브리지 재시작. 2026-12-10 실측: Pi 쪽만 재시작하면 VM 브리지에 옛 경로가 남아 데이터 0 → VM 쪽도 재시작해야 정상 |
| 웹 전원 칩 '전원 제어 미설정'·'unreachable' | `secrets/robot_power_key`(이 머신 전용 키)가 Pi authorized_keys 에 `command=` 제한으로 등록됐는지 (3-2절, docs/pi_setup.md 9-2) |

## 운영 명령 모음

```bash
docker compose ps                       # 서비스 상태
docker compose logs zenoh-bridge -f     # 브리지 로그 (라우트/원격 브리지 감지)
docker compose restart zenoh-bridge     # "토픽 보이는데 데이터 0" 복구
docker compose exec remote-pc bash      # 작업 셸 진입
docker compose logs web-api -f          # 웹 콘솔 백엔드 로그
docker compose restart web-api          # 백엔드 코드·web_api.yaml 변경 후
cd web && npm run build                 # 프론트엔드 변경 후 (브라우저 새로고침)
ros2 daemon stop && ros2 daemon start   # topic list 에 유령 토픽 보일 때 (캐시 새로고침)
```

## 참고

- 컨테이너 이미지 상세(설치 방침·자동 source 구조)는 `docker/Dockerfile` 주석 참고.
- 통신 아키텍처 전체와 전환 배경: CLAUDE.md 3번, [troubleshooting.md](./troubleshooting.md).
- 로봇 쪽 구축: [pi_setup.md](./pi_setup.md).
