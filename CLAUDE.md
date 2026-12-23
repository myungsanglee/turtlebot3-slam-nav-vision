# CLAUDE.md — turtlebot3-slam-nav-vision

> 이 파일은 Claude Code 가 세션 시작 시 읽는 프로젝트 컨텍스트다.
> 새 세션에서도 이 문서만으로 프로젝트 전체 상황을 파악할 수 있게 유지한다.

## 1. 프로젝트 목적

ROBOTIS TurtleBot3 실물 로봇으로 **SLAM · Navigation · Vision AI** 를 구현하는
개인 포트폴리오 프로젝트. 최종 지향점은 **로봇청소기 같은 자율주행 로봇**
(돌아다니며 지도를 만들면서 동시에 주행 + 카메라 기반 인식).

- **목표**: 커리어 역량 향상 및 국내/해외(특히 독일/DACH) 로보틱스 취업 포트폴리오.
- 따라서 코드 품질·문서화·현업 표준 스택 사용이 중요하다. 데모를 그대로 쓰는 게
  아니라 **커스텀 로봇에 맞춰 실제 문제를 해결한 과정**을 보여주는 것이 핵심 차별점.

## 2. 시스템 아키텍처 (2대 + Zenoh Bridge)

물리적으로 떨어진 두 머신을 Tailscale(WireGuard VPN)로 연결한다.

```
[Raspberry Pi @ TurtleBot3]        [Remote PC / 회사 서버]
  - turtlebot3_bringup (고정)         - Docker: ROS 2 Humble 컨테이너
  - RealSense D435i (추가)            - SLAM / Nav2 / Vision AI (개발 대상)
  - zenoh-bridge (systemd)           - zenoh-bridge (컨테이너, tcp/7447 listen)
  - Tailscale                        - Tailscale, NVIDIA RTX A6000
        └──────── Tailscale (Zenoh Bridge, tcp/7447) ────────┘
```

- **역할 분리**: Pi = 센서 publish 전용(엣지), Remote PC = 무거운 연산 전부.
- **bringup 은 변경하지 않는다.** 모터 제어/오도메트리 등 로봇 기본은 ROBOTIS
  `turtlebot3_bringup` 을 그대로 사용. 로봇 쪽에 새로 추가한 것은 **RealSense
  카메라 publish(realsense_bringup) 와 zenoh-bridge(systemd) 뿐**.
- Remote PC 는 그 토픽들(`/scan`, `/odom`, `/imu`, `/camera/*`)을 받아
  **나만의 SLAM/Nav/Vision** 을 돌린다.

## 3. 네트워크 / 통신 (중요 — 2026-09 Zenoh 전환으로 확정된 구성)

집-회사처럼 다른 망이라 DDS 멀티캐스트가 안 된다. 초기의 **Fast DDS Discovery
Server** 방식은 라이다까진 됐지만 **카메라(토픽 20+개 복잡 참가자)의 데이터
전달이 VPN+멀티홈에서 실패**해 폐기하고 **Zenoh Bridge** 로 전환했다
(진단 여정: docs/troubleshooting.md 2026-08-29, 09-01 항목).

**현재 아키텍처 (zenoh-bridge-ros2dds, 양쪽 버전 동일 필수 — 현재 1.10.0)**
- 각 호스트 내부: `ROS_LOCALHOST_ONLY=1` → DDS 는 loopback 만 (RMW 는 그대로
  `rmw_fastrtps_cpp`, `ROS_DOMAIN_ID=30` 양쪽 동일)
- 호스트 간: zenoh 브리지가 유일한 통로 — 서버가 `tcp/7447` listen
  (compose 의 `zenoh-bridge` 서비스), Pi 가 접속 (`robot/config/zenoh-bridge-pi.json5`,
  systemd 서비스 `zenoh-bridge`)
- 브리징 토픽은 양쪽 config 의 **allow 리스트**로 제한 (정규식 `/camera/.*/compressed`,
  `/camera/.*/camera_info`). ★ 카메라는 **compressed 만** 브리징 (raw 640x480 ≈ 14MB/s 는
  Tailscale 초과; 15fps 기준 color JPEG 0.55MB/s + 정렬 depth PNG16 1.4MB/s ≈ 1.9MB/s 확인.
  **기본값은 640x480@6fps** — Pi 부하·전원 고려, 카메라 지원값 6/15/30/60)
- ROS_DISCOVERY_SERVER / 인터페이스 화이트리스트 / ROS_SUPER_CLIENT 전부 불필요
  (CLI 도 그냥 동작). 같은 LAN 테스트도 동일 구성으로 동작.

**운영 주의**: 정상 상태에선 시작 순서 무관 (브리지가 먼저 떠 있어도 나중에
시작한 노드가 붙는 것 실증됨). 단, env 를 갈아엎는 등 비정상 상황 후 "토픽은
보이는데 데이터 0" 증상이 나면 **브리지만 재시작**하면 복구된다
— Pi: `sudo systemctl restart zenoh-bridge`, 서버: `docker compose restart zenoh-bridge`.

주소(실제 값):
- 서버 Tailscale IP: `100.95.193.1` (UFW 는 tailscale0 전체 허용 규칙 필요)
- 로봇(Pi) Tailscale IP: `100.71.74.81`
- 맥북 UTM VM(네이티브 서버) Tailscale IP: `100.119.125.36` (Pi 브리지 connect 목록에 함께 등록)

> QoS 주의: `/scan` 은 publisher 가 BEST_EFFORT. 구독/RViz 는 Best Effort 로 맞출 것.

## 4. 기술 스택 (확정)

| 영역 | 선택 | 비고 |
|------|------|------|
| ROS 2 | **Humble** (Ubuntu 22.04) | TurtleBot3 공식 지원, 생태계 성숙 |
| 실행 환경 | Docker (24.04 호스트 위 22.04 컨테이너) | 베이스 `osrf/ros:humble-desktop` |
| SLAM | **slam_toolbox** | 현 ROS2 표준. Cartographer 아님(유지보수/Nav2 통합/성능 우위) |
| Navigation | **Nav2** | ROS2 내비게이션 표준 |
| 센서 융합 | TurtleBot3 기본 오도메트리 (EKF 는 보류) | turtlebot3_node 가 이미 `use_imu: true` 로 **이동거리=바퀴, 회전각=IMU** 융합해 `odom→base_footprint` TF 발행. robot_localization(EKF)을 더하면 같은 TF 를 두 노드가 발행하게 돼 bringup 의 `publish_tf` 수정이 필요 → 실주행에서 odom 문제가 보일 때만 착수 |
| Localization | AMCL + **자체 전역 위치 찾기 `my_localization`** | 저장 지도 주행. AMCL 은 초기 위치가 필요 → relocalizer 가 스캔을 지도 전체에 맞춰(우도장 흐림→선명 + 빔 일관성) 자동으로 `/initialpose`. 마지막 위치(`maps/<지도>.pose.json`) 먼저 확인, 확신 없으면 후보 제시, 추적 점수 4초 저하 = 위치 잃음 → 재탐색 (docs/my_localization.md) |
| 원격 통신 | **zenoh-bridge-ros2dds** | Fast DDS Discovery Server 의 VPN 한계로 전환 (3번) |
| 카메라 | **자체 pyrealsense2 노드** (`rs_camera_node.py`) | D435i. 공식 realsense2_camera 는 Pi4+RSUSB 에서 RGB 컨트롤 경로(XU 캘리브레이션)가 세션 단위로 간헐 불통 → 캘리브레이션 캐시·프로세스 분리 감시·온화한 복구로 자체 해결 (docs/realsense_bringup.md). librealsense 는 RSUSB 소스 빌드 (troubleshooting 08-27) |
| Vision AI | **RF-DETR** (Apache-2.0) + **TensorRT fp16** | `my_vision/detector_node`: `/camera/*` 구독→검출→정렬 depth 로 거리·3D 위치→`Detection2DArray`. backend torch(12ms)/tensorrt(6ms). 엔진은 이식 불가라 **컨테이너 안에서 빌드·캐시**(models/trt/, 환경명 포함). RTMDet 은 mmcv 설치 부담으로 제외. 컨테이너 `vision` 스테이지에 torch cu128 + rfdetr + tensorrt-cu12 |
| 시각화 | RViz2 (개발자) + **웹 콘솔** (운용자) | RViz: SLAM+Nav+영상 통합 .rviz. 웹: FastAPI+rclpy 백엔드(`my_web_api`, :8080) + React 19·TS·Vite 8·MUI 9·react-konva(2D 지도)·three.js/react-three-fiber(3D, 지연 로드)·TanStack Query(`web/`), 카메라 MJPEG, 로봇은 URDF 의 CAD 메시. 브라우저는 ROS 를 모름 — 서버가 TF 로 전부 map 좌표로 변환해 보냄 |

## 5. 커스텀 로봇 — 반드시 반영할 것 (표준 데모 그대로 못 씀)

이 TurtleBot3 는 ROBOTIS 표준과 형태가 다르다:

- **바퀴 폭(wheel separation): 표준과 동일** → 휠 오도메트리 파라미터는 그대로 OK.
- ✅ **LDS(라이다) 위치/높이 다름** → `base_link → base_scan` 실측 보정 **완료**
  (xyz=-0.100,0,0.125 — docs/description.md). IMU 회전(yaw=-1.57)도 반영·
  물리 검증 완료(전진 밀기→y축 반응 확인). IMU 위치 xyz 도 실측(-0.030,0,0.060 보드 중심, 2026-09-08).
- ✅ **RealSense TF 추가** → `base_link → camera_bottom_screw_frame` 실측(x 47.5, y 0,
  z 48 mm, 2026-09-08) + 인텔 공식 오프셋으로 camera_link/depth/color/optical 체인 URDF 반영.
  Vision 의 3D 위치를 base_link 로 옮기는 전제 완성 (기울기 실측 수평, tf2_echo 실기 검증).
- ✅ Nav2 풋프린트: 실측 직사각형 `footprint`(앞 +0.062 카메라 전면 / 뒤 -0.220 / 좌우 ±0.090)
  로 교체 (2026-09-08). 실주행에서 inflation 과 함께 미세 조정 예정.

> 이 "커스텀 로봇에 맞춘 TF/URDF 보정" 과정 자체가 포트폴리오의 차별점이므로
> 문서화(README, 커밋 메시지)를 잘 남긴다.

## 6. 레포 구조 (모노레포 — Pi/서버 코드 한 곳에)

이 레포 하나에 Remote PC 와 Raspberry Pi(RealSense) 코드를 모두 둔다.
Pi 배포는 git pull 로. (Claude Code 는 Remote PC 에서 이 레포 전체를 보고 작업)

```
turtlebot3-slam-nav-vision/
├── CLAUDE.md                  # 이 파일
├── README.md
├── docs/                      # 컴포넌트별 상세 문서 (개발 완료 시마다 작성 — 9번 규칙)
│   ├── my_slam.md
│   ├── my_navigation.md
│   ├── description.md
│   ├── troubleshooting.md     # 비자명한 문제의 진단·해결 기록 (인시던트 로그)
│   ├── pi_setup.md            # 새 Pi(로봇) 환경 재구축 가이드
│   └── server_setup.md        # 새 Remote PC(서버) 환경 재구축 가이드
├── docker/                    # Remote PC 컨테이너 (ROS2 Humble)
│   ├── Dockerfile
│   └── entrypoint.sh
├── docker-compose.yml         # zenoh-bridge + remote-pc + web-api 서비스
├── native/                    # 도커 없이 실행 (Ubuntu 22.04 네이티브·GPU 없음, Vision 제외) — server_setup.md 6절
├── config/                    # zenoh 브리지 설정 등 공용 설정
├── remote_pc/                 # Remote PC 에서 도는 패키지들
│   └── src/
│       ├── my_slam/           # slam_toolbox 설정/런치
│       ├── my_navigation/     # Nav2 설정/런치
│       ├── my_localization/   # 자동 위치 찾기 (전역 위치 추정 → AMCL 초기 위치)
│       ├── my_vision/         # Vision AI 노드 (TensorRT 추론)
│       ├── my_bringup/        # 통합 런치 (SLAM/AMCL+Nav2+Vision+RViz) — system.launch.py, system.rviz
│       └── my_web_api/        # 웹 콘솔 백엔드 (FastAPI + rclpy) — compose web-api 서비스
├── web/                       # 웹 콘솔 프론트엔드 (React+TS+Vite, 호스트에서 npm run build → dist/)
├── robot/                     # Raspberry Pi 에서 도는 것 (RealSense 관련)
│   ├── src/
│   │   └── realsense_bringup/ # RealSense 실행 런치 (bringup 은 건드리지 않음)
│   ├── systemd/tb3-bringup.service  # Pi bringup+카메라 (사용자 서비스, 부팅 자동 X — 웹 「켜기」)
│   ├── systemd/robot-standby.service # 부팅 시 대기 (라이다 정지 명령)
│   ├── tools/robot_power.sh  # 웹 전원 버튼이 SSH(command= 강제)로 부르는 유일한 스크립트
│   ├── config/sudoers-robot-power   # 재부팅·끄기만 NOPASSWD
│   ├── systemd/scan-watchdog.service # /scan 정지·전원(저전압·USB 재연결) 감시·기록 (사용자 서비스)
│   └── tools/scan_watchdog.py
└── description/               # my_description 패키지: 보정 URDF + 실물 CAD 메시(meshes/, RViz 표시용)
```

> 참고: 컨테이너의 colcon 워크스페이스는 `./remote_pc` → `/overlay_ws` 마운트.
> `./description` 은 `/overlay_ws/src/my_description` 으로 중첩 마운트 (RViz 가 package:// 로 메시를 읽음).
> Pi 에는 URDF 텍스트만 복사하면 되고 메시는 불필요 (docs/description.md 3.4).
> Pi 쪽 `realsense_bringup` 은 Pi 의 `~/realsense_ros_ws/src` 에 심볼릭 링크로
> 연결되어 빌드된다 (docs/pi_setup.md 5단계).

## 7. 개발 워크플로

- **편집**: 맥북에서 VS Code Remote-SSH 로 Remote PC 에 접속(Tailscale). Claude Code 도 여기서.
- **빌드/실행**: Remote PC 의 Docker 컨테이너 안 (`docker compose exec remote-pc bash`)
- **Pi 원격 작업**: 서버에서 `ssh michael@100.71.74.81` (서버 공개키 등록됨) —
  Claude 도 이 경로로 Pi 진단·작업 가능. ⚠️ 원격 `pkill -f`/`pgrep -f` 는 자기 SSH 명령과
  패턴이 매치되지 않게 bracket 트릭 사용 (troubleshooting 2026-09-01(2)).
  ⚠️ **카메라 프로세스는 장치 열거/start 도중 kill 금지** — 카메라가 USB 버스에서 떨어져
  물리 재연결이 필요해진다 (콜드 스타트 열거 ~11s 는 정상, troubleshooting 2026-09-03).
  USB 소프트 리셋도 연타 금지. 긴 SSH 명령은 heredoc 대신 스크립트 파일로 올려 실행.
  Pi 의 bringup+카메라는 **systemd 사용자 서비스 `tb3-bringup`** — **부팅 시엔 대기**(robot-standby, 라이다 정지)이고
  웹 콘솔 전원 버튼(켜기·대기·ROS 재시작·Pi 재부팅·끄기, web-api → 전용 키 SSH → robot_power.sh, 키는 레포 `secrets/` git 제외)으로 켜고 끈다 —
  `systemctl --user status|stop|start|restart tb3-bringup`, 로그 `journalctl --user -u tb3-bringup` (sudo 불필요).
  수동 launch 전엔 반드시 서비스 stop (중복 실행 시 OpenCR 시리얼·카메라 충돌, troubleshooting 2026-11-05).
  라이다 끊김은 두 종류 (troubleshooting 2026-11-12 두 항목): ① 드라이버는 살아 있는데 발행 정지(원인 조사 중, 시리얼 같이 읽기로 복구)
  ② **Pi 저전압 → USB 전체 리셋 → 라이다 드라이버 종료·OpenCR 끊김** (몇 시간 켜 두면 발생, 충전기 연결 상태, 원인 조사 중).
  ③ 켠 뒤 한 번도 안 옴 — 라이다는 도는데 시리얼 0 B → 라이다 USB 재연결 + ROS 재시작 (troubleshooting 2026-11-24, 웹 「라이다 데이터 없음」 칩).
  `scan-watchdog` 사용자 서비스가 `~/.ros/scan_watchdog/` 에 기록 — `events.log`(사건)·`incidents.log`(진단)·
  `power-<날짜>.log`(10초 배터리V·저전압). 다음 발생 시 먼저 이 기록 확인, ①이면 필요 시 사용자에게 sudo strace 요청.
  bringup 은 시리얼을 `/dev/serial/by-id/` 로 열므로 ②도 `systemctl --user restart tb3-bringup` 으로 복구 (전원 껐다 켤 필요 없음).
- **RViz 확인**: 서버 물리 세션을 x11vnc 로 미러링, 맥에서 RealVNC/화면공유로 접속
  (컨테이너 RViz 는 `DISPLAY` 를 서버 물리 세션 `:0`/`:1` 에 맞춰 실행)
- **환경 자동 source**: 컨테이너는 entrypoint(run 용) + .bashrc(exec 용) 양쪽에서
  ROS 환경을 자동 source 하도록 이미 구성됨.

## 8. 현재 진행 상황 / 다음 할 일

**완료**
- Docker ROS2 Humble 컨테이너 (osrf 베이스 + ROBOTIS 소스 3종 + SLAM/Nav2)
- x11vnc 로 RViz 원격 확인 환경 구축
- 레포 구조 정리 (위 6번 구조 스캐폴딩, README / .gitignore)
- **my_slam 패키지** — slam_toolbox(online async) 설정/런치/RViz 구성.
  실물 로봇으로 엔드투엔드 검증 완료(/scan 5Hz, map→odom TF, /map 생성).
  상세는 `docs/my_slam.md`
- **my_navigation 패키지** — Nav2 설정/런치/RViz. 기본 모드는 SLAM 동시 실행
  (지도 만들며 주행), 저장 지도+AMCL 모드 지원. 전체 lifecycle 활성화·코스트맵
  publish 실기 검증 완료(실주행 테스트는 사용자 입회 하 예정). footprint 는
  실측 직사각형으로 교체 완료(2026-09-08). 상세는 `docs/my_navigation.md`
- **커스텀 로봇 URDF 보정** — description/urdf/turtlebot3_burger.urdf 에 실측 반영:
  scan_joint(LDS) xyz=-0.100,0,0.125 / imu_joint yaw=-1.57(OpenCR 90° 회전).
  Pi 배포 + TF 실기 검증 완료. 제자리 회전 정밀 검증은 공간 확보 시 예정.
  IMU 위치 xyz 도 보드 중심 실측(-0.030,0,0.060, 2026-09-08) 반영·TF 검증. 카메라 프레임 체인
  (나사 구멍 실측 + 인텔 오프셋)도 추가·검증. RViz 로봇 모양은 사용자가 실물을 CAD 로 그린
  통짜 STL(바퀴·LDS·카메라 포함, 원점 base_link, 10만 삼각형 경량화)로 교체(2026-09-09).
  footprint 뒤 -0.220 vs CAD -0.165 의 55mm 차이는 카메라 USB 케이블 돌출분(정상). 상세는 `docs/description.md`
- **realsense_bringup (Pi)** — **자체 pyrealsense2 노드**(`rs_camera_node.py`)로
  color JPEG + **color 에 정렬된 depth(PNG 16bit, mm)** + camera_info 를
  `/camera/color/compressed`·`/camera/depth/compressed`·`/camera/color/camera_info` 로
  publish (같은 stamp, best effort). 공식 realsense2_camera 의 Pi4 간헐 실패(RGB XU
  컨트롤 경로)를 캘리브레이션 파일 캐시(`~/.rs_camera_calib.json`) + 캡처 프로세스 분리
  감시 + 온화한 복구로 해결. 15fps·1.9MB/s 서버 수신 검증. full_bringup 기본
  `camera_driver:=custom`, 공식 노드는 `realsense2` 로 대안 유지.
  상세는 `docs/realsense_bringup.md`, 개발 여정은 troubleshooting 09-02·09-03
- **통신 아키텍처 Zenoh 전환** — Discovery Server 폐기, zenoh-bridge-ros2dds 로
  전환 (위 3번). 엔드투엔드 검증 완료: /scan 5Hz, /odom 20Hz, 카메라 compressed
  15fps(≈1MB/s), tf/camera_info 정상. Pi 브리지 systemd 서비스 등록.

- **my_vision (서버, GPU)** — RF-DETR 검출 + 정렬 depth 로 거리·카메라 좌표 3D 위치 →
  `/vision/detections`(Detection2DArray, pose=3D 점) + `/vision/annotated/compressed`.
  backend torch(12ms) / **tensorrt fp16(6ms, 450MB)** — 빌더는 자체 `trt_build.py`(TensorRT Python API,
  fp32/fp16/int8·opt level·타이밍 캐시 등, INT8 은 이 조합에서 이득 없음 확인) — 엔진은 컨테이너 안에서 빌드해
  `models/trt/<크기-해상도-체크포인트-정밀도-TRT버전-GPU>/` 에 캐시(이식 불가 특성 대응). 전·후처리는 rfdetr
  함수 재사용으로 세 경로(torch/TRT/ONNX) 수치 일치 확인. 설정은 `config/vision_params.yaml`
  단일 소스(가중치 경로로 전이학습 모델 교체, 엔진 캐시는 체크포인트별 분리). TF2 로 검출 3D 위치를
  `target_frame`(base_link/map)으로 변환한 `/vision/objects` + RViz `/vision/markers`. 뷰어 `camera_viewer` 포함.
  상세는 `docs/my_vision.md`
- **my_bringup (서버)** — 통합 런치 `system.launch.py`: navigation.launch(use_slam/map) + vision.launch
  (target_frame=map) + RViz `system.rviz`(지도·코스트맵·경로·실측 footprint·RobotModel·검출 마커·
  검출 영상). 실기 검증(전 노드 active, 마커 map 프레임). 상세는 `docs/my_bringup.md`
- **웹 콘솔 P0~P3 (2026-11-09~12)** — Pi bringup 자동 실행(systemd 사용자 서비스, 재부팅 검증) + 서버
  `web-api`(FastAPI+rclpy, :8080): 로봇 연결·배터리(셀 전압 판정)·센서별 수신 주기·카메라 MJPEG,
  지도(2D/3D, CAD 로봇) 위 라이다·장애물 지도·경로와 클릭 주행(Nav2 액션, 확인 후 전송), 운용 모드 버튼
  (지도 만들기·저장·저장 지도로 주행), 조이스틱 — 터미널 없이 운용 (실주행 검증 대기). 카메라 depth 점도 라이다처럼
  2D/3D 실시간 표시 (web-api 가 depth 를 직접 역투영 — Nav2 없이도, 높이별 색, 2026-11-12).
  **금지 구역·가상 벽** (거울·유리 대응, 2026-11-12): 저장 지도 주행 중 웹에서 그림 → `maps/<지도>.zones.json` →
  web-api 가 Keepout 마스크·필터 정보 발행 → nav2_params local·global `keepout_filter` (실행 중 즉시 반영, 경로 계산 검증).
  **전원 버튼** (2026-11-12): 부팅 시 대기 + 웹에서 켜기·대기·ROS 재시작·Pi 재부팅·끄기 (bringup 정지 시 LDS 모터 정지 실측).
  **모터 상태 알림** (2026-11-24): 토크 꺼짐(`/sensor_state` 브리징)·명령에 바퀴 무반응 감지 → 웹 경고 + 「모터 켜기」(robot_power.sh motor_on).
  상세는 `docs/my_web_api.md`, 설계·이후 단계는 `docs/web_ui_design.md`
- **첫 바닥 실주행 (2026-11-14)** — 웹으로 지도 만들기·저장 → 저장 지도 주행·초기 위치·클릭 주행 전부 동작.
  발견·수정: ① 목표 25cm 앞 정지 → `xy_goal_tolerance` 0.25→0.07, yaw 0.25→0.15 (바닥 재확인 남음)
  ② nav2 map_saver 기본 free_thresh 0.25 → 미탐사가 빈 칸으로 읽힘 → 저장 시 `--free 0.196`
  ③ AMCL 이 위치를 잃은 채 아무도 모름(일치 점수 0.08) (troubleshooting 2026-11-14)
- **my_localization — 자동 위치 찾기 (2026-11-14)** — 저장 지도 주행에서 초기 위치를 스캔-지도 매칭으로 자동 결정
  (마지막 위치 확인 → 지도 전체 검색, 확신 없으면 후보 제시, 위치 잃음 감지 후 재탐색). 시뮬 192/192, 실기 0.12초·점수 0.94.
  웹: 지도 머리줄 상태 칩·「위치 찾기」·후보 선택. ⏳ 바닥에서 들어 옮기기 시험·기준값 조정, 다음: IMU 들어 올림 감지.
  상세는 `docs/my_localization.md`
- **자이로 드리프트 감지·재보정 (2026-11-14)** — web-api `gyro_watch.py`: 바퀴(/joint_states)·위치가 30초 멈춘 채 odom 방향이
  2°/분 이상 돌면 상단 경고 칩, 3°/분 이상이면 자동 재보정(지도 만들기·주행·조이스틱 중 제외, 10분 쿨다운).
  재보정 = Pi `robot_power.sh gyro_reset`(SSH 강제 명령 → `/reset`), 주행 모드면 이어서 위치 다시 찾기. 수동 재보정 실기 ✅ (11-15), 자동은 장시간 관찰 중
- **웹 조작 화면 재배치·기본 지도 (2026-11-15)** — 지도 크게 + 카메라 작은 창(⇄) + 겹치는 조이스틱·키보드(WASD) (my_web_api 4.22).
  속도 조절 슬라이더 = 조이스틱·자동 주행 공통(Nav2 /speed_limit, 4.24). 저장 지도 ★ = 기본 지도: 대기 중에도 화면에 표시하고 web-api `idle_locator.py` 가 스캔 매칭(my_localization 재사용)으로 map←odom 을
  추정해 로봇·센서를 지도 위에 그림 (표시 전용, 실기 0.92). 로봇 데이터가 끊기면 로봇·센서 표시를 지움 (4.23)
- **주행 헤맴 진단·개선 (2026-11-15)** — 녹화 분석(`analyze_bag.py`): 속도·자이로는 원인 아님, AMCL 정지 오차 10cm → 좁은 입구 모퉁이 끼임 →
  바퀴 헛돌아 AMCL 붕괴. 녹화를 AMCL 에 재생(`replay_amcl.py`)해 튜닝(z_hit 0.9·max_beams 180·sigma 0.15) + relocalizer **정지 중 보정**
  → 오차 최대 143cm→29cm, 정지 18cm→5cm (재생 기준). ⏳ 실주행 확인, 다음: 끼임(헛돎) 감지 (troubleshooting 2026-11-15)

**다음 (우선순위 순)**
1. ~~base_link→camera_link TF~~ ✅ (2026-09-08) + ~~Vision 3D 위치의 base_link/map 변환~~ ✅
   (`/vision/objects`, `/vision/markers`, 실기 검증)
2. ~~Nav2 footprint 실측 교체~~ ✅ (2026-09-08)
3. ~~Pi 전원 보강~~ ✅ (2026-11-05) — 배터리 분기 → UBEC 5V/5A → Pi GPIO. 6/15fps 부하 시험 `0x0`·fps 고정
   (troubleshooting 2026-11-05). 남은 것: 노드 종료 순간 1회 저전압(원인 미확정)·실주행 중 재관찰,
   UBEC 가 OpenCR 스위치 우회 → 사용 후 배터리 분리 습관 (필요 시 스위치/LiPo 경보기).
   ★ 2026-11-12 장시간 실행 중 저전압 → USB 리셋 2회 (troubleshooting) — 전원 기록(scan-watchdog)으로 원인 추적 중,
   2026-11-18 켠 지 27분 만에 재발 — 저전압 중 GPIO 4.83V, **UBEC 본체가 매우 뜨거움** → UBEC 교체·보강 검토 (troubleshooting 11-12 후속)
4. SLAM 실주행 정밀 검증 (제자리 회전 벽 이중선) — 공간 확보 시. ★ 그 전에 **자이로 영점 확인**: 정지 상태에서
   odom 방향이 돌면(2026-11-12 실측 15°/분, 11-14 데워진 뒤 13.4°/분) 재보정 — 이제 웹이 감지(상단 경고 칩)·자동 재보정,
   수동은 전원 메뉴 「자이로 재보정」 또는 Pi 에서 `ros2 service call /reset std_srvs/srv/Trigger`
   (troubleshooting 2026-11-12·14). bringup 시작 후 5초는 로봇을 건드리지 말 것 (그때 영점을 잡음)
5. robot_localization EKF — **보류 (2026-11-09)**. TurtleBot3 가 이미 IMU 회전 융합 중(`use_imu: true` — 거리는 바퀴, 회전각은 IMU), 실주행 검증 후 필요 시 착수.
   착수 시 쟁점: EKF 와 turtlebot3_node 가 같은 `odom→base_footprint` TF 를 발행 → 한쪽(bringup `publish_tf`) 을 꺼야 함
6. ~~SLAM + Nav2 + Vision + RViz 통합 런치~~ ✅ (2026-09-08, `my_bringup/system.launch.py`,
   docs/my_bringup.md). 남은 것: 실주행 튜닝, "검출 물체 찾아가기" 데모
7. ~~Vision AI 노드~~ ✅ 완료 (2026-09-04~08, 좌표 변환 포함). 남은 것: 필요 시 추적/파인튜닝
8. **web UI (제품형 운용)** — 설계 완료 `docs/web_ui_design.md` (2026-11-09). 브라우저는 ROS 를 모르고
   자체 API(FastAPI + rclpy `my_web_api`)만 사용, 모드 관리자가 system.launch 를 켜고 끔(IDLE/MAPPING/NAVIGATION),
   React+TS+Vite·react-konva·MUI, 카메라는 MJPEG, Pi 는 systemd 유닛(KillSignal=SIGINT). foxglove_bridge 는 개발자용.
   단계 P0 자동 실행 → P1 상태·영상 → P2 지도·주행 → P3 모드 관리 → P4 조이스틱·물체로 이동
   진행: **P0 자동 실행 ✅** (2026-11-09, 재부팅 실기 검증) — Pi 사용자 서비스 `robot/systemd/tb3-bringup.service`
   (linger 설정됨), 서버 remote-pc `restart: unless-stopped`.
   **P1 상태·영상 ✅** (2026-11-10) — `my_web_api`(monitor/ros_node/app/server) + `web/`(StatusBar·CameraPanel·
   BatteryCard·TopicTable), compose `web-api`(:8080). 배터리 % 는 OpenCR 펌웨어 값(10.5V=0%·12.3V=100% 직선)이라
   판정은 셀 전압. 종료는 server.py 가 신호 직접 처리(uvicorn 신호 재발생·중복 SIGINT 대응).
   **P2 지도·주행 구현 ✅** (2026-11-12) — 서버가 지도·로컬 costmap 을 PNG 로, 라이다·경로·footprint 를 TF 로 map 좌표
   점으로 변환해 WebSocket push(geometry.py·map_codec.py), Nav2 NavigateToPose 목표·취소·feedback·AMCL 초기 위치
   (nav.py — rclpy 호출은 ROS 스레드 큐로), 화면은 react-konva(world 그룹 scaleY=-1 로 지도 좌표 그대로 그림),
   목표는 찍은 뒤 확인 창에서 한 번 더 눌러야 전송. 가짜 Nav2(`tools/fake_nav.py`)로 로봇 안 움직이고 흐름 검증.
   로봇 모양(2026-11-12): /robot_description 의 base_link 메시로 2D 는 서버 렌더 윗모습 PNG, 3D 는 STL gzip(1.9MB) +
   react-three-fiber 3D 화면(보기 전용, z-up, 라이다 13.5cm 높이).
   **P3 모드 관리·지도 저장·조이스틱 ✅** (2026-11-12) — mode_manager.py 가 system.launch 를 프로세스 그룹으로 켜고 끔
   (IDLE/MAPPING/NAVIGATION, 외부 실행 감지·끈 직후 15초 유예), maps.py(map_saver_cli·미리보기·삭제, remote_pc/maps git 제외),
   teleop.py(0.3초 워치독·속도 상한·시작 시 Nav2 취소, /cmd_vel 은 Twist — Pi 구독 형식 확인). web-api 에 GPU.
   ★ 이 과정에서 system.launch 의 params_file 인자 충돌 발견·수정(Vision 이 9월부터 torch 기본값으로 돌았음 → scoped GroupAction,
   troubleshooting 2026-11-12). 클릭 주행·지도 만들기 실주행 ✅ (2026-11-14). ⏳ 조이스틱·회피 V1 바닥 검증 남음. 다음 P4
9. **카메라 기반 회피** — 설계 완료 `docs/vision_avoidance_design.md` (2026-11-09, 사용자 결정으로 포함).
   현재 회피 입력은 /scan 뿐(125mm 평면). ① 깊이 층: 정렬 depth → PointCloud2 → local costmap(높이 필터)
   ② 의미 층: /vision/objects(+반경 추정) → 자체 C++ `SemanticLayer` 플러그인(클래스별 여유·소멸) + 사람 근처
   SpeedLimit 감속. AI 만으로는 미학습 물체를 못 피하므로 ①이 안전, ②가 행동. 단계 V1~V4 (V1 은 web P2 와 함께)
   **V1 구현 ✅ (2026-11-12)** — my_vision `depth_cloud_node`(depth→/camera/points, 6Hz·CPU 9%, navigation.launch 가
   `camera_obstacles:=true` 로 함께 띄움) + nav2_params 의 별도 `camera_layer`(local·global, mark 2.5~25cm / clear 바닥 포함 두 소스, 카메라 30cm 안은 안 지움).
   책상 검증(층별 costmap 비교). 바닥 실측으로 min 높이 4→2.5cm·가까운 곳 지우기 금지(2026-11-18, 선풍기 받침·발). ⏳ 다가가기 시험으로 확인(전원 정리 후). 다음 V2 크기 추정

## 9. 규칙 / 선호

- SLAM 은 slam_toolbox 사용 (Cartographer 로 되돌리지 말 것 — 위 4번 근거).
- 로봇(Pi)의 `turtlebot3_bringup` 은 수정하지 않는다. 추가는 RealSense 만.
- 커스텀 로봇 치수(LDS TF 등)는 임의 값이 아니라 **실측값**을 쓴다. 값이 불확실하면
  하드코딩하지 말고 사용자에게 실측을 요청할 것.
- 취업 포트폴리오이므로 코드와 문서(README, 커밋)를 깔끔하게 유지한다.
- **컴포넌트 개발이 끝나면 반드시 `docs/<패키지명>.md` 문서를 작성한다.**
  내용: 코드 구조, 사용 라이브러리와 선택 이유, 무엇을 어떻게 개발했는지,
  그리고 관련 개념(좌표계/TF/QoS 등)을 로봇 분야를 전혀 모르는 사람도
  코드와 문서만 보고 "어떤 원리로 계산되고 왜 이렇게 작성했는지" 이해할 수
  있는 수준으로 설명. 예시: `docs/my_slam.md`
- **비자명한 문제를 해결하면 `docs/troubleshooting.md` 에 기록한다.**
  "증상 → 진단 과정 → 근본 원인 → 해결 → 재발 방지" 형식. 특히 git 에 안 남는
  설정(방화벽·로봇 하드웨어 등)은 여기가 유일한 기록이므로 반드시 남긴다.
  (컴포넌트 "정상 동작 방식"은 docs/<패키지>.md, 문제 해결 "여정"은 여기)
- **개발·변경이 끝나면 `README.md` 를 같은 작업에서 갱신한다** — 컴포넌트 개발뿐
  아니라 아키텍처·스택·실행 절차·진행 상태가 바뀌는 모든 변경이 트리거다.
  점검할 섹션: ① 아키텍처 다이어그램 ② 기술 스택 표 ③ 레포 구조 ④ "개발한 내용"
  표(상태 포함) ⑤ 시작하기(실행 명령). (docs 는 상세, README 는 개요·실행법 요약)
- **아키텍처급 변경(통신 방식·스택 교체 등) 후에는 문서 전체 잔재 스윕을 한다.**
  폐기된 개념의 키워드로 `CLAUDE.md·README·docs/` 전체를 grep 해서 낡은 서술을
  일괄 갱신한다 (CLAUDE.md 자신도 대상). 교훈: Zenoh 전환 때 README 다이어그램·
  CLAUDE.md 2번 제목 등이 한동안 구버전(Discovery Server)으로 남아 있었다 —
  변경 순간에 스윕했으면 없었을 드리프트.
- **환경·실행 절차가 바뀌면 `docs/pi_setup.md`(로봇)·`docs/server_setup.md`(서버)를
  같은 작업에서 함께 갱신한다.** 해당하는 변경의 예: 의존성 추가/제거(apt·소스
  빌드), 환경변수(.bashrc·compose env), 버전 고정값(예: zenoh-bridge 버전),
  systemd/compose 서비스 구성, 워크스페이스 구조, 하드웨어/배선 절차.
  판단 기준: **"이 문서만 보고 새 머신을 재구축했을 때 지금과 동일한 상태가
  나오는가"** — 아니라면 문서가 뒤처진 것이므로 갱신한다.
- 응답/주석은 한국어 기본.
