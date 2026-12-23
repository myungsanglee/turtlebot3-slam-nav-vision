# my_navigation — Nav2 기반 자율주행 패키지

> 로봇 분야를 전혀 모르는 사람도 이 문서와 코드를 같이 보면
> "무엇이 어떻게 계산되고, 그래서 코드를 왜 이렇게 작성했는지"를
> 이해할 수 있도록 쓴 문서다. 좌표계/TF/QoS 등 기초 개념은
> [my_slam.md](./my_slam.md) 2장을 먼저 읽는 것을 권장.

## 1. 이 패키지가 하는 일 (한 줄 요약)

**RViz 에서 지도 위 한 점을 찍으면, 로봇이 장애물을 피해 그 지점까지 스스로
찾아간다.** 기본 모드는 SLAM(my_slam)과 동시 실행이라 **지도를 만들면서
동시에 주행**한다 — 이 프로젝트의 최종 지향점(로봇청소기)의 뼈대다.

SLAM 과 Navigation 의 관계를 사람에 비유하면:

- **SLAM (my_slam)** = "여기가 어디고, 나는 지금 어디에 있는가" (지도 + 내 위치)
- **Navigation (my_navigation)** = "그래서 저기까지 **어떻게** 가는가" (경로 + 조종)

```
[입력]                          [Nav2 (이 패키지)]                    [출력]
/map  ← my_slam 이 만드는 지도 ──▶  코스트맵 생성                  /cmd_vel ──▶ 로봇 바퀴
/scan ← 라이다 (실시간 장애물) ──▶  전역 경로 계획 (planner)
TF    ← 지도 기준 내 위치      ──▶  실시간 조종     (controller)
목표점 ← RViz 에서 클릭        ──▶  막히면 복구     (behaviors)
```

## 2. 사전 지식 — Nav2 의 핵심 개념 5가지

### 2.1 코스트맵(costmap): "지도"를 "주행 관점의 위험도 지도"로 변환

SLAM 이 만드는 지도는 "벽이 있다/없다"만 담는다. 주행하려면 여기에
**"로봇이 여기로 지나가도 되는가"** 라는 판단이 얹혀야 한다. 그것이 코스트맵이다.
각 픽셀에 0(안전)~254(충돌) 비용을 매긴 지도이며, 레이어를 겹쳐 만든다:

```
static_layer    : SLAM/저장 지도의 벽          → 비용 254 (절대 불가)
obstacle_layer  : 라이다에 지금 보이는 장애물   → 비용 254 (지도에 없던 의자, 사람 등)
camera_layer    : 카메라 depth 점 중 높이 2.5~25cm → 비용 254 (라이다 평면보다 낮거나 튀어나온 것)
inflation_layer : 위 장애물 주변을 부풀림       → 벽에서 멀수록 비용 감소
keepout_filter  : 사람이 그린 금지 구역·가상 벽 → 비용 254 (거울·유리처럼 센서가 못 보는 곳, my_web_api.md 4.18)
```

**camera_layer (카메라 회피 V1, 2026-11-12)** — 라이다는 13.5cm 높이 평면만 보므로, depth 점 구름
(`/camera/points`, my_vision `depth_cloud_node` — my_vision.md 4.7)을 별도 장애물 층으로 넣었다.
- **왜 라이다 층과 따로인가**: 장애물 층은 "센서 → 점" 광선이 지나간 칸을 비우는데(clearing), 그 층이 찍은 칸만 지운다.
  한 층에 섞으면 카메라 광선이 라이다가 찍은 장애물을 지울 수 있다. 층을 나누면 서로 못 지우고, 최종 지도는 최댓값으로 합쳐진다.
- **같은 토픽을 두 소스로**: `camera_mark`(높이 2.5~25cm 점만 장애물로 찍기 — 바닥과 로봇 키 14.3cm 보다 높은 것 제외) +
  `camera_clear`(바닥 점까지 포함해 비우기만 — "그 바닥까지 시야가 트였다"는 증거라 사람이 지나간 자리를 지운다).
  높이 거르기만 쓰면 바닥 점이 버려져 비우기 광선도 사라지기 때문이다.
- **최소 높이 2.5cm (바닥 실측, 2026-11-18)**: 녹화한 depth 로 빈 바닥 점 높이를 거리별로 쟀다
  (`my_vision/tools/depth_floor_check.py`). 1.25m 안 바닥 점은 중앙값 +0.6~0.9cm, 주행 중 최고 +2.5cm
  (카메라 앞뒤 기울기 오차 0.5°, 출발·정지 때 차체 숙임 0.1~1.0°). 기준별로 빈 바닥이 장애물로 찍힌 프레임: 1.5cm 75% / 2.0cm 7% / **2.5cm 1%** / 4cm 0%.
  처음 값 4cm(책상 측정 임시값)에서는 맨발 발가락(높이 1.2~2.4cm)을 끝에서 ~10cm 못 봐서 로봇이 발을 거의 쳤다 → 2.5cm 로 ~5cm.
  그보다 낮은 것(맨발 발가락 끝·전선·얇은 문턱)은 바닥 잡음과 구분이 안 돼 여전히 못 본다.
  참고: 이 집 바닥(반들반들한 마루)은 카메라가 낮은 각도로 보면 적외선이 반사돼 거의 depth 가 없다 — 물체 면은 잘 찍힘.
- **가까운 곳은 카메라가 지우지 않음 (`camera_clear.raytrace_min_range` 0.30, 2026-11-18)**: 렌즈가 바닥에서 7cm 라
  카메라 앞 ~20cm 는 안 보인다 (depth_cloud min_range 0.2). 장애물 층의 지우기는 **2D** 라, 로봇이 다가가 낮은 장애물이
  안 보이는 곳에 들어가면 그 너머 벽까지 가는 시선이 높이와 상관없이 장애물 칸을 지운다 → 선풍기 받침(높이 5cm, 4cm 기준으로도
  보였음)에 다가간 뒤 도착 회전하다 걸려 헛돎. 카메라에서 30cm 안 칸은 지우지 않고, 로봇이 물러나 다시 보면 지운다.
  대가: 가까이서 찍힌 뒤 치운 물체(사람 발)는 로봇이 물러날 때까지 남는다 (Nav2 복구 동작의 후진으로 풀림).
- 카메라는 앞 약 69° 만 본다. 시야를 벗어난 장애물은 지워지지 않고 남는다(창 3m 밖으로 나가면 사라짐) — 회전해도 잊지 않는 효과.
- 낭떠러지(책상 끝·계단)는 "바닥보다 낮은 점"이라 장애물로 찍지 않는다 — 범위 밖 (필요하면 별도 기능).
- 검증 (책상 위, 로봇 정지): 층을 하나씩 꺼 local costmap 비교 — 카메라 층이 앞 0.8m 의자 등받이를 라이다와 같은 자리에
  찍고, 앞 책상 면(0.2~0.4m)은 찍지 않음.

![local costmap: 라이다만 / 카메라만 / 합침](images/avoid_v1_costmap.png)

**inflation(부풀림)이 필요한 이유**: 로봇은 점이 아니라 크기가 있는 물체다.
벽에 딱 붙은 경로를 만들면 몸통이 긁는다. 그래서 장애물 주변 `inflation_radius`
(0.55m) 안에 "가능하면 피하라"는 완충 비용을 깐다. 경로는 자연히 벽에서
여유를 두고 그려진다.

**footprint**: 코스트맵이 충돌 판정에 쓰는 "로봇의 외형"이다. 처음엔 표준 burger 반경
0.105m 원으로 임시 설정했다가, **2026-09-08 실측 다각형으로 교체**했다: base_footprint(바퀴 축
중심) 기준 앞 +0.062m(카메라 전면이 가장 앞), 뒤 −0.220m, 좌우 ±0.090m 의 직사각형. 이 로봇은
낮고 길어(전장 28cm) 원 하나로는 뒤쪽이 잘려 실제로 부딪힐 수 있었다. 외형보다 작게 잡으면
부딪히고, 크게 잡으면 좁은 통로를 못 지나가므로 실측값을 그대로 쓴다.

코스트맵은 두 개를 따로 돌린다:

| | global_costmap | local_costmap |
|---|---|---|
| 범위 | 지도 전체 | 로봇 주변 3×3m (따라다님) |
| 기준 frame | `map` | `odom` (지도 보정 점프에 안 흔들리게) |
| 용도 | 전역 경로 계획 | 실시간 회피 |
| 갱신 | 1Hz | 5Hz |

### 2.2 전역 플래너(planner): 지도에서 길 찾기

"현재 위치 → 목표점"의 경로를 global costmap 위에서 계산한다. 우리는 NavFn
플러그인(다익스트라 알고리즘)을 쓴다 — 내비게이션 앱이 지도에서 길을 찾는 것과
같은 문제다. 비용이 낮은 픽셀을 따라 최단 경로를 찾으므로, inflation 덕에
자연스럽게 벽과 거리를 둔 경로가 나온다.
`allow_unknown: true` (Nav2 기본값 그대로) 가 중요하다 — SLAM 동시 주행에서는 아직 탐사 안 한
회색 영역으로도 경로를 계획할 수 있어야 하기 때문이다(로봇청소기가 미지의
방으로 들어가는 상황).

### 2.3 로컬 플래너/컨트롤러(controller): 경로를 바퀴 속도로

전역 경로는 "선"일 뿐이다. 이걸 따라가는 **실제 속도 명령**을 만드는 것이
controller(우리는 DWB 플러그인)다. DWB 의 동작 원리가 재미있다:

1. 지금 낼 수 있는 속도 후보를 수백 개 샘플링 (전진 20단계 × 회전 40단계)
2. 각 후보로 1.5초간 움직이면 어떻게 되는지 시뮬레이션
3. 여러 심사위원(critic)이 **벌점**을 매김: 경로에서 벗어났나(PathAlign), 장애물에 가까운가
   (BaseObstacle), 목표 쪽을 향하지 않나(GoalAlign) 등 — 파라미터의 `critics` 목록.
   각 벌점에 가중치(`*.scale`)를 곱해 더하고, 충돌하는 후보는 탈락
4. **합계가 가장 낮은** 후보의 속도를 출력. 이걸 초당 10번 반복

즉 **매 순간 "가능한 미래 수백 개를 그려보고 최선을 고르는"** 방식이다.
지도에 없던 장애물이 나타나도 로컬 코스트맵에 반영되는 즉시 다음 계산부터
피해 간다.

### 2.4 행동 트리(BT Navigator)와 복구 동작(behaviors)

전체 흐름을 지휘하는 것은 **행동 트리(behavior tree)** 다. 기본 트리의 논리:

```
목표 수신 → [경로 계산 → 경로 추종] 반복 (1초마다 재계획)
              └─ 실패하면 → 그 단계의 코스트맵만 지우고 한 번 더
                   └─ 그래도 실패하면 → 복구 동작을 한 번에 하나씩 차례로, 매번 재시도 (최대 6번):
                        코스트맵 둘 다 초기화 → 제자리 회전(spin 90°) → 대기(wait 5초)
                        → 후진(backup 30cm) → 다시 처음부터
```

복구 동작이 중요한 이유: 실제 환경에서는 반드시 막히는 순간이 온다(사람이
지나감, 라이다 노이즈로 유령 장애물이 낌 등). 그때 포기하지 않고 "시야를
새로고침하고(회전), 지나가길 기다리고(대기), 빠져나와서(후진), 다시 시도"하는 것이 자율주행의 강건함을
만든다.

### 2.5 lifecycle 노드와 cmd_vel 파이프라인

Nav2 노드들은 일반 노드와 달리 **lifecycle(생명주기) 노드**다 — 생성(Creating)
→ 구성(Configuring) → 활성(Activating) 단계를 거치며, `lifecycle_manager` 가
전체를 순서대로 깨운다. 로그에서 본 "Managed nodes are active" 가 "전원 켜짐"
신호다. 산업 표준다운 설계로, 시스템 전체를 안전하게 켜고 끌 수 있다.

최종 속도 명령이 로봇까지 가는 길 (원격 구조 주의):

```
controller(DWB) → /cmd_vel_nav → velocity_smoother → /cmd_vel → [Tailscale] → Pi → 바퀴
```

velocity_smoother 는 급가속/급정지를 하드웨어 한계(가감속 제한) 안으로
다듬는다. 모터 보호 + 오도메트리 미끄러짐 방지 효과.

## 3. 코드 구조와 사용 패키지

```
remote_pc/src/my_navigation/
├── package.xml / CMakeLists.txt        # 설정/런치만 담는 패키지 (소스 코드 없음)
├── config/
│   └── nav2_params.yaml                # ★ Nav2 전체 노드의 파라미터 (핵심 파일)
├── launch/
│   └── navigation.launch.py            # SLAM 동시 실행(기본) / 저장 지도 모드(+자동 위치 찾기 relocalize) + 카메라 점 구름 노드(camera_obstacles)
└── rviz/
    └── nav.rviz                        # 코스트맵/경로/footprint 시각화 설정
```

my_slam 과 마찬가지로 소스 코드가 없다 — 검증된 표준 스택(Nav2)을 파라미터로
우리 로봇에 맞게 조립한다. 사용 패키지:

| 패키지 | 역할 |
|---|---|
| **nav2_bringup** | Nav2 표준 런치(navigation_launch.py, localization_launch.py) 재사용 |
| nav2_planner (NavFn) | 전역 경로 계획 (다익스트라) |
| nav2_controller (DWB) | 로컬 플래너 — 속도 샘플링+시뮬레이션+채점 |
| nav2_costmap_2d | global/local 코스트맵 |
| nav2_behaviors / bt_navigator | 복구 동작 / 행동 트리 지휘 |
| nav2_velocity_smoother | cmd_vel 을 가감속 한도로 다듬기 |
| nav2_amcl + nav2_map_server | 저장 지도 모드에서의 위치추정 (모드 2에서만) |
| **my_localization** (자체) | 저장 지도 모드의 **초기 위치 자동 찾기** — 스캔을 지도 전체에 맞춰 `/initialpose` 발행 (docs/my_localization.md) |
| my_slam | 기본 모드에서 지도+위치 제공 (slam_toolbox) |

## 4. 파라미터 작성 기준 — 어디서 온 값인가

`nav2_params.yaml` 은 두 출처를 합쳐 만들었다:

1. **구조/기본값**: Humble 공식 `nav2_bringup` 기본 파라미터.
   (컨테이너의 ROBOTIS turtlebot3_navigation2 파라미터는 구버전 잔재가 있어
   구조는 공식 쪽을 신뢰: `recoveries_server`(Galactic 명칭), `use_sim_time: True`
   오기 등을 확인함)
2. **로봇 고유 수치**: ROBOTIS burger 검증값 — 최대속도 0.22m/s,
   차동구동이라 y 방향 샘플 0, 회전 샘플 40, 제어주기 10Hz.

우리가 의도적으로 바꾼 것:

| 파라미터 | 값 | 이유 |
|---|---|---|
| `robot_base_frame` | `base_footprint` | slam_toolbox 와 프레임 규약 통일 (프로젝트 공통) |
| `controller_frequency` | 10.0 | ROBOTIS TB3 검증값. cmd_vel 이 VPN 을 건너는 원격 구조라 과한 주기보다 안정성 |
| `max_vel_x`·`max_speed_xy`, `max_velocity` | 0.22 (smoother 도 0.22) | burger 하드웨어 최대 = 웹 조이스틱 최대 (2026-11-15 0.15 → 11-16 0.22, 평소 속도는 슬라이더로). 웹 속도 조절이 `/speed_limit`(SpeedLimit, m/s)으로 이 값의 20~100% 를 보내고 DWB 가 같은 비율로 회전 한도도 줄인다 → 자동 주행 = 조이스틱 속도 (my_web_api 4.24). velocity_smoother 는 하드웨어 한계 0.22 그대로 |
| `movement_time_allowance` | 30.0 | 기본 10초 — 속도 조절 최저 20%(0.044 m/s)에서도 진행 검사(0.5 m)가 실패로 끊지 않게 |
| costmap `filters` | `keepout_filter` (local·global) | 금지 구역 마스크(`/costmap_filter_info` → `/keepout_filter_mask`, 웹 백엔드가 발행). 필터는 inflation 뒤에 적용돼 여유 폭이 붙지 않는다 |
| costmap `plugins` | obstacle + **camera_layer** + inflation | 라이다 층 + 카메라 깊이 층(2D ObstacleLayer 두 개, 2.1). 3D voxel_layer 대신 2D 층 + 높이 필터 — 로봇이 낮아(14cm) 높이 구분이 거의 필요 없음. 단 2D 지우기의 부작용(가까운 낮은 장애물이 지워짐)은 `raytrace_min_range` 로 막음 |
| `footprint` | 앞 0.062 / 뒤 −0.220 / 좌우 ±0.090 | **실측 다각형** (2026-09-08). 표준 robot_radius 0.105 원 대체. 뒤는 카메라 USB 케이블 돌출 포함(몸체 CAD 는 −0.165) |
| `xy_goal_tolerance` | **0.07** (기본 0.25) | 도착 판정 반경. 기본값이면 클릭한 곳 25cm 앞에서 "도착" — 실주행에서 목표 27cm 앞 정지 확인(2026-11-14). AMCL 오차(3~5cm)보다 조금 크게 — 더 줄이면 목표 근처에서 맴돌 수 있다. goal checker 와 DWB 양쪽 같은 값 |
| `yaw_goal_tolerance` | **0.15** rad (기본 0.25) | 도착 방향 허용 ≈9° |
| AMCL `z_hit`/`z_rand` · `max_beams` · `sigma_hit` | **0.9/0.1 · 180 · 0.15** (기본 0.5/0.5 · 60 · 0.2) | 좁은 방에서 정지 오차 8.7cm → 1~5cm. 실주행 녹화를 AMCL 에 다시 흘려 넣어 비교해 고름 (troubleshooting 2026-11-15, `my_localization/tools/replay_amcl.py`) |

기본값 그대로지만 알아둘 것: `allow_unknown: true` — 미탐사 영역으로도 경로를 계획한다. SLAM 동시 주행에
필요하므로 끄지 말 것.

## 5. 실행 방법

### 모드 1 — SLAM 하면서 주행 (기본)

```bash
docker compose exec remote-pc bash
export DISPLAY=:1        # VNC 세션에 RViz 표시
ros2 launch my_navigation navigation.launch.py
```

RViz 상단 툴바의 **"2D Goal Pose"** 를 클릭하고 지도 위 목표 지점을 찍으면
(누른 채 드래그 = 도착 방향 지정) 로봇이 출발한다. 내부적으로는
RViz → `/goal_pose` 토픽 → bt_navigator 가 받아 행동 트리 시작.

> ⚠️ 목표를 찍는 순간 **실제 로봇이 움직인다.** 처음에는 로봇 주변을
> 확보하고 짧은 거리부터 테스트할 것.

### 모드 2 — 저장된 지도로 주행 (지도 완성 후)

```bash
ros2 launch my_navigation navigation.launch.py \
    use_slam:=false map:=/overlay_ws/maps/my_map.yaml
```

slam_toolbox 대신 map_server(저장 지도) + AMCL(파티클 필터 위치추정)이 뜬다.
AMCL 은 "대략 여기쯤" 이라는 초기 위치를 받아야 그 근처를 추적한다 — 이 초기 위치를
**my_localization 의 relocalizer 가 자동으로 만든다** (마지막 위치 확인 → 안 맞으면 지도 전체 검색,
로봇을 들어 옮기면 '위치 잃음' 감지 후 다시 찾기 — docs/my_localization.md).
확신이 없을 때만 RViz "2D Pose Estimate"(또는 웹 「초기 위치」)로 직접 지정. 끄기: `relocalize:=false`.

> 지도 저장은 `map_saver_cli ... --free 0.196` — nav2 기본값(0.25)이면 미탐사 영역이 다시 불러올 때
> 빈 칸으로 읽힌다 (troubleshooting 2026-11-14).

## 6. 검증 기록 (2026-07-07, 실물 로봇 연결 상태)

- colcon 빌드 성공 (my_slam → my_navigation 의존 순서 인식)
- 전체 lifecycle 활성화 확인: controller → smoother → planner → behaviors →
  bt_navigator → waypoint_follower → velocity_smoother → **"Managed nodes are active"**
- `/global_costmap/costmap` publish 확인 (해상도 0.05m)
- `/scan` 5Hz 수신 확인 (SLAM 과 동시 동작)
- 실제 목표점 주행은 이때는 하지 않음 (로봇이 물리적으로 움직이는 시험이라 사용자 입회 하에 진행)
  → **2026-11-14 첫 바닥 실주행**에서 저장 지도 클릭 주행 확인. 그때 나온 문제와 수정은
  troubleshooting 2026-11-14·11-15 항목

## 7. 트러블슈팅

| 증상 | 원인/해결 |
|---|---|
| RViz 에서 코스트맵이 안 보임 | Map 디스플레이 Durability 를 Transient Local 로 (nav.rviz 반영됨) |
| 목표를 찍어도 안 움직임 | ① lifecycle 활성화 확인 (`Managed nodes are active` 로그) ② TF 확인: map→odom(slam), odom→base_footprint(로봇) 둘 다 있어야 함 |
| 좁은 통로에서 경로가 안 나옴 | inflation_radius(0.55) 가 통로 폭 대비 과함 → 낮추거나 footprint 실측 반영 |
| 주행이 뚝뚝 끊김 | 원격(VPN) 지연 가능성. controller_frequency 를 낮추거나 (이미 10Hz) 네트워크 상태 확인 |
| 벽에 스치거나 좁은 곳을 못 지나감 | footprint 가 실물과 다름 — ★ 실측 교체 (4장) |
| 토픽은 보이는데 데이터 수신 0 | zenoh 브리지 재시작 (troubleshooting.md 참고). 종료한 노드 토픽이 남아 보이면 `ros2 daemon stop && ros2 daemon start` |

## 8. 현재 한계와 다음 단계

1. ~~footprint 실측 교체~~ → **완료 (2026-09-08)**: 실측 직사각형 반영. 실주행에서 좁은
   통로 통과·벽 여유를 보고 inflation_radius(0.55) 와 함께 미세 조정.
2. ~~URDF 보정과 연동~~ → **완료 (2026-08)**: LDS 실측 보정 URDF 가 Pi 에
   배포되어 지도·코스트맵 정확도의 기반은 확보됨 (description.md 참고).
3. **실주행 튜닝** — 실제 목표점 주행에서 DWB critic 가중치, inflation 을 환경에 맞게 조정.
   goal tolerance 는 0.25 → 0.07 로 줄임 (2026-11-14, 목표 앞 정지 문제) — 바닥에서 맴돎 없는지 확인 남음.
4. **robot_localization(EKF)** — 보류. TurtleBot3 가 이미 IMU 회전 융합 중(`use_imu: true` — 거리는 바퀴, 회전각은 IMU), 실주행 검증 후 필요 시 착수.
5. **Vision AI 연동** — ① 깊이 층(camera_layer) ✅ 구현 (2026-11-12, 바닥 실측 조정 남음).
   ② 의미 층(검출 물체 종류별 여유·사람 근처 감속) — vision_avoidance_design.md V2~V4.
