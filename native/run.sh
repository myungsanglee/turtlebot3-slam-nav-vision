#!/usr/bin/env bash
# 도커 없이 zenoh 브리지 + 웹 콘솔을 터미널 하나에서 함께 실행 (docker compose up 대신).
#   native/run.sh               # 종료: Ctrl+C 한 번
#   native/run.sh port:=8081    # 인자는 web_api.launch.py 로 전달
#
# [왜 ros2 launch 하나로 묶지 않나] launch 는 Ctrl+C 때 모든 프로세스에 동시에 종료 신호를 보낸다. 웹 서버는
#   SLAM·Nav2 를 정리하느라 몇 초 걸리는데 브리지가 먼저 죽으면 그동안의 정지 명령(/cmd_vel)이 로봇에 닿지 않는다.
#   그래서 순서를 직접 관리한다 — 켤 때 브리지 → 웹, 끌 때 웹(+SLAM·Nav2) → 브리지.
set -u
set -m      # 자식마다 프로세스 그룹을 나눔: Ctrl+C 가 이 스크립트에만 오고, 백그라운드 자식도 SIGINT 를 받을 수 있다
DIR="$(cd "$(dirname "$0")" && pwd)"
ZENOH_PORT=7447
BRIDGE_LOG="$HOME/.ros/zenoh-bridge.log"      # 브리지 로그는 양이 많아 화면엔 웹 서버 로그만 남긴다

listening() { [ -n "$(ss -Hltn "sport = :$1")" ]; }
alive()     { kill -0 "$1" 2>/dev/null; }
say()       { echo "[run.sh] $*"; }

# 브리지가 두 개면 토픽 주기가 2배가 된다 (troubleshooting 2026-09-08) → 이미 떠 있으면 시작하지 않는다
if listening "$ZENOH_PORT"; then
  say "$ZENOH_PORT 포트가 이미 사용 중 — zenoh 브리지가 떠 있습니다. 다른 터미널의 것을 끄고 다시 실행하세요."
  exit 1
fi

mkdir -p "$(dirname "$BRIDGE_LOG")"; : > "$BRIDGE_LOG"
start_bridge() { "$DIR/run_zenoh_bridge.sh" >> "$BRIDGE_LOG" 2>&1 & BRIDGE=$!; }

STOP=0
WEB=
on_signal() {
  [ "$STOP" = 0 ] && say "종료 중 — 웹 서버·SLAM·Nav2 를 먼저 끄고 브리지를 끕니다 (몇 초 걸림)"
  STOP=1
  [ -n "$WEB" ] && kill -INT -- "-$WEB" 2>/dev/null
}
trap on_signal INT TERM HUP

say "zenoh 브리지 시작 (로그: $BRIDGE_LOG)"
start_bridge
for _ in $(seq 50); do                      # 최대 10초
  listening "$ZENOH_PORT" && break
  { alive "$BRIDGE" && [ "$STOP" = 0 ]; } || break
  sleep 0.2
done

RC=0
if [ "$STOP" = 0 ] && listening "$ZENOH_PORT"; then
  "$DIR/run_web_api.sh" "$@" & WEB=$!
  while alive "$WEB"; do
    wait -n "$WEB" "$BRIDGE" 2>/dev/null     # 둘 중 하나가 끝나거나 신호가 올 때까지
    if alive "$WEB" && ! alive "$BRIDGE"; then
      say "zenoh 브리지가 꺼짐 — 2초 뒤 다시 시작"   # compose 의 restart: always 와 같은 역할
      sleep 2
      start_bridge
    fi
  done
  wait "$WEB" 2>/dev/null; RC=$?
  if [ "$STOP" = 1 ]; then
    RC=0
  else                                      # ros2 launch 는 노드가 죽어도 0 을 돌려주므로 직접 표시한다
    say "웹 서버가 스스로 종료됨 — 위 오류를 확인하세요 (예: 8080 포트를 이미 쓰는 중)"
    [ "$RC" = 0 ] && RC=1
  fi
elif [ "$STOP" = 0 ]; then
  say "zenoh 브리지를 시작하지 못했습니다:"
  tail -n 10 "$BRIDGE_LOG"
  RC=1
fi

if alive "$BRIDGE"; then
  kill -INT -- "-$BRIDGE" 2>/dev/null
  for _ in $(seq 25); do alive "$BRIDGE" || break; sleep 0.2; done      # 최대 5초
  alive "$BRIDGE" && kill -KILL -- "-$BRIDGE" 2>/dev/null
fi
say "종료됨"
exit "$RC"
