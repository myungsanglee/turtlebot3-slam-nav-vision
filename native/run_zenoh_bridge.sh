#!/usr/bin/env bash
# 도커 없이 zenoh-bridge-ros2dds 실행 (compose 의 zenoh-bridge 서비스와 동일 설정).
# ★ Pi 와 같은 버전(1.10.0) 이어야 한다.
set -e
source "$(dirname "$0")/env.sh"
exec zenoh-bridge-ros2dds -c "$TB3_REPO/config/zenoh-bridge-server.json5" "$@"
