#!/usr/bin/env bash
# 도커 없이 웹 콘솔(web-api, :8080) 실행 (compose 의 web-api 서비스와 동일).
# 전제: remote_pc 를 colcon build, web/ 을 npm run build (docs/server_setup.md 네이티브 절)
set -e
source "$(dirname "$0")/env.sh"
mkdir -p "$TB3_REPO/remote_pc/maps"
exec ros2 launch my_web_api web_api.launch.py \
  static_dir:="$TB3_REPO/web/dist" \
  maps_dir:="$TB3_REPO/remote_pc/maps" \
  secrets_dir:="$TB3_REPO/secrets" "$@"
