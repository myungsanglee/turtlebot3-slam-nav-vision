# =============================================================================
# native/env.sh — 도커 없이(네이티브 Ubuntu 22.04 + ROS 2 Humble) 실행할 때의 환경
#   source native/env.sh
# docker-compose.yml 의 remote-pc/web-api 환경변수와 같은 값을 맞춘다 (CLAUDE.md 3번).
# =============================================================================
_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export TB3_REPO="$_REPO"
export TB3_WS="${TB3_WS:-$HOME/turtlebot3_ws}"      # ROBOTIS 소스 워크스페이스 (DynamixelSDK·turtlebot3_msgs·turtlebot3)

source /opt/ros/humble/setup.bash
[ -f "$TB3_WS/install/setup.bash" ] && source "$TB3_WS/install/setup.bash"
[ -f "$_REPO/remote_pc/install/setup.bash" ] && source "$_REPO/remote_pc/install/setup.bash"

export TURTLEBOT3_MODEL=${TURTLEBOT3_MODEL:-burger}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-30}
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=1           # 로컬 DDS 는 loopback 만 — 호스트 간은 zenoh-bridge 가 담당

# 사용자 설치 도구: zenoh-bridge-ros2dds·pip 패키지(~/.local/bin), Node.js(~/.local/opt/node)
export PATH="$HOME/.local/bin:$HOME/.local/opt/node/bin:$PATH"
