#!/usr/bin/env bash
# 네이티브 설치 중 관리자 권한이 필요한 부분만 모은 스크립트.  sudo bash native/setup_sudo.sh
#   - vision_msgs        : my_vision (검출 메시지). GPU 없는 환경이면 Vision 은 꺼 두고 써도 됨
#   - image-transport-plugins : RViz 에서 compressed 영상 표시
#   - Tailscale          : 집 Pi(100.71.74.81) ↔ 이 머신. 설치 후 `sudo tailscale up` 으로 로그인
set -e
apt-get update
apt-get install -y ros-humble-vision-msgs ros-humble-image-transport-plugins
command -v tailscale >/dev/null || curl -fsSL https://tailscale.com/install.sh | sh
echo "다음: sudo tailscale up   (표시되는 URL 로 로그인) → tailscale ip -4"
