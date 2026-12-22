#!/bin/bash
# 웹 화면을 Pi 를 켤 때 저절로 켜지는 서비스로 등록한다. 바퀴는 화면에서 로봇을 켜기 전에는 움직이지 않는다.
#   bash ~/DD_SLAM/src/dd_ui/install_service.sh            # 등록하고 켜기 (다시 실행해도 된다)
#   bash ~/DD_SLAM/src/dd_ui/install_service.sh remove     # 등록 해제
set -e
UNIT=~/.config/systemd/user/dd-ui.service
WS=$(cd "$(dirname "$(readlink -f "$0")")/../.." && pwd)
export XDG_RUNTIME_DIR=${XDG_RUNTIME_DIR:-/run/user/$(id -u)}
if [ "$1" = remove ]; then
  systemctl --user disable --now dd-ui.service || true
  rm -f "$UNIT"; systemctl --user daemon-reload
  echo '등록을 해제했습니다'; exit 0
fi
[ -f "$WS/install/setup.bash" ] || { echo "먼저 빌드하세요: cd $WS && colcon build --symlink-install"; exit 1; }
mkdir -p "$(dirname "$UNIT")"
{
  echo '[Unit]'
  echo 'Description=DD robot web UI'
  echo 'StartLimitIntervalSec=0'
  echo '[Service]'
  # 노트북 RViz 와 통신하도록 지금 터미널의 ROS 설정을 그대로 쓴다
  for v in ROS_DOMAIN_ID ROS_STATIC_PEERS ROS_AUTOMATIC_DISCOVERY_RANGE RMW_IMPLEMENTATION DD_MAPS_DIR; do
    [ -n "${!v}" ] && echo "Environment=\"$v=${!v}\""
  done
  echo "ExecStart=/bin/bash -c 'source /opt/ros/jazzy/setup.bash; source \"$WS/install/setup.bash\"; exec \"$WS/install/dd_ui/lib/dd_ui/web_ui\"'"
  echo 'Restart=always'
  echo 'RestartSec=3'
  echo 'KillMode=mixed'          # 먼저 화면에만 알려 로봇을 순서대로 끄게 하고, 남은 것은 모두 정리한다
  echo 'TimeoutStopSec=25'
  echo '[Install]'
  echo 'WantedBy=default.target'
} > "$UNIT"
sudo loginctl enable-linger "$(id -un)"    # 로그인하지 않아도 (노트북 없이도) 켜지게
systemctl --user daemon-reload
systemctl --user enable dd-ui.service
systemctl --user restart dd-ui.service
sleep 4
systemctl --user --no-pager --lines=0 status dd-ui.service | head -4
echo; echo "  주소: http://$(hostname -I | awk '{print $1}'):8080"; echo "  PIN : $(cat ~/.ros/dd_ui_pin)"
