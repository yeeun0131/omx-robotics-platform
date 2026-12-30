#!/usr/bin/env bash
# 실제 OMX-F를 ROS 2로 제어하며 디지털 트윈을 실행한다.
cd "$(dirname "$0")/../twin_drawing" || exit 1
ROS_SETUP="${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
if [ ! -f "$ROS_SETUP" ]; then
  echo "ROS 2 Jazzy가 없습니다. 먼저 bash install_ros.sh 를 실행하세요."; exit 1
fi
source "$ROS_SETUP"
if ! ros2 pkg prefix open_manipulator_bringup >/dev/null 2>&1; then
  echo "OMX 드라이버가 없습니다. 먼저 bash install_ros.sh 를 실행하세요."; exit 1
fi
# 같은 네트워크의 다른 ROS 프로그램이 이 팔을 움직이지 못하게 한다.
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

echo "OMX-F를 찾는 중입니다..."
PORT="$(python3 server.py --find omx_f ${DEVICES:+--devices "$DEVICES"})" || exit 1
echo "OMX-F: $PORT"
echo
echo "이제 OMX-F에 힘이 들어가 현재 자세로 고정됩니다."
echo "주변을 비우고, 팔을 손으로 가볍게 받친 뒤 Enter를 누르세요. (취소: Ctrl+C)"
read -r || exit 1

LOG="$(mktemp /tmp/omx_f_driver.XXXX.log)"
# 별도 그룹으로 실행해 Ctrl+C를 눌러도 팔이 갑자기 떨어지지 않게 한다.
setsid ros2 launch open_manipulator_bringup omx_f_follower_ai.launch.py port_name:="$PORT" >"$LOG" 2>&1 &
DRIVER=$!
stop_driver() {
  trap '' INT TERM HUP
  kill -INT -- "-$DRIVER" 2>/dev/null
  for _ in $(seq 50); do kill -0 "$DRIVER" 2>/dev/null || break; sleep 0.2; done
  kill -KILL -- "-$DRIVER" 2>/dev/null
}
trap 'stop_driver; exit 1' TERM HUP
trap ':' INT
echo "드라이버 기록: $LOG"
python3 server.py --ros "$PORT" ${DEVICES:+--devices "$DEVICES"} "$@"

echo
echo "팔은 아직 고정돼 있습니다. 끝내면 힘이 풀려 팔이 아래로 떨어질 수 있습니다."
echo "팔을 손으로 받친 뒤 Enter를 누르세요."
read -r
stop_driver
echo "종료했습니다."
