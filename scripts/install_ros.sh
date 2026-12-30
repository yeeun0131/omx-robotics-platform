#!/usr/bin/env bash
# Ubuntu 24.04에 ROS 2 Jazzy와 ROBOTIS OMX 드라이버를 설치한다 (한 번만 실행).
# 순서는 ROS 2 공식 설치 문서를 따른다: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
set -eo pipefail
trap 'echo; echo "설치가 중간에 멈췄습니다. 위의 마지막 몇 줄을 복사해 보내 주세요."' ERR
. /etc/os-release
if [ "$VERSION_CODENAME" != noble ]; then echo "Ubuntu 24.04에서만 쓸 수 있습니다 (현재: $PRETTY_NAME)."; exit 1; fi

echo "[1/3] ROS 2 저장소 등록"
sudo apt-get update
sudo apt-get install -y software-properties-common curl
sudo add-apt-repository -y universe
if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
  VER="$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')"
  DEB="$(mktemp --suffix=.deb)"
  curl -fL -o "$DEB" "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${VER}/ros2-apt-source_${VER}.noble_all.deb"
  sudo dpkg -i "$DEB"
fi
sudo apt-get update

echo "[2/3] ROS 2 Jazzy와 OMX 드라이버 설치 (수 GB, 시간이 걸립니다)"
sudo apt-get install -y ros-jazzy-desktop ros-jazzy-open-manipulator-bringup

echo "[3/3] 확인"
source /opt/ros/jazzy/setup.bash
ros2 pkg prefix open_manipulator_bringup >/dev/null
ros2 pkg prefix dynamixel_hardware_interface >/dev/null
id -nG | grep -qw dialout || sudo usermod -aG dialout "$USER"
echo
echo "설치가 끝났습니다. 다음 명령으로 실행하세요: bash run_ros.sh"
