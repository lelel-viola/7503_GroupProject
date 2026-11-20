#!/usr/bin/env bash
# 一键把比赛要用的东西装到树莓派上（ROS 2 Jazzy / Ubuntu 24.04 / RPi 5）。
#
#   bash install.sh              # 装依赖 + 建工作区 + colcon build
#   bash install.sh --no-build   # 只装依赖
#
# 这个脚本只做三件事，不碰 /etc、不删任何东西：
#   1. apt + rosdep 装 ROS 依赖
#   2. 把 pi_stack/src 链到 ~/lidar_ros_ws/src，把 oradar_ros 放进同一工作区
#   3. colcon build 并 source
set -euo pipefail

REPO=$(cd "$(dirname "$0")" && pwd)
WS=${WS:-$HOME/lidar_ros_ws}
ROS_DISTRO=${ROS_DISTRO:-jazzy}
BUILD=1
[ "${1:-}" = "--no-build" ] && BUILD=0

echo "== 仓库: $REPO"
echo "== 工作区: $WS"
echo "== ROS: $ROS_DISTRO"

if [ ! -f "/opt/ros/$ROS_DISTRO/setup.bash" ]; then
    echo "找不到 /opt/ros/$ROS_DISTRO —— 先按 docs/setup/rsi-bd-11_ros2_setup.txt 装 ROS 2 $ROS_DISTRO" >&2
    exit 1
fi

# 从 Windows 拷过来的 zip/tar 会带着 CRLF，shebang 变成 `python3\r` 后节点直接
# exit 127（lift_bridge.py 就这样在 Pi 上死过一次）。git 用户因为 .gitattributes
# 里写了 eol=lf 不会遇到，其它人会。
find "$REPO" -type f \( -name '*.py' -o -name '*.sh' -o -name '*.yaml' \) -print0 \
    | xargs -0 -r sed -i 's/\r$//'

echo "== 1/4 apt 依赖"
sudo apt-get update
sudo apt-get install -y \
    python3-pip python3-colcon-common-extensions python3-rosdep \
    python3-opencv python3-numpy python3-yaml \
    ros-$ROS_DISTRO-nav2-bringup ros-$ROS_DISTRO-slam-toolbox \
    ros-$ROS_DISTRO-cartographer-ros ros-$ROS_DISTRO-robot-state-publisher \
    ros-$ROS_DISTRO-tf2-tools ros-$ROS_DISTRO-rviz2 \
    ros-$ROS_DISTRO-cv-bridge ros-$ROS_DISTRO-vision-opencv

echo "== 2/4 rosdep"
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    sudo rosdep init || true
fi
rosdep update --rosdistro "$ROS_DISTRO"
# shellcheck disable=SC1090
source "/opt/ros/$ROS_DISTRO/setup.bash"
rosdep install --from-paths "$REPO/pi_stack/src" "$REPO/ros2_ws/src/oradar_ros" \
               --ignore-src -y --rosdistro "$ROS_DISTRO"

echo "== 3/4 pip"
python3 -m pip install --break-system-packages -r "$REPO/requirements.txt" || \
    python3 -m pip install -r "$REPO/requirements.txt"

echo "== 4/4 工作区"
mkdir -p "$WS/src"
for pkg in game_manager qr_scanner robot_bringup robot_navigation; do
    ln -sfn "$REPO/pi_stack/src/$pkg" "$WS/src/$pkg"
done
ln -sfn "$REPO/ros2_ws/src/oradar_ros" "$WS/src/oradar_ros"
echo "   （软链接：改仓库里的代码不用重新拷贝）"

if [ "$BUILD" = "1" ]; then
    cd "$WS"
    colcon build --symlink-install
    # shellcheck disable=SC1091
    source "$WS/install/setup.bash"
    echo
    echo "构建完成。新开一个终端后先执行："
    echo "    source /opt/ros/$ROS_DISTRO/setup.bash && source $WS/install/setup.bash"
    echo "然后跑自检："
    echo "    python3 $REPO/pi_stack/tools/preflight.py"
fi
