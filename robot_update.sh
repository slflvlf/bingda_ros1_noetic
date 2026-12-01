#!/bin/bash
# 机器人一键更新：从 Gitee 拉取 + 编译
# 用法: bash robot_update.sh [catkin工作空间路径]
# 默认工作空间: $HOME/catkin_ws
set -e

CATKIN_WS="${1:-$HOME/catkin_ws}"

if [ -f /opt/ros/noetic/setup.bash ]; then
  source /opt/ros/noetic/setup.bash
fi

cd "$CATKIN_WS/src/bingda_ros1_noetic"
git pull
cd "$CATKIN_WS"
catkin_make

echo "更新与编译完成。若运行节点，请先执行: source $CATKIN_WS/devel/setup.bash"
