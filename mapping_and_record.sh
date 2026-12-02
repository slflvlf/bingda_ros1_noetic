#!/bin/bash
# ==============================================================================
# mapping_and_record.sh — 建图 + 全传感器 rosbag 录制一键脚本（ROS1 Noetic / Rock 5B）
# ------------------------------------------------------------------------------
# 用法:
#   bash mapping_and_record.sh [会话名] [--usb-cam] [--points]
#
#   会话名     默认 mapping_YYYYMMDD_HHMMSS
#   --usb-cam  额外启动普通 USB 相机 (/dev/video1, /image_raw) 并录制
#   --points   额外录制彩色点云 /camera/depth_registered/points（数据量巨大）
#
# 启动内容（各节点只起一次）:
#   1) robot_slam_laser.launch -> 底盘 + 单线雷达 + gmapping
#      （该 launch 内部已 include base_control.launch 与 lidar.launch，勿再单独启动底盘/雷达）
#   2) astrapro_launch/astras.launch -> Astra 深度相机 (RGB + depth + 彩色点云)
#   3) rosbag record -> core.bag（定位/雷达/地图）+ vision.bag（RGB/depth 图像）
#
# 输出:
#   ~/bags/mapping/<会话>_core.bag
#   ~/bags/mapping/<会话>_vision.bag
#   ~/bags/mapping/<会话>_points.bag   (仅 --points)
#   ~/maps/<会话>.pgm 与 .yaml
#   ~/bags/mapping/<会话>_*.log        （各节点日志，排错用）
#
# 空间提醒:
#   RGB+depth 图像约 0.2~0.5 GB/分钟；彩色点云约 3 GB/分钟。
#   录制前确保 df -h / 可用 > 5GB。
#
# 操作:
#   脚本就绪后，在另一个终端启动遥控器发布 /cmd_vel；
#   建图完成后回到本终端按 Enter（或 Ctrl+C）停止并自动保存地图。
# ==============================================================================

SESSION="mapping_$(date +%Y%m%d_%H%M%S)"
USB_CAM=0
POINTS=0
for arg in "$@"; do
  case "$arg" in
    --usb-cam) USB_CAM=1 ;;
    --points)  POINTS=1 ;;
    -h|--help) sed -n '2,32p' "$0"; exit 0 ;;
    -*)        echo "未知选项: $arg"; exit 1 ;;
    *)         SESSION="$arg" ;;
  esac
done

BAG_DIR="$HOME/bags/mapping"
MAP_DIR="$HOME/maps"
mkdir -p "$BAG_DIR" "$MAP_DIR"

if [ -f /opt/ros/noetic/setup.bash ]; then source /opt/ros/noetic/setup.bash; fi
if [ -f "$HOME/catkin_ws/devel/setup.bash" ]; then source "$HOME/catkin_ws/devel/setup.bash"; fi

AVAIL_MB=$(df -m / | tail -1 | awk '{print $4}')
echo "根目录可用空间: ${AVAIL_MB} MB"
if [ "$AVAIL_MB" -lt 5000 ]; then
  echo "!! 可用空间不足 5GB，点云 bag 会快速吃满磁盘，建议先清理/扩容"
fi

SLAM_PID=""; ASTRA_PID=""; USB_PID=""
BAG_CORE_PID=""; BAG_VISION_PID=""; BAG_POINTS_PID=""
STOPPED=0

stop_all() {
  [ "$STOPPED" -eq 1 ] && return
  STOPPED=1
  echo
  echo "=== 停止录制与节点 ==="
  # 1) 先停 rosbag：必须发 SIGINT 让它写完索引，kill -9 会损坏 bag
  for p in $BAG_CORE_PID $BAG_VISION_PID $BAG_POINTS_PID; do
    [ -n "$p" ] && kill -INT "$p" 2>/dev/null
  done
  sleep 4
  # 2) 趁 gmapping 还活着保存地图
  echo "保存地图 ..."
  rosrun map_server map_saver -f "$MAP_DIR/$SESSION" 2>&1 || echo "!! 地图保存失败（gmapping 是否成功启动？）"
  # 3) 关闭 roslaunch 主进程（它会连带关闭其启动的所有节点）
  for p in $SLAM_PID $ASTRA_PID $USB_PID; do
    [ -n "$p" ] && kill "$p" 2>/dev/null
  done
  sleep 2
  echo "=== 完成 ==="
  echo "产物清单:"
  ls -lh "$BAG_DIR/${SESSION}"* "$MAP_DIR/${SESSION}"* 2>/dev/null || true
}
trap stop_all INT TERM

echo "会话: $SESSION"
echo "[1/3] 启动 底盘 + 雷达 + gmapping（单条 launch 全包含）..."
roslaunch robot_navigation robot_slam_laser.launch slam_methods:=gmapping > "$BAG_DIR/${SESSION}_slam.log" 2>&1 &
SLAM_PID=$!

echo "[2/3] 启动 Astra 深度相机 ..."
roslaunch astrapro_launch astras.launch > "$BAG_DIR/${SESSION}_astra.log" 2>&1 &
ASTRA_PID=$!

if [ "$USB_CAM" -eq 1 ]; then
  echo "      启动 USB 相机 /dev/video1 ..."
  roslaunch robot_vision robot_camera.launch device:=video1 > "$BAG_DIR/${SESSION}_usb.log" 2>&1 &
  USB_PID=$!
fi

sleep 10
echo "当前话题数: $(rostopic list 2>/dev/null | wc -l)"
rostopic list 2>/dev/null | grep -E '^/(scan|odom|camera/rgb/image_raw|camera/depth/image_raw)$' || true

echo "[3/3] 开始录制 rosbag ..."
rosbag record -O "$BAG_DIR/${SESSION}_core" \
  /scan /odom /tf /tf_static /cmd_vel /map /map_metadata /battery /rosout \
  > "$BAG_DIR/${SESSION}_bag_core.log" 2>&1 &
BAG_CORE_PID=$!

VISION_TOPICS="/camera/rgb/image_raw /camera/depth/image_raw"
if [ "$USB_CAM" -eq 1 ]; then VISION_TOPICS="$VISION_TOPICS /image_raw"; fi
rosbag record -O "$BAG_DIR/${SESSION}_vision" $VISION_TOPICS \
  > "$BAG_DIR/${SESSION}_bag_vision.log" 2>&1 &
BAG_VISION_PID=$!

if [ "$POINTS" -eq 1 ]; then
  echo "!! 彩色点云录制已开启：约 3 GB/分钟，注意磁盘空间"
  rosbag record -O "$BAG_DIR/${SESSION}_points" /camera/depth_registered/points \
    > "$BAG_DIR/${SESSION}_bag_points.log" 2>&1 &
  BAG_POINTS_PID=$!
fi

echo
echo "================ 就绪 ================"
echo "请在另一个终端启动遥控器，发布 /cmd_vel 进行建图。"
echo "建图完成后回到本终端按 Enter（或 Ctrl+C）停止并保存地图。"
echo "======================================"
read -r || true
stop_all
