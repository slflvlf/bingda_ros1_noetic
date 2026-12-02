#!/bin/bash
# ==============================================================================
# mapping_and_record.sh — 建图 + 全传感器 rosbag 录制一键脚本（ROS1 Noetic / Rock 5B）
# ------------------------------------------------------------------------------
# 用法:
#   bash mapping_and_record.sh [会话名] [--usb-cam] [--points] [--points-hz N] [--joy]
#
#   会话名       默认 mapping_YYYYMMDD_HHMMSS
#   --usb-cam    额外启动普通 USB 相机 (/dev/video1, /image_raw) 并录制
#   --points     额外录制彩色点云（经节流降频，默认 1Hz）
#   --points-hz  点云录制频率，默认 1.0（车慢，1Hz 足够；原始约 10Hz）
#   --joy        仅当手柄接收器接在 ROS 主机（/dev/input/js0）时才用；
#                本机手柄接收器直连 STM32、不经过 ROS，故 /cmd_vel 为空，不要加此选项。
#                速度/角速度由 STM32 经串口回传，已包含在 core bag 的 /odom.twist 中。
#
# 启动内容（各节点只起一次）:
#   1) robot_slam_laser.launch -> 底盘 + 单线雷达 + gmapping
#      （该 launch 内部已 include base_control.launch 与 lidar.launch，勿再单独启动底盘/雷达）
#   2) astrapro_launch/astras.launch -> Astra 深度相机 (RGB + depth + 彩色点云)
#   3) 可选手柄遥控 -> teleop.launch teleop:=joy，发布 /cmd_vel（脚本自动录制）
#   4) rosbag record -> core.bag（定位/雷达/地图）+ vision.bag（RGB/depth 图像）
#
# 输出:
#   ~/bags/mapping/<会话>_core.bag
#   ~/bags/mapping/<会话>_vision.bag
#   ~/bags/mapping/<会话>_points.bag   (仅 --points，已降频到 --points-hz)
#   ~/maps/<会话>.pgm 与 .yaml
#   ~/bags/mapping/<会话>_*.log        （各节点日志，排错用）
#
# 空间提醒:
#   RGB+depth 图像约 0.2~0.5 GB/分钟；彩色点云原始约 3 GB/分钟，
#   经 --points-hz 1.0 节流后约 0.3 GB/分钟。
#   录制前确保 df -h / 可用 > 5GB。
#
# 操作:
#   脚本就绪后，在另一个终端启动遥控器发布 /cmd_vel；
#   建图完成后回到本终端按 Enter（或 Ctrl+C）停止并自动保存地图。
# ==============================================================================

SESSION="mapping_$(date +%Y%m%d_%H%M%S)"
USB_CAM=0
POINTS=0
POINTS_HZ=1.0
JOY=0
for arg in "$@"; do
  case "$arg" in
    --usb-cam) USB_CAM=1 ;;
    --points)  POINTS=1 ;;
    --joy)     JOY=1 ;;
    --points-hz)
      # 频率值由下一个参数给出，用 shift 取出
      shift
      if [ -z "$1" ]; then echo "--points-hz 需要一个数字（如 1.0）"; exit 1; fi
      POINTS_HZ="$1"
      ;;
    -h|--help) sed -n '2,38p' "$0"; exit 0 ;;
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

SLAM_PID=""; ASTRA_PID=""; USB_PID=""; JOY_PID=""; THROTTLE_PID=""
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
  # 3) 关闭 roslaunch 主进程与节流节点（roslaunch 会连带关闭其启动的所有节点）
  for p in $SLAM_PID $ASTRA_PID $USB_PID $JOY_PID $THROTTLE_PID; do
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

if [ "$JOY" -eq 1 ]; then
  echo "      启动 ROS 手柄遥控（teleop:=joy，发布 /cmd_vel）..."
  if [ ! -e /dev/input/js0 ]; then
    echo "!! 警告：未检测到 /dev/input/js0。"
    echo "   若手柄接收器直连 STM32（不经 ROS），请去掉 --joy：/cmd_vel 本来就是空的，"
    echo "   实际速度/角速度已由 STM32 经串口回传并写入 /odom.twist，core bag 已录制。"
  fi
  roslaunch robot_description teleop.launch teleop:=joy > "$BAG_DIR/${SESSION}_joy.log" 2>&1 &
  JOY_PID=$!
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
  # 用 topic_tools/throttle 在录制前把点云从约 10Hz 降到 POINTS_HZ，避免 bag 爆炸
  echo "      彩色点云节流到 ${POINTS_HZ} Hz 后录制（原始约 10Hz）..."
  rosrun topic_tools throttle messages /camera/depth_registered/points "$POINTS_HZ" \
    /camera/depth_registered/points_throttled \
    > "$BAG_DIR/${SESSION}_throttle.log" 2>&1 &
  THROTTLE_PID=$!
  sleep 3
  rosbag record -O "$BAG_DIR/${SESSION}_points" /camera/depth_registered/points_throttled \
    > "$BAG_DIR/${SESSION}_bag_points.log" 2>&1 &
  BAG_POINTS_PID=$!
fi

echo
echo "================ 就绪 ================"
if [ "$JOY" -eq 1 ]; then
  echo "ROS 手柄遥控已由脚本启动：按住 enable 键 + 左摇杆移动。"
else
  echo "请用你的手柄接收器遥控机器人建图（接收器直连 STM32，不经 ROS）。"
  echo "速度/角速度由 STM32 经串口回传，已包含在 /odom.twist 中并被 core bag 录制。"
fi
echo "建图完成后回到本终端按 Enter（或 Ctrl+C）停止并保存地图。"
echo "======================================"
read -r || true
stop_all
