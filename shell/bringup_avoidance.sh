#!/bin/bash
# ============================================================================
# bringup_avoidance.sh
# 启动避障节点（Livox 转换 + 前方障碍暂停/绕行），把全部日志保存到文件
#
# 日志位置: ../log/bringup_avoidance/avoidance_<timestamp>.log
#
# 两种调用方式：
#   1. GUI「启动避障」直接调用，不带参数；
#   2. bringup_waypoint_tracker.sh 在 HTTP 起飞流程中自动后台调用，并传入
#      forward_obstacle_pause_config / forward_pause_cloud_frame /
#      forward_pause_source_ros_clock / forward_detour_enabled / http_patrol 等参数。
# ============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_SRC="$(cd "$SCRIPT_DIR/../.." && pwd)"

LOG_DIR="$SCRIPT_DIR/../log/bringup_avoidance"
mkdir -p "$LOG_DIR"

TIMESTAMP=$(date +%Y%m%d_%H%M%S)
LOG_FILE="$LOG_DIR/avoidance_${TIMESTAMP}.log"

# 先加载 3D 工作区（livox_ros_driver2 消息），再用 --extend 叠加巡检工作区。
# 这样从 GUI/终端直接启动时 livox_observation.py 也能正常导入消息类型。
if [ -f "$HOME/Project/3D/catkin_ws/devel/setup.bash" ]; then
    source "$HOME/Project/3D/catkin_ws/devel/setup.bash"
fi
source "$WS_SRC/../devel/setup.bash" --extend || exit $?

# 解析调用方传入的参数（与 bringup_waypoint_tracker.sh 的 roslaunch 参数同名）
CONFIG_OVERRIDE=""
CLOUD_FRAME_OVERRIDE=""
SOURCE_CLOCK_OVERRIDE=""
DETOUR_OVERRIDE=""
REQUIRED_OVERRIDE=""
HTTP_PATROL="false"
for arg in "$@"; do
    case "$arg" in
        forward_obstacle_pause_config:=*) CONFIG_OVERRIDE="${arg#*=}" ;;
        forward_pause_cloud_frame:=*) CLOUD_FRAME_OVERRIDE="${arg#*=}" ;;
        forward_pause_source_ros_clock:=*) SOURCE_CLOCK_OVERRIDE="${arg#*=}" ;;
        forward_detour_enabled:=*) DETOUR_OVERRIDE="${arg#*=}" ;;
        required:=*) REQUIRED_OVERRIDE="${arg#*=}" ;;
        http_patrol:=*) HTTP_PATROL="${arg#*=}" ;;
    esac
done

# 避障配置路径：优先用调用方指定 / rospack 解析，失败则退回源码树相对路径
AVOIDANCE_PKG="$(rospack find indooruav_avoidance 2>/dev/null || echo "$WS_SRC/indooruav_avoidance")"
CONFIG_FILE="${CONFIG_OVERRIDE:-$AVOIDANCE_PKG/config/spatial_observation.yaml}"

# 与 http_server.cpp 的 force_avoidance_args 保持一致：
# 从配置读取 cloud_frame 和 source_clock_confirmed，决定点云坐标系与时钟语义
CLOUD_FRAME="$(sed -n "s/^cloud_frame:[[:space:]]*'\{0,1\}\([^'#]*\)'\{0,1\}.*/\1/p" "$CONFIG_FILE" | head -1 | xargs)"
SOURCE_ROS_CLOCK="$(sed -n 's/^source_clock_confirmed:[[:space:]]*\(true\|false\).*/\1/p' "$CONFIG_FILE" | head -1)"
[ "$SOURCE_ROS_CLOCK" = "true" ] && SOURCE_ROS_CLOCK="true" || SOURCE_ROS_CLOCK="false"

# forward_pause_modes 里 climb 或 roof_cruise 为 stage_avoidance 时启用绕行
CLIMB_MODE="$(sed -n 's/^[[:space:]]*climb:[[:space:]]*"\{0,1\}\([a-z_]*\)"\{0,1\}.*/\1/p' "$CONFIG_FILE" | head -1)"
ROOF_MODE="$(sed -n 's/^[[:space:]]*roof_cruise:[[:space:]]*"\{0,1\}\([a-z_]*\)"\{0,1\}.*/\1/p' "$CONFIG_FILE" | head -1)"
if [ "$CLIMB_MODE" = "stage_avoidance" ] || [ "$ROOF_MODE" = "stage_avoidance" ]; then
    DETOUR_ENABLED="true"
else
    DETOUR_ENABLED="false"
fi

SCAN_ASCENT="$(sed -n 's/^detour_scan_ascent:[[:space:]]*\(true\|false\).*/\1/p' "$CONFIG_FILE" | head -1)"
[ "$SCAN_ASCENT" = "true" ] && SCAN_ASCENT="true" || SCAN_ASCENT="false"

# 调用方显式参数优先（HTTP 起飞流程会传入与 waypoint launch 相同的参数）
[ -n "$CLOUD_FRAME_OVERRIDE" ] && CLOUD_FRAME="$CLOUD_FRAME_OVERRIDE"
[ -n "$SOURCE_CLOCK_OVERRIDE" ] && SOURCE_ROS_CLOCK="$SOURCE_CLOCK_OVERRIDE"
[ -n "$DETOUR_OVERRIDE" ] && DETOUR_ENABLED="$DETOUR_OVERRIDE"

# 与 waypoint launch 的 required="$(eval not http_patrol)" 对齐：
# HTTP 起飞流程后台拉起时 required=false，手动单独启动时 required=true
REQUIRED="true"
[ "$HTTP_PATROL" = "true" ] && REQUIRED="false"
[ -n "$REQUIRED_OVERRIDE" ] && REQUIRED="$REQUIRED_OVERRIDE"

echo "=============================================="
echo "  避障节点启动"
echo "  配置: $CONFIG_FILE"
echo "  cloud_frame=$CLOUD_FRAME  source_ros_clock=$SOURCE_ROS_CLOCK"
echo "  detour_enabled=$DETOUR_ENABLED  detour_scan_ascent=$SCAN_ASCENT  required=$REQUIRED"
echo "  日志文件: $LOG_FILE"
echo "=============================================="

# 用 script 创建伪终端，roslaunch 以为连的是真终端，日志完整输出
printf -v LAUNCH_COMMAND '%q ' roslaunch indooruav_avoidance bringup_avoidance.launch \
    "config:=$CONFIG_FILE" \
    "expected_sensor_frame:=$CLOUD_FRAME" \
    "source_ros_clock:=$SOURCE_ROS_CLOCK" \
    "detour_enabled:=$DETOUR_ENABLED" \
    "required:=$REQUIRED"
script -q -e -c "$LAUNCH_COMMAND" "$LOG_FILE"
launch_status=$?

# 清除 ANSI 转义码（颜色、加粗、窗口标题等）
sed -i -E \
    -e 's/\x1b\[[0-9;]*[a-zA-Z]//g' \
    -e 's/\x1b\][^\x07]*\x07//g' \
    "$LOG_FILE"

echo "日志已保存: $LOG_FILE"
exit "$launch_status"
