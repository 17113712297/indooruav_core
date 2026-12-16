#!/bin/bash
# ============================================================================
# bringup_avoidance.sh
# 单独启动避障节点（Livox 转换 + 前方障碍暂停/绕行），把全部日志保存到文件
#
# 与 HTTP 起飞流程的区别：这里只起避障相关节点，不动航线追踪节点。
# 用于已经用「启动航线追踪」的 GUI 起飞流程，想要额外补起避障的场合。
#
# 日志位置: ../log/bringup_avoidance/avoidance_<timestamp>.log
# ============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_SRC="$(cd "$SCRIPT_DIR/../.." && pwd)"

LOG_DIR="$SCRIPT_DIR/../log/bringup_avoidance"
mkdir -p "$LOG_DIR"

TIMESTAMP=$(date +%Y%m%d_%H%M%S)
LOG_FILE="$LOG_DIR/avoidance_${TIMESTAMP}.log"

source "$WS_SRC/../devel/setup.bash" --extend || exit $?

# 避障配置路径：优先用 rospack 解析，失败则退回源码树相对路径
AVOIDANCE_PKG="$(rospack find indooruav_avoidance 2>/dev/null || echo "$WS_SRC/indooruav_avoidance")"
CONFIG_FILE="$AVOIDANCE_PKG/config/spatial_observation.yaml"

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

echo "=============================================="
echo "  避障节点启动"
echo "  配置: $CONFIG_FILE"
echo "  cloud_frame=$CLOUD_FRAME  source_ros_clock=$SOURCE_ROS_CLOCK"
echo "  detour_enabled=$DETOUR_ENABLED  detour_scan_ascent=$SCAN_ASCENT"
echo "  日志文件: $LOG_FILE"
echo "=============================================="

# 用 script 创建伪终端，roslaunch 以为连的是真终端，日志完整输出
printf -v LAUNCH_COMMAND '%q ' roslaunch indooruav_avoidance forward_obstacle_pause.launch \
    "config:=$CONFIG_FILE" \
    "detour_enabled:=$DETOUR_ENABLED" \
    "forward_pause_cloud_frame:=$CLOUD_FRAME" \
    "forward_pause_source_ros_clock:=$SOURCE_ROS_CLOCK" \
    "$@"
script -q -e -c "$LAUNCH_COMMAND" "$LOG_FILE"
launch_status=$?

# 清除 ANSI 转义码（颜色、加粗、窗口标题等）
sed -i -E \
    -e 's/\x1b\[[0-9;]*[a-zA-Z]//g' \
    -e 's/\x1b\][^\x07]*\x07//g' \
    "$LOG_FILE"

echo "日志已保存: $LOG_FILE"
exit "$launch_status"
