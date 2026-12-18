#!/bin/bash
# ============================================================================
# bringup_waypoint_tracker.sh
# 启动 waypoint_tracker_node 并将全部日志保存到文件
#
# 日志位置: ../log/bringup_waypoint_tracker/waypoint_tracker_node_<timestamp>.log
# ============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_SRC="$(cd "$SCRIPT_DIR/../.." && pwd)"

LOG_DIR="$SCRIPT_DIR/../log/bringup_waypoint_tracker"
mkdir -p "$LOG_DIR"

TIMESTAMP=$(date +%Y%m%d_%H%M%S)
LOG_FILE="$LOG_DIR/waypoint_tracker_node_${TIMESTAMP}.log"

source "$WS_SRC/../devel/setup.bash" --extend || exit $?

echo "=============================================="
echo "  waypoint_tracker_node 启动"
echo "  日志文件: $LOG_FILE"
echo "=============================================="

# 带避障配置时，避障节点由 bringup_avoidance.sh 独立启动并单独记录到
# ../log/bringup_avoidance/avoidance_<timestamp>.log；本 launch 不再重复拉起避障节点。
AVOIDANCE_ENABLED="false"
for arg in "$@"; do
    case "$arg" in
        forward_obstacle_pause_config:=*) [ -n "${arg#*=}" ] && AVOIDANCE_ENABLED="true" ;;
    esac
done

if [ "$AVOIDANCE_ENABLED" = "true" ]; then
    echo "  避障节点后台启动，日志目录: $SCRIPT_DIR/../log/bringup_avoidance"
    bash "$SCRIPT_DIR/bringup_avoidance.sh" "$@" >/dev/null 2>&1 &
    AVOIDANCE_BG_PID=$!
    # 绕行开启时，Tracker 在构造阶段一次性读取避障节点的模式与爬升制动预算参数。
    # 等避障节点注册完成（参数已由 roslaunch 加载）后再启动 Tracker，避免启动顺序
    # 竞态导致读到默认 off/-1 而使绕行不生效。
    DETOUR_REQUESTED="false"
    for arg in "$@"; do
        case "$arg" in
            forward_detour_enabled:=true) DETOUR_REQUESTED="true" ;;
        esac
    done
    WAIT_READY="false"
    for _ in $(seq 1 150); do
        if ! kill -0 "$AVOIDANCE_BG_PID" 2>/dev/null; then
            echo "  警告：避障启动进程已退出，跳过等待"
            break
        fi
        NODES="$(rosnode list 2>/dev/null || true)"
        if printf '%s\n' "$NODES" | grep -qx "/forward_obstacle_pause"; then
            if [ "$DETOUR_REQUESTED" != "true" ] || printf '%s\n' "$NODES" | grep -qx "/forward_detour"; then
                WAIT_READY="true"
                break
            fi
        fi
        sleep 0.1
    done
    if [ "$WAIT_READY" = "true" ]; then
        echo "  避障节点已就绪，继续启动 Tracker"
    else
        echo "  警告：等待避障节点就绪超时（15s），按当前参数启动 Tracker"
    fi
    printf -v LAUNCH_COMMAND '%q ' roslaunch indooruav_waypoint bringup_waypoint_tracker.launch "$@" launch_avoidance:=false
else
    printf -v LAUNCH_COMMAND '%q ' roslaunch indooruav_waypoint bringup_waypoint_tracker.launch "$@"
fi

# 用 script 创建伪终端，roslaunch 以为连的是真终端，日志完整输出
# -q  静默，不打印 "Script started/done"
# -c  执行命令
script -q -e -c "$LAUNCH_COMMAND" "$LOG_FILE"
launch_status=$?

# 清除 ANSI 转义码（颜色、加粗、窗口标题等）
sed -i -E \
    -e 's/\x1b\[[0-9;]*[a-zA-Z]//g' \
    -e 's/\x1b\][^\x07]*\x07//g' \
    "$LOG_FILE"

echo "日志已保存: $LOG_FILE"
exit "$launch_status"
