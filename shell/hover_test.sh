#!/bin/bash
# ============================================================================
# hover_test.sh — 三段式前方障碍悬停测试
#
# 用法: hover_test.sh <climb|roof|descend|off|status>
#
#   climb    只让爬升段检测悬停（roof/descend 关闭）
#   roof     只让车顶巡检段检测悬停
#   descend  只让下降段检测悬停
#   off      三段全部关闭
#   status   显示当前配置
#
# 说明：只修改 spatial_observation.yaml 的 forward_pause_modes，不改其它字段。
# ============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_SRC="$(cd "$SCRIPT_DIR/../.." && pwd)"

source "$WS_SRC/../devel/setup.bash" 2>/dev/null

AVOIDANCE_PKG="$(rospack find indooruav_avoidance 2>/dev/null || echo "$WS_SRC/indooruav_avoidance")"
CONFIG_FILE="$AVOIDANCE_PKG/config/spatial_observation.yaml"

usage() {
    echo "用法: $(basename "$0") <climb|roof|descend|off|status>"
    echo
    echo "  climb    仅爬升段悬停检测"
    echo "  roof     仅车顶巡检段悬停检测"
    echo "  descend  仅下降段悬停检测"
    echo "  off      全部关闭"
    echo "  status   查看当前配置"
    exit 1
}

show_status() {
    echo "配置: $CONFIG_FILE"
    echo "当前 forward_pause_modes:"
    sed -n '/^forward_pause_modes:/,/^[^ ]/p' "$CONFIG_FILE" | sed '$d' | sed 's/^/  /'
}

[ $# -ne 1 ] && usage

case "$1" in
    climb)   CLIMB="hover_only"; ROOF="off";          DESCEND="off" ;;
    roof)    CLIMB="off";        ROOF="hover_only";   DESCEND="off" ;;
    descend) CLIMB="off";        ROOF="off";          DESCEND="hover_only" ;;
    off)     CLIMB="off";        ROOF="off";          DESCEND="off" ;;
    status)  show_status; exit 0 ;;
    *)       usage ;;
esac

[ ! -f "$CONFIG_FILE" ] && { echo "错误: 找不到 $CONFIG_FILE"; exit 1; }

# 备份后原地替换三行，保留行内注释和其它全部字段
cp "$CONFIG_FILE" "${CONFIG_FILE}.bak_$(date +%H%M%S)"

sed -i -E \
    -e "s|^([[:space:]]*climb:[[:space:]]*)\"?[a-z_]+\"?|\\1\"$CLIMB\"|" \
    -e "s|^([[:space:]]*roof_cruise:[[:space:]]*)\"?[a-z_]+\"?|\\1\"$ROOF\"|" \
    -e "s|^([[:space:]]*descend:[[:space:]]*)\"?[a-z_]+\"?|\\1\"$DESCEND\"|" \
    "$CONFIG_FILE"

# 降级校验：如果 descend 被误设为 stage_avoidance，回退为 hover_only
if grep -qE '^[[:space:]]*descend:[[:space:]]*"stage_avoidance"' "$CONFIG_FILE"; then
    sed -i -E 's|^([[:space:]]*descend:[[:space:]]*)"stage_avoidance"|\1"hover_only"|' "$CONFIG_FILE"
fi

echo "=============================================="
echo " 悬停测试配置已切换"
echo "=============================================="
show_status
echo
echo "生效需要重启避障节点："
echo "  1) 点 GUI「启动避障」的 ✕ 停止"
echo "  2) 再点「启动避障」重新启动"
echo
case "$1" in
    climb)   echo "当前只测【爬升段】。手持/假里程计推进到 z 上升阶段时，在前方放障碍物。" ;;
    roof)    echo "当前只测【车顶巡检段】。推进到水平平移阶段时，在正前方放障碍物。" ;;
    descend) echo "当前只测【下降段】。推进到下降阶段时，在下方/前方放障碍物。" ;;
    off)     echo "三段已全部关闭，避障不会触发暂停。" ;;
esac
