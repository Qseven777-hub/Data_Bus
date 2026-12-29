#!/usr/bin/env bash
set -euo pipefail

# ============================================================================
# 编译并安装/卸载 MiiVii DO0 -> SYNC_IN_A 1PPS 实时发波开机自启服务
# 适用条件：已物理短接 5 路 GPIO DB9 Pin 3 (DO_0) -> SYNC_IO DB9 Pin 1 (SYNC_IN_A) + GND
# 用法:
#   bash deploy/install_do0_1pps.sh             # 编译安装并启用开机自启
#   bash deploy/install_do0_1pps.sh --uninstall # 停用并彻底卸载恢复 DO0=0
# ============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC_C="${SCRIPT_DIR}/miivii_do0_1pps.c"
UNIT_SRC="${SCRIPT_DIR}/miivii-do0-1pps.service"
BIN_DST="/usr/local/bin/miivii_do0_1pps"
UNIT_DST="/etc/systemd/system/miivii-do0-1pps.service"

SUDO=()
if [ "$(id -u)" -ne 0 ]; then
    SUDO=(sudo)
fi

UNINSTALL=0
for arg in "$@"; do
    case "${arg}" in
        --uninstall)
            UNINSTALL=1
            ;;
        -h|--help)
            sed -n '4,10p' "$0"
            exit 0
            ;;
        *)
            echo "未知参数: ${arg}" >&2
            exit 1
            ;;
    esac
done

if [ "${UNINSTALL}" -eq 1 ]; then
    echo "[uninstall] 正在停止并卸载 miivii-do0-1pps.service..."
    "${SUDO[@]}" systemctl disable --now miivii-do0-1pps.service 2>/dev/null || true
    "${SUDO[@]}" rm -f "${UNIT_DST}" "${BIN_DST}"
    "${SUDO[@]}" systemctl daemon-reload
    if [ -w /dev/gpio/do0/value ] || [ -e /dev/gpio/do0/value ]; then
        printf '0' | "${SUDO[@]}" tee /dev/gpio/do0/value >/dev/null || true
    fi
    echo "  [OK] 已彻底卸载 miivii-do0-1pps.service 并拉低 DO0。"
    exit 0
fi

if [ ! -f "${SRC_C}" ] || [ ! -f "${UNIT_SRC}" ]; then
    echo "[错误] 缺少部署文件: ${SRC_C} 或 ${UNIT_SRC}" >&2
    exit 1
fi

if ! command -v gcc >/dev/null 2>&1; then
    echo "[错误] 未找到 gcc，请先安装 build-essential。" >&2
    exit 1
fi

# 防闭环自激安全检查：chrony 绝不能同时监听 /dev/pps0
if [ -r /etc/chrony/chrony.conf ] && grep -Eq '^[[:space:]]*refclock[[:space:]]+PPS[[:space:]]+/dev/pps0' /etc/chrony/chrony.conf; then
    echo "[错误] 检测到 /etc/chrony/chrony.conf 中仍配置了 refclock PPS /dev/pps0！" >&2
    echo "       若将系统时钟输出的 DO0 1PPS 喂回 SYNC_IN_A 同时又让 chrony 读 /dev/pps0，可能引发闭环自激。" >&2
    echo "       请先将同步模式切换为无 GPS（例如 sync_type:1 / 纯 NTP）后再安装本服务。" >&2
    exit 1
fi

echo "[1/3] 编译 ${SRC_C} -> ${BIN_DST}..."
TMP_BIN="$(mktemp /tmp/miivii_do0_1pps.XXXXXX)"
trap 'rm -f "${TMP_BIN}"' EXIT
gcc -O2 -Wall -Wextra "${SRC_C}" -o "${TMP_BIN}"
"${SUDO[@]}" install -m 0755 "${TMP_BIN}" "${BIN_DST}"

echo "[2/3] 安装 systemd 服务 ${UNIT_DST}..."
"${SUDO[@]}" install -m 0644 "${UNIT_SRC}" "${UNIT_DST}"
"${SUDO[@]}" systemctl daemon-reload

echo "[3/3] 启用并启动 miivii-do0-1pps.service..."
"${SUDO[@]}" systemctl enable miivii-do0-1pps.service
"${SUDO[@]}" systemctl restart miivii-do0-1pps.service

sleep 1
"${SUDO[@]}" systemctl --no-pager -l status miivii-do0-1pps.service | head -n 20 || true
