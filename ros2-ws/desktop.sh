#!/usr/bin/env bash

set -euo pipefail

# ---------------------------- 默认配置 ---------------------------------
DEFAULT_DISPLAY=":99"
DEFAULT_RESOLUTION="1920x1080x24"
DEFAULT_PORT="5900"
DEFAULT_PASSWD_FILE="${HOME}/.vnc/passwd"

# ---------------------------- 使用帮助 ---------------------------------
usage() {
    cat <<EOF
Usage: $0 [options]

启动一个基于 Xvfb + i3wm + x11vnc 的远程桌面服务。

Options:
  -d DISPLAY      X 显示编号 (默认: ${DEFAULT_DISPLAY})
  -r RESOLUTION   分辨率 (格式 WxHxD, 如 1920x1080x24) (默认: ${DEFAULT_RESOLUTION})
  -p PORT         VNC 服务端口 (默认: ${DEFAULT_PORT})
  -P PASSWD_FILE  VNC 密码文件路径 (默认: ${DEFAULT_PASSWD_FILE})
  -k              强制杀掉已存在的同名显示进程 (不询问)
  -h              显示本帮助信息

示例:
  $0                           # 使用默认配置启动
  $0 -d :2 -r 1280x720x16      # 自定义显示编号和分辨率
  $0 -p 5901 -P ./my.pass      # 修改端口和密码文件
  $0 -k                        # 先清理已有进程再启动
EOF
    exit 0
}

# ---------------------------- 参数解析 ---------------------------------
DISPLAY_NUM="${DEFAULT_DISPLAY}"
RESOLUTION="${DEFAULT_RESOLUTION}"
VNC_PORT="${DEFAULT_PORT}"
PASSWD_FILE="${DEFAULT_PASSWD_FILE}"
FORCE_KILL=false

while getopts "d:r:p:P:kh" opt; do
    case $opt in
        d) DISPLAY_NUM="$OPTARG" ;;
        r) RESOLUTION="$OPTARG" ;;
        p) VNC_PORT="$OPTARG" ;;
        P) PASSWD_FILE="$OPTARG" ;;
        k) FORCE_KILL=true ;;
        h) usage ;;
        *) usage ;;
    esac
done

# 确保显示编号以冒号开头
if [[ ! "${DISPLAY_NUM}" =~ ^: ]]; then
    DISPLAY_NUM=":${DISPLAY_NUM}"
fi

# 解析分辨率中的位数（默认24）
if [[ ! "${RESOLUTION}" =~ x[0-9]+x[0-9]+$ ]]; then
    RESOLUTION="${RESOLUTION}x24"
fi

# ---------------------------- 依赖检查 ---------------------------------
for cmd in Xvfb x11vnc i3; do
    if ! command -v "$cmd" >/dev/null 2>&1; then
        echo "错误: 未找到命令 '$cmd'，请先安装："
        echo "  Debian/Ubuntu: sudo apt install xvfb x11vnc i3-wm"
        echo "  Alpine:        apk add xvfb x11vnc i3wm"
        exit 1
    fi
done

# ---------------------------- 清理旧进程 ---------------------------------
cleanup_old() {
    local display_short="${DISPLAY_NUM#:}"
    # 杀死占用该 DISPLAY 的 Xvfb 进程
    local pids=$(pgrep -f "Xvfb ${DISPLAY_NUM}" || true)
    if [ -n "$pids" ]; then
        echo "发现已有 Xvfb 进程 (PID: $pids)，正在终止..."
        kill -TERM $pids 2>/dev/null || true
        sleep 1
        kill -KILL $pids 2>/dev/null || true
    fi
    # 杀死对应的 x11vnc 进程（通过端口或显示编号）
    pids=$(pgrep -f "x11vnc.*-display ${DISPLAY_NUM}" || true)
    if [ -n "$pids" ]; then
        echo "发现已有 x11vnc 进程 (PID: $pids)，正在终止..."
        kill -TERM $pids 2>/dev/null || true
    fi
    # 可选：杀死该 DISPLAY 下的 i3 进程（通常 i3 会随 Xvfb 结束而结束）
    pids=$(pgrep -f "i3.*DISPLAY=${DISPLAY_NUM}" || true)
    if [ -n "$pids" ]; then
        kill -TERM $pids 2>/dev/null || true
    fi
}

if $FORCE_KILL; then
    cleanup_old
fi

# 再次检查是否还有进程占用（非强制模式下也检测并提示）
display_short="${DISPLAY_NUM#:}"
if pgrep -f "Xvfb ${DISPLAY_NUM}" >/dev/null; then
    if $FORCE_KILL; then
        cleanup_old
    else
        echo "错误: 显示编号 ${DISPLAY_NUM} 已被占用。请使用 -k 强制清除，或更换显示编号 (-d :不同数字)。"
        exit 1
    fi
fi

# ---------------------------- 准备密码文件 ---------------------------------
if [ ! -f "$PASSWD_FILE" ]; then
    echo "密码文件不存在: $PASSWD_FILE"
    read -p "是否现在创建新的VNC密码文件? (y/n) " -n 1 -r
    echo
    if [[ $REPLY =~ ^[Yy]$ ]]; then
        mkdir -p "$(dirname "$PASSWD_FILE")"
        x11vnc -storepasswd "$PASSWD_FILE"
        if [ $? -ne 0 ]; then
            echo "创建密码文件失败，将使用无密码模式（不推荐）"
            PASSWD_OPT=""
        else
            PASSWD_OPT="-rfbauth $PASSWD_FILE"
            echo "密码文件已创建: $PASSWD_FILE"
        fi
    else
        echo "将不使用密码认证（不推荐）"
        PASSWD_OPT=""
    fi
else
    PASSWD_OPT="-rfbauth $PASSWD_FILE"
fi

# ---------------------------- 启动服务 ---------------------------------
echo "正在启动 Xvfb (显示编号: ${DISPLAY_NUM}, 分辨率: ${RESOLUTION})..."
Xvfb "${DISPLAY_NUM}" -screen 0 "${RESOLUTION}" &
XVFB_PID=$!
sleep 1  # 等待Xvfb初始化

# 检查Xvfb是否成功运行
if ! kill -0 $XVFB_PID 2>/dev/null; then
    echo "错误: Xvfb 启动失败"
    exit 1
fi

export DISPLAY="${DISPLAY_NUM}"

echo "正在启动 i3wm ..."
i3 &
I3_PID=$!
sleep 2  # 等待i3初始化

echo "正在启动 x11vnc (端口: ${VNC_PORT})..."
x11vnc -display "${DISPLAY_NUM}" ${PASSWD_OPT} -forever -shared -noxdamage -rfbport "${VNC_PORT}" &
VNC_PID=$!

# ---------------------------- 记录PID ---------------------------------
PID_DIR="/tmp/vnc-desktop-${display_short}"
mkdir -p "$PID_DIR"
echo "$XVFB_PID" > "${PID_DIR}/xvfb.pid"
echo "$I3_PID"   > "${PID_DIR}/i3.pid"
echo "$VNC_PID"  > "${PID_DIR}/x11vnc.pid"

# ---------------------------- 清理函数 ---------------------------------
cleanup() {
    echo "正在停止所有服务..."
    kill -TERM $VNC_PID $I3_PID $XVFB_PID 2>/dev/null || true
    sleep 1
    kill -KILL $VNC_PID $I3_PID $XVFB_PID 2>/dev/null || true
    rm -rf "$PID_DIR"
    echo "已清理。"
    exit 0
}
trap cleanup SIGINT SIGTERM EXIT

# ---------------------------- 输出连接信息 ---------------------------------
HOST_IP=$(hostname -I | awk '{print $1}')
if [ -z "$HOST_IP" ]; then
    HOST_IP="localhost"
fi

echo
echo "================================================"
echo "VNC 远程桌面已启动"
echo "  显示编号: ${DISPLAY_NUM}"
echo "  VNC 端口: ${VNC_PORT}"
echo "  连接地址: ${HOST_IP}:${VNC_PORT}"
echo "  密码文件: ${PASSWD_FILE:-无密码}"
echo
echo "按 Ctrl+C 停止所有服务并退出脚本"
echo "================================================"

# 保持脚本前台运行，等待子进程
wait
