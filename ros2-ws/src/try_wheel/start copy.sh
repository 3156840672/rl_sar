#!/usr/bin/env bash
set -euo pipefail

MOTOR_MASTER_URI='http://127.0.0.1:11311'
DM_MASTER_URI='http://127.0.0.1:11312'
TASK3_MASTER_URI="$MOTOR_MASTER_URI"

MOTOR_SETUP='source ~/motor_ws/devel/setup.bash && roslaunch motor_ros setup_node.launch'
TASK2_CMD='cd ~/TOE-Dog/ros_dog_3 && bash ./dm.sh'
TASK3_CMD='cd ~/lz_try/build && ./dogreal'

# 可选给 dogreal 降一点调度优先级（数值越大优先级越低）
# TASK3_CMD='cd ~/lz_try/build && nice -n 5 ./dogreal'

# 启动判据（根据进程名判断“任务1/2已起来”）
# 若实际进程名不同，改这
WAIT1_PATTERN='setup_node.launch|motor_ros'
WAIT2_PATTERN='dm_rviz.launch|dm_imu'
WAIT_TIMEOUT=60
# ==============================

is_master_up() {
  local uri="$1"
  local host port
  host="$(echo "$uri" | sed -E 's#^http://([^:/]+).*$#\1#')"
  port="$(echo "$uri" | sed -E 's#^http://[^:/]+:([0-9]+).*$#\1#')"
  timeout 1 bash -lc ">/dev/tcp/${host}/${port}" >/dev/null 2>&1
}

wait_master_up() {
  local uri="$1"
  local name="$2"
  local timeout_sec="$3"
  local t=0
  while ! is_master_up "$uri"; do
    sleep 1
    t=$((t+1))
    if (( t >= timeout_sec )); then
      echo "[WARN] 等待 ${name} roscore 超时(${timeout_sec}s)。"
      return 1
    fi
  done
  echo "[OK] ${name} roscore 已就绪。"
  return 0
}

wait_for_pattern() {
  local pattern="$1"
  local name="$2"
  local timeout="$3"
  local t=0
  while ! pgrep -f "$pattern" >/dev/null 2>&1; do
    sleep 1
    t=$((t+1))
    if (( t >= timeout )); then
      echo "[WARN] 等待 $name 超时(${timeout}s)，继续执行任务3。"
      return 1
    fi
  done
  echo "[OK] $name 已启动。"
  return 0
}

choose_terminal_cmd() {
  if command -v gnome-terminal >/dev/null 2>&1; then
    echo "gnome-terminal"
  elif command -v konsole >/dev/null 2>&1; then
    echo "konsole"
  elif command -v xterm >/dev/null 2>&1; then
    echo "xterm"
  else
    echo ""
  fi
}

launch_gui_terminal() {
  local title="$1"
  local cmd="$2"
  local term="$3"

  case "$term" in
    gnome-terminal)
      gnome-terminal --title="$title" -- bash -lc "$cmd; exec bash"
      ;;
    konsole)
      konsole --new-tab -p tabtitle="$title" -e bash -lc "$cmd; exec bash" &
      ;;
    xterm)
      xterm -T "$title" -e bash -lc "$cmd; exec bash" &
      ;;
    *)
      echo "[ERR] 未找到可用终端（gnome-terminal/konsole/xterm）"
      exit 1
      ;;
  esac
}

run_tmux_mode() {
  if ! command -v tmux >/dev/null 2>&1; then
    echo "[ERR] 未安装 tmux，请先安装：sudo apt install tmux"
    exit 1
  fi

  local session="dog_tasks"
  tmux kill-session -t "$session" 2>/dev/null || true
  tmux new-session -d -s "$session" -n main

  # pane 0: 任务1
  tmux send-keys -t "$session":0.0 "bash -lc '
export ROS_MASTER_URI=\"$MOTOR_MASTER_URI\"
if ! timeout 1 bash -lc \">/dev/tcp/127.0.0.1/11311\" >/dev/null 2>&1; then
  echo \"[INFO] Task1 启动 roscore(11311)...\"
  roscore >/tmp/roscore_11311.log 2>&1 &
  sleep 2
fi
$MOTOR_SETUP
'" C-m

  # pane 1: 任务2
  tmux split-window -h -t "$session":0
  tmux send-keys -t "$session":0.1 "bash -lc '
export ROS_MASTER_URI=\"$DM_MASTER_URI\"
if ! timeout 1 bash -lc \">/dev/tcp/127.0.0.1/11312\" >/dev/null 2>&1; then
  echo \"[INFO] Task2 启动 roscore(11312)...\"
  ROS_MASTER_URI=\"$DM_MASTER_URI\" roscore >/tmp/roscore_11312.log 2>&1 &
  sleep 2
fi
$TASK2_CMD
'" C-m

  # pane 2: 任务3（等待1和2，手动回车启动）
  tmux split-window -v -t "$session":0.1
  tmux send-keys -t "$session":0.2 "bash -lc '
echo \"等待task1和task2就绪...\"
t=0
until pgrep -f \"$WAIT1_PATTERN\" >/dev/null 2>&1; do
  sleep 1; t=\$((t+1))
  if [ \$t -ge $WAIT_TIMEOUT ]; then
    echo \"[WARN] task1等待超时，继续\"
    break
  fi
done
t=0
until pgrep -f \"$WAIT2_PATTERN\" >/dev/null 2>&1; do
  sleep 1; t=\$((t+1))
  if [ \$t -ge $WAIT_TIMEOUT ]; then
    echo \"[WARN] task2等待超时，继续\"
    break
  fi
done
echo \"task1/2检查完成。按回车启动dogreal ...\"
read -r
echo \"启动task3...\"
export ROS_MASTER_URI=\"$TASK3_MASTER_URI\"
$TASK3_CMD
exec bash
'" C-m

  tmux select-layout -t "$session":0 tiled
  tmux attach -t "$session"
}

run_normal_mode() {
  local term
  term="$(choose_terminal_cmd)"
  if [[ -z "$term" ]]; then
    echo "[ERR] 没找到可用图形终端。建议用 tmux 模式。"
    exit 1
  fi

  echo "[INFO] 使用终端: $term"

  launch_gui_terminal "Task1-MotorROS" "
export ROS_MASTER_URI=\"$MOTOR_MASTER_URI\"
if ! timeout 1 bash -lc \">/dev/tcp/127.0.0.1/11311\" >/dev/null 2>&1; then
  echo \"[INFO] Task1 启动 roscore(11311)...\"
  roscore >/tmp/roscore_11311.log 2>&1 &
  sleep 2
fi
$MOTOR_SETUP
" "$term"
  launch_gui_terminal "Task2-dm.sh" "
export ROS_MASTER_URI=\"$DM_MASTER_URI\"
if ! timeout 1 bash -lc \">/dev/tcp/127.0.0.1/11312\" >/dev/null 2>&1; then
  echo \"[INFO] Task2 启动 roscore(11312)...\"
  ROS_MASTER_URI=\"$DM_MASTER_URI\" roscore >/tmp/roscore_11312.log 2>&1 &
  sleep 2
fi
$TASK2_CMD
" "$term"

  echo "[INFO] 等待task1、task2启动后再开task3..."
  wait_master_up "$MOTOR_MASTER_URI" "task1" "$WAIT_TIMEOUT" || true
  wait_master_up "$DM_MASTER_URI" "task2" "$WAIT_TIMEOUT" || true
  wait_for_pattern "$WAIT1_PATTERN" "task1" "$WAIT_TIMEOUT" || true
  wait_for_pattern "$WAIT2_PATTERN" "task2" "$WAIT_TIMEOUT" || true

  echo "[INFO] 确认后回车启动dogreal"
  read -r
  launch_gui_terminal "Task3-dogreal" "
export ROS_MASTER_URI=\"$TASK3_MASTER_URI\"
$TASK3_CMD
" "$term"
  echo "[OK] 启动流程已完成。"
}

echo "请选择窗口模式："
echo "1) tmux 窗口"
echo "2) gnome-terminalGUI 窗口"
read -rp "输入 1 或 2: " mode

case "$mode" in
  1) run_tmux_mode ;;
  2) run_normal_mode ;;
  *) echo "无效输入，退出。"; exit 1 ;;
esac