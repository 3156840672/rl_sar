#!/bin/bash

# 脚本：get_motor_error.sh
# 功能：通过 CAN 总线读取/清除电机异常状态
# 依赖：canutils (cansend, candump), iproute2

DEFAULT_CAN="can0"
CAN_INTERFACE="$DEFAULT_CAN"
TIMEOUT=1
CLEAR_MODE=false
FILTER_ID=""

usage() {
    cat <<EOF
用法: $0 [选项]

选项:
  -d <iface>     指定 CAN 接口（默认: $DEFAULT_CAN）
  -c             清除当前异常（发送 F_CMD=0xFF）
  -i <motor_id>  只显示指定电机 ID（十六进制，如 0x7F）的故障
  -t <seconds>   等待应答的超时时间（默认 1 秒）
  -h             显示本帮助信息

示例:
  $0                          # 读取所有电机的异常状态
  $0 -d can1                  # 使用 can1 接口读取
  $0 -c                       # 清除所有电机的异常状态
  $0 -i 0x7F                  # 仅读取 ID 为 0x7F 的电机的异常
  $0 -c -i 0x7F -t 2          # 清除指定电机的异常，等待 2 秒
  $0 -d can1 -i 0x7F -c       # 通过 can1 清除指定电机的异常
EOF
    exit 1
}

# 解析命令行参数
while getopts "d:ci:t:h" opt; do
    case $opt in
        d) CAN_INTERFACE="$OPTARG" ;;
        c) CLEAR_MODE=true ;;
        i) FILTER_ID="$OPTARG" ;;
        t) TIMEOUT="$OPTARG" ;;
        h) usage ;;
        *) usage ;;
    esac
done

# 检查 CAN 接口是否存在且已启动
if ! ip link show "$CAN_INTERFACE" > /dev/null 2>&1; then
    echo "错误: CAN 接口 $CAN_INTERFACE 不存在"
    exit 1
fi

if ! ip link show "$CAN_INTERFACE" | grep -q "UP"; then
    echo "错误: CAN 接口 $CAN_INTERFACE 未启动（请先运行 ip link set $CAN_INTERFACE up）"
    exit 1
fi

# 构造发送数据（8 字节）
# 格式： FF FF FF FF FF FF <F_CMD> FB
if [ "$CLEAR_MODE" = true ]; then
    SEND_DATA="FFFFFFFFFFFFFFFB"   # F_CMD = FF (清除)
else
    SEND_DATA="FFFFFFFFFFFF00FB"   # F_CMD = 00 (读取)
fi

echo "发送命令: cansend $CAN_INTERFACE 07F#$SEND_DATA"
cansend "$CAN_INTERFACE" "07F#$SEND_DATA"
if [ $? -ne 0 ]; then
    echo "错误: 发送 CAN 帧失败"
    exit 1
fi

# 临时文件保存 candump 输出
TMPFILE=$(mktemp)
# 启动 candump 过滤 ID=0x0FD，超时后自动终止
timeout "$TIMEOUT" candump "$CAN_INTERFACE,0:0x0FD" > "$TMPFILE" 2>/dev/null

# 统计收到的有效应答数
COUNT=0
while IFS= read -r line; do
    # 行格式示例: (1680000000.123456) can0 0FD#7F01000000000000
    if [[ "$line" =~ 0FD\#([0-9A-Fa-f]+) ]]; then
        DATA="${BASH_REMATCH[1]}"
        if [ ${#DATA} -ne 16 ]; then
            continue
        fi

        MOTOR_ID_HEX="${DATA:0:2}"
        MOTOR_ID_DEC=$((16#$MOTOR_ID_HEX))

        if [ -n "$FILTER_ID" ]; then
            FILTER_DEC=$((FILTER_ID))
            if [ "$MOTOR_ID_DEC" -ne "$FILTER_DEC" ]; then
                continue
            fi
        fi

        # 提取故障值 Byte1~Byte4 (小端序)
        B1=$((16#${DATA:2:2}))
        B2=$((16#${DATA:4:2}))
        B3=$((16#${DATA:6:2}))
        B4=$((16#${DATA:8:2}))
        FAULT=$((B1 | (B2 << 8) | (B3 << 16) | (B4 << 24)))

        echo "--------------------------------------------------"
        echo "电机 CAN ID : 0x$MOTOR_ID_HEX ($MOTOR_ID_DEC)"
        printf "故障值      : 0x%08X (%u)\n" $FAULT $FAULT
        if [ $FAULT -eq 0 ]; then
            echo "状态        : 无故障"
        else
            echo "故障位详情 :"
            ((FAULT & (1<<0)))  && echo "  [bit0]  电机过温故障（默认 145°C）"
            ((FAULT & (1<<1)))  && echo "  [bit1]  驱动芯片故障"
            ((FAULT & (1<<2)))  && echo "  [bit2]  欠压故障"
            ((FAULT & (1<<3)))  && echo "  [bit3]  过压故障"
            ((FAULT & (1<<4)))  && echo "  [bit4]  B 相电流采样过流"
            ((FAULT & (1<<5)))  && echo "  [bit5]  C 相电流采样过流"
            ((FAULT & (1<<7)))  && echo "  [bit7]  编码器未标定"
            ((FAULT & (1<<8)))  && echo "  [bit8]  硬件识别故障"
            ((FAULT & (1<<9)))  && echo "  [bit9]  位置初始化故障"
            ((FAULT & (1<<14))) && echo "  [bit14] 电机堵转过载算法保护"
            ((FAULT & (1<<16))) && echo "  [bit16] A 相电流采样过流"
        fi
        COUNT=$((COUNT + 1))
    fi
done < "$TMPFILE"

rm -f "$TMPFILE"

if [ $COUNT -eq 0 ]; then
    echo "超时（${TIMEOUT}秒）内未收到任何应答帧。"
    echo "可能原因：总线无电机、电机未响应、CAN 接口配置错误。"
    exit 1
fi

echo "--------------------------------------------------"
echo "共收到 $COUNT 个电机的状态。"
exit 0