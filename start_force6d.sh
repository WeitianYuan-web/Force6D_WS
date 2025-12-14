#!/bin/bash

# @file start_force6d.sh
# @brief 六维力传感器一键启动脚本
# @author ywt
# @date 2024
# @note 脚本位于工作空间根目录

# 颜色定义
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

# 默认参数
RIGHT_HAND_CAN="can0"
LEFT_HAND_CAN="can1"
BITRATE=1000000
PUBLISH_RATE=30.0

# 解析命令行参数
while [[ $# -gt 0 ]]; do
    case $1 in
        -r|--right-can)
            RIGHT_HAND_CAN="$2"
            shift 2
            ;;
        -l|--left-can)
            LEFT_HAND_CAN="$2"
            shift 2
            ;;
        -b|--bitrate)
            BITRATE="$2"
            shift 2
            ;;
        -f|--frequency)
            PUBLISH_RATE="$2"
            shift 2
            ;;
        -h|--help)
            echo "用法: $0 [选项]"
            echo ""
            echo "选项:"
            echo "  -r, --right-can CAN接口    右手CAN接口名称 (默认: can0)"
            echo "  -l, --left-can CAN接口      左手CAN接口名称 (默认: can1)"
            echo "  -b, --bitrate 波特率       CAN接口波特率 (默认: 1000000)"
            echo "  -f, --frequency 频率        发布频率Hz (默认: 30.0)"
            echo "  -h, --help                 显示帮助信息"
            echo ""
            echo "示例:"
            echo "  $0                                    # 使用默认参数"
            echo "  $0 -r can0 -l can1                   # 指定CAN接口"
            echo "  $0 -r can0 -l can1 -f 50.0           # 指定CAN接口和发布频率"
            exit 0
            ;;
        *)
            echo -e "${RED}错误: 未知参数 $1${NC}"
            echo "使用 -h 或 --help 查看帮助信息"
            exit 1
            ;;
    esac
done

# 获取脚本所在目录（现在脚本在工作空间根目录）
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
WS_DIR="$SCRIPT_DIR"
PKG_DIR="$WS_DIR/src/force6d_leju_can_read"

echo -e "${GREEN}========================================${NC}"
echo -e "${GREEN}六维力传感器启动脚本${NC}"
echo -e "${GREEN}========================================${NC}"
echo ""

# 检查ROS环境
if [ -z "$ROS_DISTRO" ]; then
    echo -e "${YELLOW}警告: 未检测到ROS环境，尝试source setup.bash...${NC}"
    if [ -f "/opt/ros/noetic/setup.bash" ]; then
        source /opt/ros/noetic/setup.bash
        echo -e "${GREEN}已加载ROS Noetic环境${NC}"
    else
        echo -e "${RED}错误: 无法找到ROS环境，请先source ROS setup.bash${NC}"
        exit 1
    fi
fi

# 检查工作空间
if [ ! -f "$WS_DIR/devel/setup.bash" ]; then
    echo -e "${YELLOW}警告: 工作空间未编译，尝试编译...${NC}"
    cd "$WS_DIR"
    catkin_make
    if [ $? -ne 0 ]; then
        echo -e "${RED}错误: 编译失败${NC}"
        exit 1
    fi
    echo -e "${GREEN}编译成功${NC}"
fi

# Source工作空间
source "$WS_DIR/devel/setup.bash"
echo -e "${GREEN}已加载工作空间环境${NC}"

# 检查CAN接口是否存在
check_can_interface() {
    local can_if=$1
    if [ ! -d "/sys/class/net/$can_if" ]; then
        echo -e "${RED}错误: CAN接口 $can_if 不存在${NC}"
        echo "可用的网络接口:"
        ls /sys/class/net/ | grep -E "^can"
        return 1
    fi
    return 0
}

# 配置CAN接口
configure_can_interface() {
    local can_if=$1
    local bitrate=$2
    
    echo -e "${YELLOW}配置CAN接口 $can_if (波特率: $bitrate)...${NC}"
    
    # 检查是否需要sudo权限
    if [ "$EUID" -ne 0 ]; then
        echo -e "${YELLOW}需要root权限配置CAN接口，使用sudo...${NC}"
        sudo ip link set $can_if down 2>/dev/null
        sudo ip link set $can_if up type can bitrate $bitrate
        
        if [ $? -eq 0 ]; then
            echo -e "${GREEN}CAN接口 $can_if 配置成功${NC}"
        else
            echo -e "${RED}错误: CAN接口 $can_if 配置失败${NC}"
            return 1
        fi
    else
        ip link set $can_if down 2>/dev/null
        ip link set $can_if up type can bitrate $bitrate
        
        if [ $? -eq 0 ]; then
            echo -e "${GREEN}CAN接口 $can_if 配置成功${NC}"
        else
            echo -e "${RED}错误: CAN接口 $can_if 配置失败${NC}"
            return 1
        fi
    fi
    
    # 验证配置
    local state=$(ip link show $can_if 2>/dev/null | grep -o "state [A-Z]*" | awk '{print $2}')
    if [ "$state" = "UP" ]; then
        echo -e "${GREEN}CAN接口 $can_if 状态: UP${NC}"
    else
        echo -e "${YELLOW}警告: CAN接口 $can_if 状态: $state${NC}"
    fi
    
    return 0
}

# 检查CAN接口
echo "检查CAN接口..."
if ! check_can_interface "$RIGHT_HAND_CAN"; then
    exit 1
fi

if ! check_can_interface "$LEFT_HAND_CAN"; then
    exit 1
fi

# 配置CAN接口
echo ""
echo "配置CAN接口..."
if ! configure_can_interface "$RIGHT_HAND_CAN" "$BITRATE"; then
    exit 1
fi

if ! configure_can_interface "$LEFT_HAND_CAN" "$BITRATE"; then
    exit 1
fi

# 等待CAN接口稳定
sleep 1

# 启动ROS节点
echo ""
echo -e "${GREEN}========================================${NC}"
echo -e "${GREEN}启动ROS节点${NC}"
echo -e "${GREEN}========================================${NC}"
echo "右手CAN接口: $RIGHT_HAND_CAN"
echo "左手CAN接口: $LEFT_HAND_CAN"
echo "发布频率: $PUBLISH_RATE Hz"
echo ""

# 检查launch文件是否存在
LAUNCH_FILE="$PKG_DIR/launch/force6d_driver.launch"
if [ ! -f "$LAUNCH_FILE" ]; then
    echo -e "${RED}错误: 找不到launch文件: $LAUNCH_FILE${NC}"
    exit 1
fi

# 启动节点
echo -e "${GREEN}正在启动节点...${NC}"
echo "按 Ctrl+C 停止节点"
echo ""

roslaunch force6d_leju_can_read force6d_driver.launch \
    right_hand_can_interface:=$RIGHT_HAND_CAN \
    left_hand_can_interface:=$LEFT_HAND_CAN \
    publish_rate:=$PUBLISH_RATE

# 如果节点退出，清理CAN接口（可选）
echo ""
echo -e "${YELLOW}节点已停止${NC}"

