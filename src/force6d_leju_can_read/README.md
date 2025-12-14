# 六维力传感器CAN读取功能包

## 简介

本功能包用于通过CAN总线读取六维力传感器数据，支持左右手两个独立的CAN接口。传感器数据通过ROS话题发布，消息类型为`geometry_msgs/WrenchStamped`。

## 功能特性

- 支持左右手两个独立的CAN接口
- 自动配置CAN接口波特率（1Mbps）
- 解析传感器返回的6帧数据（Fx, Fy, Fz, Tx, Ty, Tz）
- 发布标准ROS消息（`geometry_msgs/WrenchStamped`）
- 可配置的话题名称、坐标系和发布频率
- 完善的错误处理和日志输出

## 系统要求

- ROS Noetic（或其他ROS版本）
- Linux系统（支持SocketCAN）
- CAN接口硬件（如USB-CAN适配器或板载CAN接口）
- 六维力传感器（支持CAN通信协议）

## 依赖

### ROS依赖
- `roscpp`
- `std_msgs`
- `geometry_msgs`

### 系统依赖
- Linux SocketCAN驱动
- CAN工具（用于配置CAN接口）

## 编译

```bash
cd ~/Force6D_WS
catkin_make
source devel/setup.bash
```

## CAN接口配置

在使用本功能包之前，需要先配置CAN接口。**需要root权限**：

```bash
# 配置右手CAN接口（can0）
sudo ip link set can0 down
sudo ip link set can0 up type can bitrate 1000000

# 配置左手CAN接口（can1）
sudo ip link set can1 down
sudo ip link set can1 up type can bitrate 1000000
```

### 验证CAN接口

```bash
# 查看CAN接口状态
ip link show can0
ip link show can1

# 使用candump测试（可选）
candump can0
```

## 使用方法

### 使用一键启动脚本（最简单，推荐）

脚本位于工作空间根目录，会自动配置CAN接口并启动节点：

```bash
# 进入工作空间根目录
cd ~/Force6D_WS

# 使用默认参数（can0, can1, 30Hz）
./start_force6d.sh

# 指定CAN接口
./start_force6d.sh -r can0 -l can1

# 指定CAN接口和发布频率
./start_force6d.sh -r can0 -l can1 -f 50.0

# 查看帮助
./start_force6d.sh --help
```

**脚本功能**：
- 自动检查ROS环境和工作空间
- 自动配置CAN接口（需要sudo权限）
- 验证CAN接口状态
- 启动ROS节点

### 使用Launch文件启动

```bash
roslaunch force6d_leju_can_read force6d_driver.launch \
  right_hand_can_interface:=can0 \
  left_hand_can_interface:=can1
```

### 使用rosrun启动

```bash
rosrun force6d_leju_can_read node \
  _right_hand_can_interface:=can0 \
  _left_hand_can_interface:=can1
```

## 参数配置

所有参数都可以通过launch文件或命令行参数进行配置：

| 参数名 | 类型 | 默认值 | 说明 |
|--------|------|--------|------|
| `right_hand_can_interface` | string | `can0` | 右手CAN接口名称 |
| `left_hand_can_interface` | string | `can1` | 左手CAN接口名称 |
| `right_hand_topic` | string | `/force6d_right_hand_force_torque` | 右手话题名称 |
| `left_hand_topic` | string | `/force6d_left_hand_force_torque` | 左手话题名称 |
| `right_hand_frame_id` | string | `force6d_right_hand` | 右手坐标系名称 |
| `left_hand_frame_id` | string | `force6d_left_hand` | 左手坐标系名称 |
| `publish_rate` | double | `30.0` | 发布频率（Hz） |

### 示例：自定义参数

```bash
roslaunch force6d_leju_can_read force6d_driver.launch \
  right_hand_can_interface:=can0 \
  left_hand_can_interface:=can1 \
  right_hand_topic:=/robot/right_force \
  left_hand_topic:=/robot/left_force \
  publish_rate:=50.0
```

## 发布的话题

### 右手话题

- **话题名称**：`/force6d_right_hand_force_torque`（可配置）
- **消息类型**：`geometry_msgs/WrenchStamped`
- **发布频率**：30Hz（可配置）

### 左手话题

- **话题名称**：`/force6d_left_hand_force_torque`（可配置）
- **消息类型**：`geometry_msgs/WrenchStamped`
- **发布频率**：30Hz（可配置）

### 消息格式

```yaml
header:
  seq: 0
  stamp:
    secs: 0
    nsecs: 0
  frame_id: "force6d_right_hand"  # 可配置
wrench:
  force:
    x: 0.0  # Fx (N)
    y: 0.0  # Fy (N)
    z: 0.0  # Fz (N)
  torque:
    x: 0.0  # Tx (N·m)
    y: 0.0  # Ty (N·m)
    z: 0.0  # Tz (N·m)
```

## CAN通信协议

### 请求帧

- **CAN ID**：`0x510`
- **数据长度**：5字节
- **数据内容**（HEX）：`04 00 0C 00 00`

### 响应帧

传感器会返回6帧数据，每帧格式如下：

- **CAN ID**：`0x410`（注意：响应ID与请求ID不同）
- **数据长度**：7字节
- **数据格式**（HEX）：`04 00 [通道] [4字节浮点数]`

**通道号对应关系**：
- `0x00` → Fx（力X分量）
- `0x02` → Fy（力Y分量）
- `0x04` → Fz（力Z分量）
- `0x06` → Tx（力矩X分量）
- `0x08` → Ty（力矩Y分量）
- `0x0A` → Tz（力矩Z分量）

**数据示例**：
```
Length=7,Data=0400003FF63CD4  # 通道00, Fx
Length=7,Data=040002404A5CDB  # 通道02, Fy
Length=7,Data=040004BD27DCC0  # 通道04, Fz
Length=7,Data=040006BC9EDCDA  # 通道06, Tx
Length=7,Data=040008BD333BA0  # 通道08, Ty
Length=7,Data=04000ABD467A71  # 通道0A, Tz
```

## 查看数据

### 使用rostopic查看

```bash
# 查看右手数据
rostopic echo /force6d_right_hand_force_torque

# 查看左手数据
rostopic echo /force6d_left_hand_force_torque

# 查看话题信息
rostopic info /force6d_right_hand_force_torque
```

### 使用rqt_plot可视化

```bash
rqt_plot /force6d_right_hand_force_torque/wrench/force/x \
         /force6d_right_hand_force_torque/wrench/force/y \
         /force6d_right_hand_force_torque/wrench/force/z
```

## 故障排除

### 问题1：无法打开CAN接口

**错误信息**：
```
Failed to create CAN socket: Permission denied
```

**解决方法**：
1. 确保CAN接口已正确配置（使用`ip link show can0`检查）
2. 使用root权限运行节点，或配置udev规则
3. 检查CAN接口是否存在：`ls /sys/class/net/ | grep can`

### 问题2：接收数据超时

**错误信息**：
```
Timeout waiting for all 6 frames
Failed to receive right hand data
```

**解决方法**：
1. 检查CAN总线连接
2. 确认传感器电源和通信正常
3. 使用`candump can0`测试CAN总线是否有数据
4. 检查CAN接口波特率是否正确（应为1Mbps）

### 问题3：数据解析错误

**错误信息**：
```
Received frame with unexpected channel
```

**解决方法**：
1. 检查传感器固件版本和通信协议
2. 使用`candump can0`查看原始CAN数据
3. 确认传感器返回的数据格式与协议文档一致

### 问题4：编译错误

**错误信息**：
```
fatal error: linux/can.h: No such file or directory
```

**解决方法**：
```bash
# 安装SocketCAN开发库
sudo apt-get install libsocketcan-dev
```

## 文件结构

```
Force6D_WS/                      # 工作空间根目录
├── start_force6d.sh             # 一键启动脚本（位于根目录）
└── src/
    └── force6d_leju_can_read/
        ├── CMakeLists.txt              # 构建配置
        ├── package.xml                 # 包配置
        ├── README.md                   # 本文档
        ├── include/
        │   └── force6d_leju_can_read/
        │       └── force6d_can_driver.h    # CAN驱动类头文件
        ├── src/
        │   ├── force6d_can_driver.cpp      # CAN驱动类实现
        │   └── force6d_node.cpp           # 主节点实现
        └── launch/
            └── force6d_driver.launch       # 启动文件
```

## 开发说明

### 代码结构

- **Force6DCanDriver类**：封装SocketCAN操作，负责CAN通信和数据解析
- **Force6DNode类**：ROS节点主类，负责参数管理、定时器循环和消息发布

### 扩展开发

如需添加新功能，可以：

1. 修改`force6d_can_driver.h/cpp`添加新的CAN通信功能
2. 修改`force6d_node.cpp`添加新的ROS服务或话题
3. 在`launch/`目录添加新的启动文件

## 许可证

TODO

## 作者

ywt

## 更新日志

- **v0.0.0** (2024-12-14)
  - 初始版本
  - 支持左右手两个CAN接口
  - 实现基本的力/力矩数据读取和发布功能

