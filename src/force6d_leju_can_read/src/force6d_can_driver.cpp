#include "force6d_leju_can_read/force6d_can_driver.h"
#include <ros/ros.h>
#include <cstdlib>
#include <fcntl.h>
#include <sys/select.h>
#include <sys/time.h>
#include <cerrno>

namespace force6d_leju_can_read {

Force6DCanDriver::Force6DCanDriver()
    : socket_fd_(-1), initialized_(false) {
}

Force6DCanDriver::~Force6DCanDriver() {
    close();
}

bool Force6DCanDriver::init(const std::string& can_interface, int bitrate) {
    if (initialized_) {
        ROS_WARN("CAN driver already initialized");
        return true;
    }

    can_interface_ = can_interface;

    // 创建socket
    socket_fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (socket_fd_ < 0) {
        ROS_ERROR("Failed to create CAN socket: %s", strerror(errno));
        return false;
    }

    // 设置CAN接口
    struct ifreq ifr;
    strncpy(ifr.ifr_name, can_interface.c_str(), IFNAMSIZ - 1);
    ifr.ifr_name[IFNAMSIZ - 1] = '\0';
    
    if (ioctl(socket_fd_, SIOCGIFINDEX, &ifr) < 0) {
        ROS_ERROR("Failed to get CAN interface index: %s", strerror(errno));
        ::close(socket_fd_);
        socket_fd_ = -1;
        return false;
    }

    // 绑定socket到CAN接口
    struct sockaddr_can addr;
    memset(&addr, 0, sizeof(addr));
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;

    if (bind(socket_fd_, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        ROS_ERROR("Failed to bind CAN socket: %s", strerror(errno));
        ::close(socket_fd_);
        socket_fd_ = -1;
        return false;
    }

    // 设置非阻塞模式
    int flags = fcntl(socket_fd_, F_GETFL, 0);
    fcntl(socket_fd_, F_SETFL, flags | O_NONBLOCK);

    initialized_ = true;
    ROS_INFO("CAN interface %s initialized successfully", can_interface.c_str());
    return true;
}

bool Force6DCanDriver::configureCanInterface(const std::string& can_interface, int bitrate) {
    // 先关闭接口
    std::string cmd_down = "ip link set " + can_interface + " down";
    system(cmd_down.c_str());

    // 设置波特率并启动接口
    std::string cmd_up = "ip link set " + can_interface + " up type can bitrate " + std::to_string(bitrate);
    int ret = system(cmd_up.c_str());
    
    if (ret != 0) {
        ROS_ERROR("Failed to configure CAN interface %s with bitrate %d", can_interface.c_str(), bitrate);
        return false;
    }

    ROS_INFO("CAN interface %s configured with bitrate %d", can_interface.c_str(), bitrate);
    return true;
}

bool Force6DCanDriver::sendRequest() {
    if (!initialized_ || socket_fd_ < 0) {
        ROS_ERROR("CAN driver not initialized");
        return false;
    }

    struct can_frame frame;
    frame.can_id = 0x510;
    frame.can_dlc = 5;
    frame.data[0] = 0x04;
    frame.data[1] = 0x00;
    frame.data[2] = 0x0C;
    frame.data[3] = 0x00;
    frame.data[4] = 0x00;

    ssize_t nbytes = write(socket_fd_, &frame, sizeof(struct can_frame));
    if (nbytes != sizeof(struct can_frame)) {
        ROS_ERROR("Failed to send CAN frame: %s", strerror(errno));
        return false;
    }

    // 请求帧已发送

    return true;
}

bool Force6DCanDriver::receiveFrame(struct can_frame& frame, int timeout_ms) {
    if (!initialized_ || socket_fd_ < 0) {
        return false;
    }

    fd_set readfds;
    struct timeval timeout;
    
    FD_ZERO(&readfds);
    FD_SET(socket_fd_, &readfds);
    
    timeout.tv_sec = timeout_ms / 1000;
    timeout.tv_usec = (timeout_ms % 1000) * 1000;

    int ret = select(socket_fd_ + 1, &readfds, NULL, NULL, &timeout);
    if (ret <= 0) {
        if (ret == 0) {
            ROS_WARN("CAN receive timeout");
        } else {
            ROS_ERROR("Select error: %s", strerror(errno));
        }
        return false;
    }

    if (FD_ISSET(socket_fd_, &readfds)) {
        ssize_t nbytes = read(socket_fd_, &frame, sizeof(struct can_frame));
        if (nbytes < 0) {
            if (errno != EAGAIN && errno != EWOULDBLOCK) {
                ROS_ERROR("Failed to read CAN frame: %s", strerror(errno));
            }
            return false;
        }
        if (nbytes != sizeof(struct can_frame)) {
            ROS_WARN("Incomplete CAN frame received");
            return false;
        }
        return true;
    }

    return false;
}

bool Force6DCanDriver::receiveData(std::vector<float>& forces, std::vector<float>& torques, int timeout_ms) {
    if (!initialized_ || socket_fd_ < 0) {
        ROS_ERROR("CAN driver not initialized");
        return false;
    }

    forces.clear();
    torques.clear();
    forces.resize(3);
    torques.resize(3);

    // 接收6帧数据：Fx, Fy, Fz, Tx, Ty, Tz
    // 通道号：00, 02, 04, 06, 08, 0A
    uint8_t expected_channels[6] = {0x00, 0x02, 0x04, 0x06, 0x08, 0x0A};
    float values[6];
    bool received[6] = {false, false, false, false, false, false};

    // 接收所有6帧数据
    int total_timeout = timeout_ms;
    struct timeval start_time;
    gettimeofday(&start_time, NULL);
    long start_time_ms = start_time.tv_sec * 1000 + start_time.tv_usec / 1000;
    
    // 等待接收6帧数据
    
    while (true) {
        struct can_frame frame;
        if (receiveFrame(frame, 100)) {  // 每帧最多等待100ms
            // 检查CAN ID（传感器响应ID是0x410）
            if (frame.can_id != 0x410) {
                continue;
            }

            // 检查数据长度
            if (frame.can_dlc < 7) {
                ROS_WARN("Received frame with unexpected length: %d", frame.can_dlc);
                continue;
            }

            // 检查数据格式：04 00 [通道] [4字节浮点数]
            if (frame.data[0] != 0x04 || frame.data[1] != 0x00) {
                ROS_WARN("Received frame with unexpected header: %02X %02X", 
                         frame.data[0], frame.data[1]);
                continue;
            }

            uint8_t channel = frame.data[2];
            
            // 查找对应的通道索引
            int channel_index = -1;
            for (int i = 0; i < 6; i++) {
                if (expected_channels[i] == channel) {
                    channel_index = i;
                    break;
                }
            }

            if (channel_index < 0) {
                ROS_WARN("Received frame with unexpected channel: 0x%02X", channel);
                continue;
            }

            // 解析浮点数（从data[3]到data[6]，共4字节）
            float value = bytesToFloat(&frame.data[3]);
            values[channel_index] = value;
            received[channel_index] = true;

            // 通道数据已接收
        }

        // 检查是否已接收所有6帧
        bool all_received = true;
        for (int i = 0; i < 6; i++) {
            if (!received[i]) {
                all_received = false;
                break;
            }
        }

        if (all_received) {
            break;
        }

        // 检查总超时
        struct timeval current_time;
        gettimeofday(&current_time, NULL);
        long current_time_ms = current_time.tv_sec * 1000 + current_time.tv_usec / 1000;
        if (current_time_ms - start_time_ms > total_timeout) {
            ROS_ERROR("Timeout waiting for all 6 frames");
            // 输出未接收到的通道
            for (int i = 0; i < 6; i++) {
                if (!received[i]) {
                    ROS_ERROR("Missing channel: 0x%02X", expected_channels[i]);
                }
            }
            return false;
        }
    }

    // 组装力和力矩数据
    forces[0] = values[0];  // Fx
    forces[1] = values[1];  // Fy
    forces[2] = values[2];  // Fz
    torques[0] = values[3]; // Tx
    torques[1] = values[4]; // Ty
    torques[2] = values[5]; // Tz

    return true;
}

float Force6DCanDriver::bytesToFloat(const uint8_t* data) {
    union {
        uint32_t i;
        float f;
    } converter;

    // CAN数据通常使用大端序（网络字节序）
    // data[0]是最高字节，data[3]是最低字节
    converter.i = ((static_cast<uint32_t>(data[0]) << 24) |
                   (static_cast<uint32_t>(data[1]) << 16) |
                   (static_cast<uint32_t>(data[2]) << 8) |
                   (static_cast<uint32_t>(data[3])));

    return converter.f;
}

void Force6DCanDriver::close() {
    if (socket_fd_ >= 0) {
        ::close(socket_fd_);
        socket_fd_ = -1;
    }
    initialized_ = false;
}

} // namespace force6d_leju_can_read

