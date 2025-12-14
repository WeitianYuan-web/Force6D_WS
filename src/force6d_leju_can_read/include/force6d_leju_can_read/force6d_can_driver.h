/**
 * @file force6d_can_driver.h
 * @brief CAN驱动类，用于与六维力传感器通信
 * @author ywt
 * @date 2024
 */

#ifndef FORCE6D_CAN_DRIVER_H
#define FORCE6D_CAN_DRIVER_H

#include <string>
#include <vector>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <sys/socket.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <cstring>

namespace force6d_leju_can_read {

/**
 * @class Force6DCanDriver
 * @brief 六维力传感器CAN驱动类
 * 
 * 该类封装了SocketCAN接口操作，用于与六维力传感器进行通信。
 * 支持发送请求帧和接收解析返回的力/力矩数据。
 */
class Force6DCanDriver {
public:
    /**
     * @brief 构造函数
     */
    Force6DCanDriver();

    /**
     * @brief 析构函数
     */
    ~Force6DCanDriver();

    /**
     * @brief 初始化CAN接口
     * @param can_interface CAN接口名称（如"can0"）
     * @param bitrate 波特率，默认1000000 (1Mbps)
     * @return 成功返回true，失败返回false
     */
    bool init(const std::string& can_interface, int bitrate = 1000000);

    /**
     * @brief 发送请求帧
     * @return 成功返回true，失败返回false
     */
    bool sendRequest();

    /**
     * @brief 接收并解析数据
     * @param forces 输出参数，包含Fx, Fy, Fz三个力分量（单位：N）
     * @param torques 输出参数，包含Tx, Ty, Tz三个力矩分量（单位：N·m）
     * @param timeout_ms 超时时间（毫秒），默认1000ms
     * @return 成功返回true，失败返回false
     */
    bool receiveData(std::vector<float>& forces, std::vector<float>& torques, int timeout_ms = 1000);

    /**
     * @brief 关闭CAN接口
     */
    void close();

    /**
     * @brief 检查CAN接口是否已初始化
     * @return 已初始化返回true，否则返回false
     */
    bool isInitialized() const { return socket_fd_ >= 0; }

private:
    int socket_fd_;              ///< CAN socket文件描述符
    std::string can_interface_;  ///< CAN接口名称
    bool initialized_;           ///< 初始化标志

    /**
     * @brief 配置CAN接口波特率（通过系统命令）
     * @param can_interface CAN接口名称
     * @param bitrate 波特率
     * @return 成功返回true，失败返回false
     */
    bool configureCanInterface(const std::string& can_interface, int bitrate);

    /**
     * @brief 将4字节数据转换为float（小端序）
     * @param data 4字节数据数组
     * @return 转换后的float值
     */
    float bytesToFloat(const uint8_t* data);

    /**
     * @brief 接收单帧CAN数据
     * @param frame 输出参数，接收到的CAN帧
     * @param timeout_ms 超时时间（毫秒）
     * @return 成功返回true，失败返回false
     */
    bool receiveFrame(struct can_frame& frame, int timeout_ms);
};

} // namespace force6d_leju_can_read

#endif // FORCE6D_CAN_DRIVER_H

