#include <ros/ros.h>
#include <geometry_msgs/WrenchStamped.h>
#include "force6d_leju_can_read/force6d_can_driver.h"
#include <vector>
#include <string>

class Force6DNode {
public:
    Force6DNode() : nh_("~") {
        // 读取参数
        std::string right_hand_can_interface, left_hand_can_interface;
        std::string right_hand_topic, left_hand_topic;
        std::string right_hand_frame_id, left_hand_frame_id;
        double publish_rate;

        nh_.param<std::string>("right_hand_can_interface", right_hand_can_interface, "can0");
        nh_.param<std::string>("left_hand_can_interface", left_hand_can_interface, "can1");
        nh_.param<std::string>("right_hand_topic", right_hand_topic, "/force6d_right_hand_force_torque");
        nh_.param<std::string>("left_hand_topic", left_hand_topic, "/force6d_left_hand_force_torque");
        nh_.param<std::string>("right_hand_frame_id", right_hand_frame_id, "force6d_right_hand");
        nh_.param<std::string>("left_hand_frame_id", left_hand_frame_id, "force6d_left_hand");
        nh_.param<double>("publish_rate", publish_rate, 30.0);

        ROS_INFO("Right hand CAN interface: %s", right_hand_can_interface.c_str());
        ROS_INFO("Left hand CAN interface: %s", left_hand_can_interface.c_str());
        ROS_INFO("Right hand topic: %s", right_hand_topic.c_str());
        ROS_INFO("Left hand topic: %s", left_hand_topic.c_str());
        ROS_INFO("Publish rate: %.1f Hz", publish_rate);

        // 初始化CAN驱动
        if (!right_hand_driver_.init(right_hand_can_interface, 1000000)) {
            ROS_ERROR("Failed to initialize right hand CAN driver");
            ros::shutdown();
            return;
        }

        if (!left_hand_driver_.init(left_hand_can_interface, 1000000)) {
            ROS_ERROR("Failed to initialize left hand CAN driver");
            ros::shutdown();
            return;
        }

        // 创建话题发布者
        right_hand_pub_ = nh_.advertise<geometry_msgs::WrenchStamped>(right_hand_topic, 10);
        left_hand_pub_ = nh_.advertise<geometry_msgs::WrenchStamped>(left_hand_topic, 10);

        right_hand_frame_id_ = right_hand_frame_id;
        left_hand_frame_id_ = left_hand_frame_id;

        // 创建定时器
        timer_ = nh_.createTimer(ros::Duration(1.0 / publish_rate), 
                                  &Force6DNode::timerCallback, this);

        ROS_INFO("Force6D node started successfully");
    }

    ~Force6DNode() {
        right_hand_driver_.close();
        left_hand_driver_.close();
    }

private:
    void timerCallback(const ros::TimerEvent& event) {
        // 处理右手数据
        if (right_hand_driver_.isInitialized()) {
            std::vector<float> forces, torques;
            if (right_hand_driver_.sendRequest()) {
                if (right_hand_driver_.receiveData(forces, torques, 1000)) {
                    publishWrench(right_hand_pub_, right_hand_frame_id_, forces, torques);
                } else {
                    ROS_WARN("Failed to receive right hand data");
                }
            } else {
                ROS_WARN("Failed to send right hand request");
            }
        }

        // 处理左手数据
        if (left_hand_driver_.isInitialized()) {
            std::vector<float> forces, torques;
            if (left_hand_driver_.sendRequest()) {
                if (left_hand_driver_.receiveData(forces, torques, 1000)) {
                    publishWrench(left_hand_pub_, left_hand_frame_id_, forces, torques);
                } else {
                    ROS_WARN("Failed to receive left hand data");
                }
            } else {
                ROS_WARN("Failed to send left hand request");
            }
        }
    }

    void publishWrench(ros::Publisher& pub, const std::string& frame_id,
                       const std::vector<float>& forces, 
                       const std::vector<float>& torques) {
        if (forces.size() < 3 || torques.size() < 3) {
            ROS_ERROR("Invalid data size: forces=%zu, torques=%zu", 
                     forces.size(), torques.size());
            return;
        }

        geometry_msgs::WrenchStamped msg;
        msg.header.stamp = ros::Time::now();
        msg.header.frame_id = frame_id;
        
        msg.wrench.force.x = forces[0];
        msg.wrench.force.y = forces[1];
        msg.wrench.force.z = forces[2];
        
        msg.wrench.torque.x = torques[0];
        msg.wrench.torque.y = torques[1];
        msg.wrench.torque.z = torques[2];

        pub.publish(msg);
    }

    ros::NodeHandle nh_;
    ros::Publisher right_hand_pub_;
    ros::Publisher left_hand_pub_;
    ros::Timer timer_;
    
    force6d_leju_can_read::Force6DCanDriver right_hand_driver_;
    force6d_leju_can_read::Force6DCanDriver left_hand_driver_;
    
    std::string right_hand_frame_id_;
    std::string left_hand_frame_id_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "force6d_node");
    
    Force6DNode node;
    
    ros::spin();
    
    return 0;
}

