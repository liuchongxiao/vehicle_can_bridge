#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <std_msgs/Int32.h>
#include <std_msgs/Float32.h>
#include <std_msgs/UInt8.h>
#include <std_msgs/String.h>
#include <can_msgs/Frame.h>
#include <string>

// ROS控制CAN ID和组合控制指令码
#define ROS_CONTROL_CAN_ID      0x06    // ROS控制消息CAN ID，STM32接收
#define STM32_FEEDBACK_CAN_ID   0x05    // STM32反馈消息CAN ID（舵机角度等）
#define CMD_TYPE_COMBINED       0x01    // 组合控制指令码（线速度+角速度）
#define CMD_TYPE_SPEED_QUERY    0x05    // 速度查询指令码

class CmdVelToCANNode {
private:
    ros::NodeHandle nh_;
    ros::Subscriber cmd_vel_sub_;
    ros::Subscriber speed_query_sub_;
    ros::Publisher can_pub_;
    ros::Publisher status_pub_;
    ros::Publisher speed_response_pub_;
    
    // 车辆参数
    double wheel_base_;      // 轮距 (m)
    double wheel_radius_;    // 轮子半径 (m)
    double wheel_diameter_;  // 轮子直径 (m)
    double max_linear_speed_; // 最大线速度 (m/s)
    double max_angular_speed_; // 最大角速度 (rad/s)
    
    // 电机参数
    int motor_pole_pairs_;   // 电机磁极对数
    int max_erpm_;           // 最大ERPM
    
    // 控制参数
    double linear_scale_;    // 线速度缩放因子
    double angular_scale_;   // 角速度缩放因子
    
    // 控制模式
    bool auto_mode_;        // 自动模式标志
    
    // 速度查询参数
    double query_frequency_; // 查询频率 (Hz)
    bool auto_query_;       // 是否启用自动查询
    ros::Timer query_timer_; // 查询定时器
    
public:
    CmdVelToCANNode() : nh_("~") {
        // 初始化参数
        initParameters();
        
        // 订阅cmd_vel话题
        cmd_vel_sub_ = nh_.subscribe("/cmd_vel", 10, &CmdVelToCANNode::cmdVelCallback, this);
        
        // 订阅速度查询话题
        speed_query_sub_ = nh_.subscribe("/vehicle/speed_query", 10, &CmdVelToCANNode::speedQueryCallback, this);
        
        // 发布CAN消息
        can_pub_ = nh_.advertise<can_msgs::Frame>("/can_tx", 10);
        
        // 发布状态信息
        status_pub_ = nh_.advertise<std_msgs::Int32>("/control_mode", 10);
        
        // 发布速度响应
        speed_response_pub_ = nh_.advertise<std_msgs::String>("/vehicle/speed_response", 10);
        
        ROS_INFO("CmdVelToCANNode initialized");
        ROS_INFO("Vehicle parameters: wheel_base=%.2fm, wheel_radius=%.3fm", wheel_base_, wheel_radius_);
        ROS_INFO("Control limits: max_linear=%.2fm/s, max_angular=%.2frad/s", max_linear_speed_, max_angular_speed_);
        ROS_INFO("CAN ID: ROS_CONTROL=0x%02X (to STM32)", ROS_CONTROL_CAN_ID);
        ROS_INFO("Speed query: frequency=%.1fHz, auto_query=%s", query_frequency_, auto_query_ ? "enabled" : "disabled");
        
        // 如果启用自动查询，启动定时器
        if (auto_query_) {
            query_timer_ = nh_.createTimer(ros::Duration(1.0 / query_frequency_), 
                                         &CmdVelToCANNode::autoQueryCallback, this);
            ROS_INFO("Auto speed query timer started");
        }
    }
    
    ~CmdVelToCANNode() {
        // 节点退出时发送停止指令
        ROS_WARN("Shutting down - sending STOP command to vehicle...");
        
        // 发送多次停止指令确保STM32收到
        for (int i = 0; i < 5; i++) {
            sendCombinedControlCommand(0.0, 0.0);  // 发送零速度指令
            ros::Duration(0.05).sleep();  // 等待50ms
        }
        
        ROS_INFO("Vehicle STOP commands sent (x5)");
        ros::Duration(0.2).sleep();  // 最后等待200ms确保发送完成
    }
    
private:
    void initParameters() {
        // 车辆物理参数
        nh_.param("wheel_base", wheel_base_, 0.3);
        nh_.param("wheel_diameter", wheel_diameter_, 0.225);  // 225mm直径
        wheel_radius_ = wheel_diameter_ / 2.0;  // 计算半径
        nh_.param("max_linear_speed", max_linear_speed_, 0.8);
        nh_.param("max_angular_speed", max_angular_speed_, 1.0);
        
        // 电机参数
        nh_.param("motor_pole_pairs", motor_pole_pairs_, 15);  // 磁极对数
        nh_.param("max_erpm", max_erpm_, 1000);                // 最大ERPM
        
        // 控制参数
        nh_.param("linear_scale", linear_scale_, 1.0);
        nh_.param("angular_scale", angular_scale_, 1.0);
        
        // 速度查询参数
        nh_.param("query_frequency", query_frequency_, 1.0);  // 默认1Hz
        nh_.param("auto_query", auto_query_, false);          // 默认关闭自动查询
        
        auto_mode_ = false;
        
        // 打印电机参数
        ROS_INFO("Motor parameters: pole_pairs=%d, max_erpm=%d, wheel_diameter=%.3fm", 
                 motor_pole_pairs_, max_erpm_, wheel_diameter_);
    }
    
    void cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg) {
        // 限制速度范围到±2m/s
        double linear_x = std::max(-max_linear_speed_, std::min(max_linear_speed_, msg->linear.x * linear_scale_));
        double angular_z = std::max(-max_angular_speed_, std::min(max_angular_speed_, msg->angular.z * angular_scale_));
        
        // 记录速度限制信息
        if (msg->linear.x > max_linear_speed_ || msg->linear.x < -max_linear_speed_) {
            ROS_WARN("线速度超出限制范围±%.1fm/s，已限制为%.1fm/s", max_linear_speed_, linear_x);
        }
        
        // 发送组合控制指令（线速度+角速度）给STM32
        sendCombinedControlCommand(linear_x, angular_z);
        
        // 发布控制模式状态
        std_msgs::Int32 mode_msg;
        mode_msg.data = auto_mode_ ? 1 : 0;
        status_pub_.publish(mode_msg);
    }
    
    void sendCombinedControlCommand(double linear_x, double angular_z) {
        
        double v_left, v_right;
        v_left = linear_x;
        v_right = linear_x;
        
        // 1. 转换为ERPM
        // ERPM = 速度 * 磁极对数 * 60 / (PI * 轮径)
        int32_t erpm_left = static_cast<int32_t>(
            v_left * motor_pole_pairs_ * 60.0 / (M_PI * wheel_diameter_)
        );
        int32_t erpm_right = static_cast<int32_t>(
            v_right * motor_pole_pairs_ * 60.0 / (M_PI * wheel_diameter_)
        );
        
        // 限制ERPM范围
        erpm_left = std::max(-max_erpm_, std::min(max_erpm_, erpm_left));
        erpm_right = std::max(-max_erpm_, std::min(max_erpm_, erpm_right));
        
        // 2. 角速度转换为舵机角度（辅助转向）
        // 舵机角度范围：0-180度，中位90度
        double servo_angle = 90.0 - angular_z * 60.0;  // 负号反转舵机方向
        servo_angle = std::max(0.0, std::min(180.0, servo_angle));
        
        // 3. 构建组合控制消息发送给STM32
        can_msgs::Frame combined_msg;
        combined_msg.id = ROS_CONTROL_CAN_ID;  // 发送给STM32的CAN ID
        combined_msg.dlc = 8;
        combined_msg.data[0] = CMD_TYPE_COMBINED;  // 组合控制指令码
        
        // 左侧电机ERPM (4字节，大端序) - STM32会转发给布瑞特驱动器
        combined_msg.data[1] = (erpm_left >> 24) & 0xFF;
        combined_msg.data[2] = (erpm_left >> 16) & 0xFF;
        combined_msg.data[3] = (erpm_left >> 8) & 0xFF;
        combined_msg.data[4] = erpm_left & 0xFF;
        
        // 舵机角度 (2字节，大端序) - STM32会转换为PWM信号
        int16_t servo_angle_int = static_cast<int16_t>(servo_angle);
        combined_msg.data[5] = (servo_angle_int >> 8) & 0xFF;
        combined_msg.data[6] = servo_angle_int & 0xFF;
        
        // 保留字节
        combined_msg.data[7] = 0x00;
        
        // 发送组合控制消息给STM32（左侧）
        can_pub_.publish(combined_msg);
        
        // 调试信息（仅在DEBUG级别输出）
        ROS_DEBUG("Diff Control: v=%.2f ang=%.2f | L=%.2f(%d) R=%.2f(%d) servo=%.1f", 
                  linear_x, angular_z, v_left, erpm_left, v_right, erpm_right, servo_angle);
        
        // TODO: 当前只发送了左侧速度到STM32
        // 需要修改协议支持左右独立控制，或者在STM32端根据舵机角度调整左右速度
    }
    
    void speedQueryCallback(const std_msgs::UInt8::ConstPtr& msg) {
        uint8_t drive_id = msg->data;
        
        if (drive_id == 0xFF) {
            // 查询所有驱动器
            ROS_INFO("发送速度查询指令: 查询所有驱动器");
            for (int i = 1; i <= 4; i++) {
                sendSpeedQueryToDrive(i);
            }
        } else if (drive_id >= 1 && drive_id <= 4) {
            // 查询指定驱动器
            ROS_INFO("发送速度查询指令: 查询驱动器 %d", drive_id);
            sendSpeedQueryToDrive(drive_id);
        } else {
            ROS_WARN("无效的驱动器ID: %d，有效范围: 1-4", drive_id);
        }
    }
    
    void sendSpeedQueryToDrive(uint8_t drive_id) {
        // 构建速度查询CAN消息，直接发送给驱动器
        can_msgs::Frame query_msg;
        query_msg.id = drive_id;  // 直接发送给驱动器ID
        query_msg.dlc = 5;
        query_msg.data[0] = 0x04;  // 速度查询指令头
        query_msg.data[1] = 0x00;  // 查询当前速度
        query_msg.data[2] = 0x00;
        query_msg.data[3] = 0x00;
        query_msg.data[4] = 0x00;
        
        // 直接发送给驱动器
        can_pub_.publish(query_msg);
    }
    
    void autoQueryCallback(const ros::TimerEvent& event) {
        // 自动查询所有驱动器速度
        ROS_DEBUG("Auto querying all drives...");
        for (int i = 1; i <= 4; i++) {
            sendSpeedQueryToDrive(i);
        }
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "cmd_vel_to_can_node");
    
    CmdVelToCANNode node;
    
    ros::spin();
    
    return 0;
} 