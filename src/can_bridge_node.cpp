#include <ros/ros.h>
#include <can_msgs/Frame.h>
#include <std_msgs/Int32.h>
#include <std_msgs/String.h>
#include <std_msgs/Float32.h>
#include <std_msgs/UInt8.h>
#include <geometry_msgs/Twist.h>
#include <serial/serial.h>
#include <string>
#include <vector>

class CANBridgeNode {
private:
    ros::NodeHandle nh_;
    ros::NodeHandle private_nh_;
    
    // 发布者和订阅者
    ros::Publisher can_rx_pub_;      // 发布接收到的CAN消息
    ros::Publisher status_pub_;       // 发布状态信息
    ros::Publisher speed_response_pub_; // 发布速度响应
    ros::Publisher servo_angle_pub_;   // 发布舵机角度
    ros::Publisher angular_velocity_pub_; // 发布角速度
    ros::Publisher twist_pub_;         // 发布Twist消息
    ros::Subscriber can_tx_sub_;      // 订阅要发送的CAN消息
    ros::Subscriber speed_query_sub_; // 订阅速度查询指令
    
    // 串口对象
    serial::Serial serial_;
    
    // 参数
    std::string port_;
    int baudrate_;
    bool enable_debug_;
    
    // 状态变量
    bool is_connected_;
    uint32_t rx_count_;
    uint32_t tx_count_;
    
    // 角度转换参数
    double servo_center_angle_;  // 舵机中位角度
    double steering_ratio_;      // 转向比
    double max_steering_angle_;  // 最大转向角度
    
public:
    CANBridgeNode() : nh_("~"), private_nh_("~") {
        // 初始化参数
        initParameters();
        
        // 初始化发布者和订阅者
        can_rx_pub_ = nh_.advertise<can_msgs::Frame>("/can_rx", 100);
        status_pub_ = nh_.advertise<std_msgs::String>("/can_bridge_status", 10);
        speed_response_pub_ = nh_.advertise<std_msgs::String>("/vehicle/speed_response", 10);
        servo_angle_pub_ = nh_.advertise<std_msgs::Float32>("/vehicle/servo_angle", 10);
        angular_velocity_pub_ = nh_.advertise<std_msgs::Float32>("/vehicle/angular_velocity", 10);
        twist_pub_ = nh_.advertise<geometry_msgs::Twist>("/vehicle/twist", 10);
        can_tx_sub_ = nh_.subscribe("/can_tx", 100, &CANBridgeNode::canTxCallback, this);
        speed_query_sub_ = nh_.subscribe("/vehicle/speed_query", 10, &CANBridgeNode::speedQueryCallback, this);
        
        // 连接串口
        if (connectSerial()) {
            setupCAN();
            startReading();
        }
        
        ROS_INFO("CAN Bridge Node initialized");
    }
    
    ~CANBridgeNode() {
        if (serial_.isOpen()) {
            serial_.close();
        }
    }
    
private:
    void initParameters() {
        private_nh_.param("port", port_, std::string("/dev/ttyUSB0"));
        private_nh_.param("baudrate", baudrate_, 2000000);
        private_nh_.param("enable_debug", enable_debug_, false);
        
        // 角度转换参数
        private_nh_.param("servo_center_angle", servo_center_angle_, 90.0);
        private_nh_.param("steering_ratio", steering_ratio_, 15.0);
        private_nh_.param("max_steering_angle", max_steering_angle_, 30.0);
        
        ROS_INFO("CAN Bridge parameters:");
        ROS_INFO("  Port: %s", port_.c_str());
        ROS_INFO("  Baudrate: %d", baudrate_);
        ROS_INFO("  Debug: %s", enable_debug_ ? "enabled" : "disabled");
        ROS_INFO("  Servo center angle: %.1f°", servo_center_angle_);
        ROS_INFO("  Steering ratio: %.1f", steering_ratio_);
        ROS_INFO("  Max steering angle: %.1f°", max_steering_angle_);
    }
    
    bool connectSerial() {
        try {
            serial_.setPort(port_);
            serial_.setBaudrate(baudrate_);
            // 修复：先用变量接收Timeout对象
            serial::Timeout timeout = serial::Timeout::simpleTimeout(1000);
            serial_.setTimeout(timeout);
            serial_.open();
            
            is_connected_ = true;
            ROS_INFO("Successfully connected to %s", port_.c_str());
            return true;
        } catch (serial::IOException& e) {
            ROS_ERROR("Failed to open serial port %s: %s", port_.c_str(), e.what());
            return false;
        }
    }
    
    void setupCAN() {
        // 计算校验和函数
        auto calculate_checksum = [](const std::vector<uint8_t>& data) -> uint8_t {
            uint8_t checksum = 0;
            for (size_t i = 2; i < data.size(); i++) {
                checksum += data[i];
            }
            return checksum & 0xff;
        };
        
        // 配置命令：标准帧、可变长度协议、接收所有ID
        std::vector<uint8_t> set_can_baudrate = {
            0xAA, 0x55, 0x12, 0x03, 0x01,  // 0x01=标准帧
            0x00, 0x00, 0x00, 0x00,        // 过滤器
            0x00, 0x00, 0x00, 0x00,        // 掩码
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00
        };
        
        uint8_t checksum = calculate_checksum(set_can_baudrate);
        set_can_baudrate.push_back(checksum);
        
        // 发送配置命令
        serial_.write(set_can_baudrate);
        ROS_INFO("CAN configuration command sent");
        
        // 等待配置生效
        ros::Duration(0.5).sleep();
        
        // 读取配置响应
        std::string response_str = serial_.read(100); // 修复：先用string接收
        std::vector<uint8_t> response(response_str.begin(), response_str.end()); // 转为vector
        if (!response.empty()) {
            ROS_INFO("Device response received");
            if (enable_debug_) {
                std::string hex_response;
                for (uint8_t byte : response) {
                    char hex[4];
                    snprintf(hex, sizeof(hex), "%02x ", byte);
                    hex_response += hex;
                }
                ROS_DEBUG("Response: %s", hex_response.c_str());
            }
        } else {
            ROS_WARN("No device response received");
        }
    }
    
    void startReading() {
        // 清空缓冲区
        serial_.flushInput();
        serial_.flushOutput();
        
        ROS_INFO("Starting CAN message reading...");
    }
    
    void canTxCallback(const can_msgs::Frame::ConstPtr& msg) {
        if (!is_connected_) {
            ROS_WARN("Serial not connected, cannot send CAN message");
            return;
        }
        
        // 构建CAN发送帧
        std::vector<uint8_t> frame;
        frame.push_back(0xAA);  // 帧头
        
        // 控制字节：标准帧数据帧
        uint8_t control_byte = 0xC0 | (msg->dlc & 0x0F);
        frame.push_back(control_byte);
        
        // CAN ID（小端序）
        frame.push_back(msg->id & 0xFF);           // ID低字节
        frame.push_back((msg->id >> 8) & 0xFF);    // ID高字节
        
        // 数据
        for (int i = 0; i < msg->dlc && i < 8; i++) {
            frame.push_back(msg->data[i]);
        }
        
        // 结束符
        frame.push_back(0x55);
        
        // 发送帧
        try {
            serial_.write(frame);
            tx_count_++;
            
            if (enable_debug_) {
                std::string hex_frame;
                for (uint8_t byte : frame) {
                    char hex[4];
                    snprintf(hex, sizeof(hex), "%02x ", byte);
                    hex_frame += hex;
                }
                ROS_DEBUG("Sent CAN frame: %s", hex_frame.c_str());
            }
        } catch (serial::IOException& e) {
            ROS_ERROR("Failed to send CAN message: %s", e.what());
        }
    }
    
    void speedQueryCallback(const std_msgs::UInt8::ConstPtr& msg) {
        if (!is_connected_) {
            ROS_WARN("Serial not connected, cannot send speed query");
            return;
        }
        
        uint8_t drive_id = msg->data;
        
        // 构建速度查询CAN消息
        can_msgs::Frame can_msg;
        can_msg.header.stamp = ros::Time::now();
        can_msg.id = 0x05;  // ROS控制ID
        can_msg.dlc = 2;
        can_msg.is_extended = false;
        can_msg.data[0] = 0x05;  // 速度查询指令
        can_msg.data[1] = drive_id;  // 驱动器ID
        
        // 发送CAN消息
        canTxCallback(boost::make_shared<can_msgs::Frame>(can_msg));
        
        ROS_INFO("Speed query sent for drive %d", drive_id);
    }
    
    void processReceivedData() {
        if (!is_connected_) {
            return;
        }
        
        // 读取可用数据
        size_t available = serial_.available();
        if (available == 0) {
            return;
        }
        
        std::string data_str = serial_.read(available); // 修复：先用string接收
        std::vector<uint8_t> data(data_str.begin(), data_str.end()); // 转为vector
        
        // 处理接收到的数据
        static std::vector<uint8_t> buffer;
        buffer.insert(buffer.end(), data.begin(), data.end());
        
        // 处理缓冲区中的完整帧
        while (buffer.size() > 0) {
            // 寻找帧头
            if (buffer[0] != 0xAA) {
                buffer.erase(buffer.begin());
                continue;
            }
            
            if (buffer.size() < 2) {
                break;
            }
            
            uint8_t control_byte = buffer[1];
            
            // 确定帧长度
            int frame_length = 0;
            if ((control_byte & 0xC0) == 0xC0) {  // CAN数据帧
                int data_length = control_byte & 0x0F;
                if (control_byte & 0x20) {  // 扩展帧
                    frame_length = 7 + data_length;
                } else {  // 标准帧
                    frame_length = 5 + data_length;
                }
            } else if (control_byte == 0x55) {  // 设备状态
                frame_length = 20;
            } else {
                frame_length = 5;  // 假设最小长度
            }
            
            if (buffer.size() < frame_length) {
                break;
            }
            
            // 提取帧
            std::vector<uint8_t> frame_data(buffer.begin(), buffer.begin() + frame_length);
            buffer.erase(buffer.begin(), buffer.begin() + frame_length);
            
            // 解析CAN帧
            if ((frame_data[0] == 0xAA) && ((frame_data[1] & 0xC0) == 0xC0)) {
                int data_len = frame_data[1] & 0x0F;
                bool is_extended = (frame_data[1] & 0x20) != 0;
                
                if (is_extended) {
                    // 扩展帧
                    if (frame_data.size() >= 7 + data_len) {
                        uint32_t can_id = (frame_data[5] << 24) | (frame_data[4] << 16) | 
                                        (frame_data[3] << 8) | frame_data[2];
                        
                        can_msgs::Frame can_msg;
                        can_msg.header.stamp = ros::Time::now();
                        can_msg.id = can_id;
                        can_msg.dlc = data_len;
                        can_msg.is_extended = true;
                        
                        for (int i = 0; i < data_len && i < 8; i++) {
                            can_msg.data[i] = frame_data[6 + i];
                        }
                        
                        can_rx_pub_.publish(can_msg);
                        rx_count_++;
                        
                        if (enable_debug_) {
                            ROS_DEBUG("Received extended CAN frame: ID=0x%08X, DLC=%d", can_id, data_len);
                        }
                    }
                } else {
                    // 标准帧
                    if (frame_data.size() >= 5 + data_len) {
                        uint16_t can_id = (frame_data[3] << 8) | frame_data[2];
                        
                        can_msgs::Frame can_msg;
                        can_msg.header.stamp = ros::Time::now();
                        can_msg.id = can_id;
                        can_msg.dlc = data_len;
                        can_msg.is_extended = false;
                        
                        for (int i = 0; i < data_len && i < 8; i++) {
                            can_msg.data[i] = frame_data[4 + i];
                        }
                        
                        can_rx_pub_.publish(can_msg);
                        rx_count_++;
                        
                        // 处理速度查询响应（来自驱动器ID 1-4）
                        if (can_id >= 1 && can_id <= 4 && data_len >= 5) {
                            if (frame_data[4] == 0x04) {  // 速度查询响应
                                int32_t erpm = (frame_data[5] << 24) | (frame_data[6] << 16) | 
                                             (frame_data[7] << 8) | frame_data[8];
                                
                                std_msgs::String speed_msg;
                                speed_msg.data = "Drive " + std::to_string(can_id) + 
                                               " Speed: " + std::to_string(erpm) + " ERPM";
                                speed_response_pub_.publish(speed_msg);
                                
                                ROS_INFO("Speed response: Drive %d = %d ERPM", can_id, erpm);
                            }
                        }
                        
                        // 处理角度消息 (CAN ID 0x05) - 根据STM32发送的2字节角度数据
                        if (can_id == 0x05 && data_len == 2) {
                            // 解析2字节角度数据 (大端序)
                            uint16_t angle_raw = (frame_data[4] << 8) | frame_data[5];
                            
                            // 转换为舵机角度 (0-180度)
                            double servo_angle = static_cast<double>(angle_raw);
                            
                            // 发布舵机角度
                            std_msgs::Float32 angle_msg;
                            angle_msg.data = servo_angle;
                            servo_angle_pub_.publish(angle_msg);
                            
                            // 计算角速度 (舵机角度变化率)
                            static double last_servo_angle = servo_angle;
                            static ros::Time last_time = ros::Time::now();
                            ros::Time current_time = ros::Time::now();
                            
                            double dt = (current_time - last_time).toSec();
                            if (dt > 0.0) {
                                double angle_change = servo_angle - last_servo_angle;
                                double angular_velocity_rad_per_sec = (angle_change * M_PI / 180.0) / dt;
                                
                                // 限制角速度范围
                                angular_velocity_rad_per_sec = std::max(-2.0, std::min(2.0, angular_velocity_rad_per_sec));
                                
                                // 发布角速度
                                std_msgs::Float32 angular_velocity_msg;
                                angular_velocity_msg.data = angular_velocity_rad_per_sec;
                                angular_velocity_pub_.publish(angular_velocity_msg);
                                
                                // 发布Twist消息 (用于里程计)
                                geometry_msgs::Twist twist_msg;
                                twist_msg.angular.z = angular_velocity_rad_per_sec;
                                twist_pub_.publish(twist_msg);
                                
                                if (enable_debug_) {
                                    ROS_DEBUG("CAN ID 0x05: Angle=%.1f° -> Angular Velocity=%.3f rad/s", 
                                             servo_angle, angular_velocity_rad_per_sec);
                                }
                                
                                last_servo_angle = servo_angle;
                                last_time = current_time;
                            }
                        }
                        
                        if (enable_debug_) {
                            ROS_DEBUG("Received standard CAN frame: ID=0x%04X, DLC=%d", can_id, data_len);
                        }
                    }
                }
            }
        }
    }
    
    void publishStatus() {
        std_msgs::String status_msg;
        // 修复：用std::string拼接
        status_msg.data = std::string("CAN Bridge Status: ") +
                         (is_connected_ ? "Connected" : "Disconnected") +
                         ", RX: " + std::to_string(rx_count_) +
                         ", TX: " + std::to_string(tx_count_);
        status_pub_.publish(status_msg);
    }
    
public:
    void run() {
        ros::Rate rate(100);  // 100Hz
        
        while (ros::ok()) {
            // 处理接收到的数据
            processReceivedData();
            
            // 发布状态信息
            static int status_counter = 0;
            if (++status_counter >= 100) {  // 每秒发布一次状态
                publishStatus();
                status_counter = 0;
            }
            
            ros::spinOnce();
            rate.sleep();
        }
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "can_bridge_node");
    
    CANBridgeNode node;
    node.run();
    
    return 0;
} 