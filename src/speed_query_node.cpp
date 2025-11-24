#include <ros/ros.h>
#include <can_msgs/Frame.h>
#include <std_msgs/Float32.h>
#include <std_msgs/String.h>
#include <serial/serial.h>
#include <string>
#include <vector>
#include <map>
#include <chrono>

class SpeedQueryNode {
private:
    ros::NodeHandle nh_;
    ros::NodeHandle private_nh_;
    
    // 发布者和订阅者
    ros::Publisher can_tx_pub_;      // 发布CAN发送消息
    ros::Publisher speed_pub_;        // 发布速度消息
    ros::Publisher status_pub_;       // 发布状态信息
    ros::Subscriber can_rx_sub_;      // 订阅CAN接收消息
    
    // 串口对象
    serial::Serial serial_;
    
    // 参数
    std::string port_;
    int baudrate_;
    bool enable_debug_;
    double query_frequency_;          // 查询频率 (Hz)
    int motor_pole_pairs_;           // 电机磁极对数
    double wheel_radius_;             // 轮子半径 (m)
    
    // 状态变量
    bool is_connected_;
    uint32_t query_count_;
    uint32_t response_count_;
    
    // 驱动器状态
    std::map<int, double> drive_speeds_;  // 驱动器ID -> RPM
    std::map<int, ros::Time> last_query_time_;  // 上次查询时间
    std::map<int, bool> waiting_response_;  // 是否等待响应
    
    // 查询参数
    const uint8_t QUERY_CMD = 0x0F;  // 查询指令
    const uint8_t QUERY_DATA = 0x01; // 查询数据
    
public:
    SpeedQueryNode() : nh_("~"), private_nh_("~"), 
                      query_count_(0), response_count_(0) {
        // 初始化参数
        initParameters();
        
        // 初始化发布者和订阅者
        can_tx_pub_ = nh_.advertise<can_msgs::Frame>("/can_tx", 10);
        speed_pub_ = nh_.advertise<std_msgs::String>("/vehicle/speed_response", 10);
        status_pub_ = nh_.advertise<std_msgs::String>("/speed_query_status", 10);
        can_rx_sub_ = nh_.subscribe("/can_rx", 100, &SpeedQueryNode::canRxCallback, this);
        
        // 初始化驱动器状态
        for (int i = 1; i <= 4; i++) {
            drive_speeds_[i] = 0.0;
            last_query_time_[i] = ros::Time::now();
            waiting_response_[i] = false;
        }
        
        // 连接串口
        if (connectSerial()) {
            setupCAN();
            startReading();
        }
        
        ROS_INFO("Speed Query Node initialized");
        ROS_INFO("Query frequency: %.1f Hz", query_frequency_);
        ROS_INFO("Motor pole pairs: %d", motor_pole_pairs_);
        ROS_INFO("Wheel radius: %.3f m", wheel_radius_);
    }
    
    ~SpeedQueryNode() {
        if (serial_.isOpen()) {
            serial_.close();
        }
    }
    
private:
    void initParameters() {
        private_nh_.param("port", port_, std::string("/dev/ttyUSB0"));
        private_nh_.param("baudrate", baudrate_, 2000000);
        private_nh_.param("enable_debug", enable_debug_, false);
        private_nh_.param("query_frequency", query_frequency_, 1.0);  // 默认1Hz
        private_nh_.param("motor_pole_pairs", motor_pole_pairs_, 15); // 电机磁极对数
        private_nh_.param("wheel_radius", wheel_radius_, 0.1275);     // 轮子半径
        
        ROS_INFO("Speed Query parameters:");
        ROS_INFO("  Port: %s", port_.c_str());
        ROS_INFO("  Baudrate: %d", baudrate_);
        ROS_INFO("  Query frequency: %.1f Hz", query_frequency_);
        ROS_INFO("  Motor pole pairs: %d", motor_pole_pairs_);
        ROS_INFO("  Wheel radius: %.3f m", wheel_radius_);
    }
    
    bool connectSerial() {
        try {
            serial_.setPort(port_);
            serial_.setBaudrate(baudrate_);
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
    }
    
    void startReading() {
        // 清空缓冲区
        serial_.flushInput();
        serial_.flushOutput();
        
        ROS_INFO("Starting CAN message reading...");
    }
    
    void sendSpeedQuery(int drive_id) {
        if (!is_connected_) {
            ROS_WARN("Serial not connected, cannot send speed query");
            return;
        }
        
        // 构建CAN发送帧
        std::vector<uint8_t> frame;
        frame.push_back(0xAA);  // 帧头
        
        // 控制字节：标准帧数据帧，DLC=2
        uint8_t control_byte = 0xC0 | 0x02;  // DLC=2
        frame.push_back(control_byte);
        
        // CAN ID（小端序）
        frame.push_back(drive_id & 0xFF);           // ID低字节
        frame.push_back((drive_id >> 8) & 0xFF);    // ID高字节
        
        // 数据：0F 01
        frame.push_back(QUERY_CMD);  // 0x0F
        frame.push_back(QUERY_DATA); // 0x01
        
        // 结束符
        frame.push_back(0x55);
        
        // 发送帧
        try {
            serial_.write(frame);
            query_count_++;
            waiting_response_[drive_id] = true;
            last_query_time_[drive_id] = ros::Time::now();
            
            if (enable_debug_) {
                std::string hex_frame;
                for (uint8_t byte : frame) {
                    char hex[4];
                    snprintf(hex, sizeof(hex), "%02x ", byte);
                    hex_frame += hex;
                }
                ROS_DEBUG("Sent speed query to drive %d: %s", drive_id, hex_frame.c_str());
            }
        } catch (serial::IOException& e) {
            ROS_ERROR("Failed to send speed query: %s", e.what());
        }
    }
    
    void canRxCallback(const can_msgs::Frame::ConstPtr& msg) {
        // 检查是否是驱动器响应 (ID 1-4)
        if (msg->id >= 1 && msg->id <= 4 && msg->dlc >= 6) {
            // 检查是否是速度查询响应
            if (msg->data[0] == QUERY_CMD && msg->data[1] == QUERY_DATA) {
                // 解析ERPM (4字节，大端序)
                int32_t erpm = (msg->data[2] << 24) | (msg->data[3] << 16) | 
                             (msg->data[4] << 8) | msg->data[5];
                
                // 计算RPM
                double rpm = static_cast<double>(erpm) / motor_pole_pairs_;
                
                // 更新驱动器速度
                drive_speeds_[msg->id] = rpm;
                waiting_response_[msg->id] = false;
                response_count_++;
                
                // 发布速度响应
                std_msgs::String speed_msg;
                speed_msg.data = "Drive " + std::to_string(msg->id) + 
                               " Speed: " + std::to_string(erpm) + " ERPM (" + 
                               std::to_string(rpm) + " RPM)";
                speed_pub_.publish(speed_msg);
                
                if (enable_debug_) {
                    ROS_DEBUG("Drive %d: ERPM=%d, RPM=%.1f", msg->id, erpm, rpm);
                }
            }
        }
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
        
        std::string data_str = serial_.read(available);
        std::vector<uint8_t> data(data_str.begin(), data_str.end());
        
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
                
                if (!is_extended && frame_data.size() >= 5 + data_len) {
                    uint16_t can_id = (frame_data[3] << 8) | frame_data[2];
                    
                    // 检查是否是驱动器响应 (ID 1-4)
                    if (can_id >= 1 && can_id <= 4 && data_len >= 6) {
                        // 检查是否是速度查询响应
                        if (frame_data[4] == QUERY_CMD && frame_data[5] == QUERY_DATA) {
                            // 解析ERPM (4字节，大端序)
                            int32_t erpm = (frame_data[6] << 24) | (frame_data[7] << 16) | 
                                         (frame_data[8] << 8) | frame_data[9];
                            
                            // 计算RPM
                            double rpm = static_cast<double>(erpm) / motor_pole_pairs_;
                            
                            // 更新驱动器速度
                            drive_speeds_[can_id] = rpm;
                            waiting_response_[can_id] = false;
                            response_count_++;
                            
                            // 发布速度响应
                            std_msgs::String speed_msg;
                            speed_msg.data = "Drive " + std::to_string(can_id) + 
                                           " Speed: " + std::to_string(erpm) + " ERPM (" + 
                                           std::to_string(rpm) + " RPM)";
                            speed_pub_.publish(speed_msg);
                            
                            if (enable_debug_) {
                                ROS_DEBUG("Drive %d: ERPM=%d, RPM=%.1f", can_id, erpm, rpm);
                            }
                        }
                    }
                }
            }
        }
    }
    
    void publishStatus() {
        std_msgs::String status_msg;
        status_msg.data = std::string("Speed Query Status: ") +
                         (is_connected_ ? "Connected" : "Disconnected") +
                         ", Queries: " + std::to_string(query_count_) +
                         ", Responses: " + std::to_string(response_count_);
        status_pub_.publish(status_msg);
    }
    
    void checkTimeouts() {
        ros::Time now = ros::Time::now();
        for (int i = 1; i <= 4; i++) {
            if (waiting_response_[i]) {
                double timeout = (now - last_query_time_[i]).toSec();
                if (timeout > 1.0) {  // 1秒超时
                    ROS_WARN("Drive %d response timeout (%.1fs)", i, timeout);
                    waiting_response_[i] = false;
                }
            }
        }
    }
    
public:
    void run() {
        ros::Rate rate(10);  // 10Hz主循环
        ros::Time last_query_time = ros::Time::now();
        
        while (ros::ok()) {
            // 处理接收到的数据
            processReceivedData();
            
            // 定期发送查询
            ros::Time now = ros::Time::now();
            if ((now - last_query_time).toSec() >= 1.0 / query_frequency_) {
                for (int i = 1; i <= 4; i++) {
                    if (!waiting_response_[i]) {
                        sendSpeedQuery(i);
                    }
                }
                last_query_time = now;
            }
            
            // 检查超时
            checkTimeouts();
            
            // 发布状态信息
            static int status_counter = 0;
            if (++status_counter >= 10) {  // 每秒发布一次状态
                publishStatus();
                status_counter = 0;
            }
            
            ros::spinOnce();
            rate.sleep();
        }
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "speed_query_node");
    
    SpeedQueryNode node;
    node.run();
    
    return 0;
} 