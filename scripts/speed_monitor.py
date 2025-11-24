#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
from can_msgs.msg import Frame
from vehicle_can_bridge.msg import WheelSpeeds
import math

class SpeedMonitor:
    """监听CAN消息并计算车辆线速度"""
    
    def __init__(self):
        rospy.init_node('speed_monitor', anonymous=True)
        
        # 从参数服务器获取车辆参数
        self.wheel_diameter = rospy.get_param('~wheel_diameter', 0.225)  # 轮径 (m)
        self.motor_pole_pairs = rospy.get_param('~motor_pole_pairs', 15)  # 磁极对数
        self.query_rate = rospy.get_param('~query_rate', 2.0)  # 查询频率 (Hz)
        self.update_rate = rospy.get_param('~update_rate', 5.0)  # 显示更新频率 (Hz)
        
        # 发布器 - 发布车轮线速度
        self.speed_pub = rospy.Publisher('/vehicle/wheel_speeds', WheelSpeeds, queue_size=10)
        # 发布器 - 发送CAN查询指令
        self.can_tx_pub = rospy.Publisher('/can_tx', Frame, queue_size=10)
        
        # 订阅器 - 订阅CAN接收消息
        self.can_rx_sub = rospy.Subscriber('/can_rx', Frame, self.can_rx_callback)
        
        # 存储四个轮子的ERPM
        self.wheel_erpm = {1: 0, 2: 0, 3: 0, 4: 0}
        self.last_update = {1: rospy.Time.now(), 2: rospy.Time.now(), 
                           3: rospy.Time.now(), 4: rospy.Time.now()}
        
        # 定时查询速度
        self.query_timer = rospy.Timer(rospy.Duration(1.0 / self.query_rate), self.query_speeds)
        
        # 定时发布显示
        self.display_timer = rospy.Timer(rospy.Duration(1.0 / self.update_rate), self.publish_speeds)
        
        rospy.loginfo(f"速度监控节点已启动 - 查询频率: {self.query_rate}Hz, 话题: /vehicle/wheel_speeds")
        
    def erpm_to_linear_speed(self, erpm):
        """
        将ERPM转换为线速度 (m/s)
        
        公式: 线速度 = ERPM × π × 轮径 / (磁极对数 × 60)
        """
        if erpm == 0:
            return 0.0
        
        rpm = erpm / self.motor_pole_pairs
        # 线速度 = 转速(rpm) × 周长(m) / 60秒
        linear_speed = rpm * math.pi * self.wheel_diameter / 60.0
        return linear_speed
    
    def query_speeds(self, event):
        """定时查询所有电机速度"""
        for motor_id in range(1, 5):
            # 创建CAN查询帧
            query_frame = Frame()
            query_frame.id = motor_id
            query_frame.dlc = 2
            query_frame.data = [0x0F, 0x01, 0, 0, 0, 0, 0, 0]  # 速度查询指令
            
            # 发布查询指令
            self.can_tx_pub.publish(query_frame)
            
            # 短暂延迟，避免CAN总线拥堵
            rospy.sleep(0.01)
    
    def can_rx_callback(self, msg):
        """处理接收到的CAN消息"""
        # 检查是否是驱动器速度响应 (ID 1-4)
        if msg.id >= 1 and msg.id <= 4:
            # 检查是否是速度查询响应
            # 格式: [0x0F, 0x01, ERPM[3], ERPM[2], ERPM[1], ERPM[0]]
            if len(msg.data) >= 6 and msg.data[0] == 0x0F and msg.data[1] == 0x01:
                # 解析ERPM (4字节，大端序)
                erpm = (msg.data[2] << 24) | (msg.data[3] << 16) | \
                       (msg.data[4] << 8) | msg.data[5]
                
                # 处理负数（补码）
                if erpm & 0x80000000:
                    erpm = erpm - 0x100000000
                
                # 更新存储的ERPM
                self.wheel_erpm[msg.id] = erpm
                self.last_update[msg.id] = rospy.Time.now()
    
    def publish_speeds(self, event):
        """定时发布速度信息"""
        # 创建消息
        speed_msg = WheelSpeeds()
        
        # 填充各个电机速度（按CAN ID顺序）
        speed_msg.motor1_speed = self.erpm_to_linear_speed(self.wheel_erpm[1])
        speed_msg.motor2_speed = self.erpm_to_linear_speed(self.wheel_erpm[2])
        speed_msg.motor3_speed = self.erpm_to_linear_speed(self.wheel_erpm[3])
        speed_msg.motor4_speed = self.erpm_to_linear_speed(self.wheel_erpm[4])
        
        # 发布消息
        self.speed_pub.publish(speed_msg)
    
    def run(self):
        """运行节点"""
        rospy.spin()

def main():
    try:
        monitor = SpeedMonitor()
        monitor.run()
    except rospy.ROSInterruptException:
        pass

if __name__ == '__main__':
    main()

