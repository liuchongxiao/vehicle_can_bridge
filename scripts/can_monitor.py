#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
CAN消息监控脚本
用于监控和调试CAN消息传输
"""

import rospy
import struct
from can_msgs.msg import Frame
from geometry_msgs.msg import Twist

class CANMonitor:
    def __init__(self):
        """初始化CAN监控节点"""
        rospy.init_node('can_monitor', anonymous=True)
        
        # 订阅CAN消息
        self.can_sub = rospy.Subscriber('/sent_messages', Frame, self.can_callback)
        self.cmd_vel_sub = rospy.Subscriber('/cmd_vel', Twist, self.cmd_vel_callback)
        
        # 统计信息
        self.can_msg_count = 0
        self.cmd_vel_count = 0
        
        rospy.loginfo("CAN Monitor started")
        
    def can_callback(self, msg):
        """CAN消息回调"""
        self.can_msg_count += 1
        
        # 解析CAN消息
        if msg.id == 5 and msg.dlc == 8:  # 车辆控制消息
            try:
                # 解包数据：[舵机角度(1字节), 电机控制(2字节), 保留(5字节)]
                data = bytes(msg.data)
                steering = data[0]  # 舵机角度 (0-180)
                motor = struct.unpack('<h', data[1:3])[0]  # 电机控制 (int16)
                
                rospy.loginfo(f"CAN ID={msg.id}: Steering={steering}°, Motor={motor}, Count={self.can_msg_count}")
                
            except (struct.error, IndexError) as e:
                rospy.logwarn(f"Failed to unpack CAN data: {e}")
                rospy.logwarn(f"Raw data: {msg.data}")
        else:
            rospy.loginfo(f"CAN ID={msg.id}, DLC={msg.dlc}, Data={msg.data}")
    
    def cmd_vel_callback(self, msg):
        """cmd_vel消息回调"""
        self.cmd_vel_count += 1
        
        rospy.loginfo(f"cmd_vel: linear.x={msg.linear.x:.3f}, angular.z={msg.angular.z:.3f}, Count={self.cmd_vel_count}")

def main():
    """主函数"""
    try:
        monitor = CANMonitor()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass

if __name__ == '__main__':
    main() 