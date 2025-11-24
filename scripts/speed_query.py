#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import struct
from std_msgs.msg import UInt8, String

class SpeedQueryNode:
    def __init__(self):
        rospy.init_node('speed_query_node', anonymous=True)
        
        # 发布器 - 发送速度查询指令
        self.query_pub = rospy.Publisher('/vehicle/speed_query', UInt8, queue_size=10)
        
        # 订阅器 - 接收速度响应
        self.response_sub = rospy.Subscriber('/vehicle/speed_response', String, self.speed_response_callback)
        
        # 从参数服务器获取查询频率
        self.query_frequency = rospy.get_param('~query_frequency', 1.0)  # 默认1Hz
        self.query_rate = rospy.Rate(self.query_frequency)
        
        # 是否启用自动查询
        self.auto_query = rospy.get_param('~auto_query', True)
        
        rospy.loginfo(f"速度查询节点已启动 - 频率: {self.query_frequency}Hz, 自动查询: {self.auto_query}")
        
    def query_single_drive(self, drive_id):
        """查询单个驱动器速度"""
        if 1 <= drive_id <= 4:
            rospy.loginfo(f"查询驱动器 {drive_id} 的速度")
            self.query_pub.publish(drive_id)
        else:
            rospy.logwarn(f"无效的驱动器ID: {drive_id}，有效范围: 1-4")
    
    def query_all_drives(self):
        """查询所有驱动器速度"""
        rospy.loginfo("查询所有驱动器的速度")
        self.query_pub.publish(0xFF)  # 0xFF表示查询所有驱动器
    
    def speed_response_callback(self, msg):
        """处理速度响应"""
        rospy.loginfo(f"收到速度响应: {msg.data}")
    
    def run(self):
        """主循环"""
        if self.auto_query:
            rospy.loginfo("启动自动速度查询模式")
            while not rospy.is_shutdown():
                # 查询所有驱动器速度
                self.query_all_drives()
                
                # 等待响应
                self.query_rate.sleep()
        else:
            rospy.loginfo("启动手动速度查询模式 - 等待外部指令")
            rospy.spin()  # 只处理回调，不自动查询

def main():
    try:
        node = SpeedQueryNode()
        node.run()
    except rospy.ROSInterruptException:
        pass

if __name__ == '__main__':
    main() 