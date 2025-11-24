#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import time
from std_msgs.msg import UInt8, String

class DirectQueryTester:
    def __init__(self):
        rospy.init_node('direct_query_tester', anonymous=True)
        
        # 发布器
        self.query_pub = rospy.Publisher('/vehicle/speed_query', UInt8, queue_size=10)
        
        # 订阅器
        self.response_sub = rospy.Subscriber('/vehicle/speed_response', String, self.response_callback)
        
        rospy.loginfo("直接查询测试节点已启动")
        
    def response_callback(self, msg):
        """处理速度响应"""
        rospy.loginfo(f"收到速度响应: {msg.data}")
    
    def test_single_drive(self, drive_id):
        """测试查询单个驱动器"""
        rospy.loginfo(f"测试查询驱动器 {drive_id}")
        self.query_pub.publish(drive_id)
        time.sleep(1)  # 等待响应
    
    def test_all_drives(self):
        """测试查询所有驱动器"""
        rospy.loginfo("测试查询所有驱动器")
        self.query_pub.publish(0xFF)
        time.sleep(2)  # 等待所有响应
    
    def run_tests(self):
        """运行测试"""
        rospy.loginfo("开始直接查询测试...")
        
        # 等待系统启动
        time.sleep(2)
        
        # 测试查询单个驱动器
        for drive_id in range(1, 5):
            self.test_single_drive(drive_id)
            time.sleep(0.5)
        
        # 测试查询所有驱动器
        self.test_all_drives()
        
        rospy.loginfo("直接查询测试完成")

def main():
    try:
        tester = DirectQueryTester()
        tester.run_tests()
    except rospy.ROSInterruptException:
        pass

if __name__ == '__main__':
    main() 