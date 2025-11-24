#!/usr/bin/env python3
"""
简单的cmd_vel测试发布器
以10Hz频率发布速度指令
"""

import rospy
from geometry_msgs.msg import Twist

if __name__ == "__main__":
    rospy.init_node('test_cmd_vel_publisher')
    pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
    rate = rospy.Rate(10)  # 10Hz
    
    # 设置速度值
    linear_x = rospy.get_param("~linear_x", 0.5)   # 默认0.5 m/s
    angular_z = rospy.get_param("~angular_z", 0.0)  # 默认0 rad/s
    
    twist = Twist()
    twist.linear.x = linear_x
    twist.angular.z = angular_z
    
    rospy.loginfo("开始以10Hz频率发布cmd_vel")
    rospy.loginfo("线速度: %.2f m/s, 角速度: %.2f rad/s", linear_x, angular_z)
    rospy.loginfo("按Ctrl+C停止")
    
    try:
        while not rospy.is_shutdown():
            pub.publish(twist)
            rate.sleep()
    except rospy.ROSInterruptException:
        # 发送停止指令
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        pub.publish(twist)
        rospy.loginfo("已停止")

