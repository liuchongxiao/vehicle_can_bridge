#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
测试速度显示脚本
订阅 /vehicle/wheel_speeds 话题并以清晰格式显示
"""

import rospy
from vehicle_can_bridge.msg import WheelSpeeds

def speed_callback(msg):
    """处理速度消息"""
    print("\n" + "="*50)
    print("车辆速度反馈:")
    print("="*50)
    print(f"CAN ID 1: {msg.motor1_speed:+.3f} m/s ({msg.motor1_speed*3.6:+.2f} km/h)")
    print(f"CAN ID 2: {msg.motor2_speed:+.3f} m/s ({msg.motor2_speed*3.6:+.2f} km/h)")
    print(f"CAN ID 3: {msg.motor3_speed:+.3f} m/s ({msg.motor3_speed*3.6:+.2f} km/h)")
    print(f"CAN ID 4: {msg.motor4_speed:+.3f} m/s ({msg.motor4_speed*3.6:+.2f} km/h)")
    
    # 计算平均速度
    avg_speed = (msg.motor1_speed + msg.motor2_speed + 
                 msg.motor3_speed + msg.motor4_speed) / 4.0
    print("-"*50)
    print(f"平均速度: {avg_speed:+.3f} m/s ({avg_speed*3.6:+.2f} km/h)")
    print("="*50)

def main():
    rospy.init_node('speed_display_test', anonymous=True)
    
    print("\n" + "*"*50)
    print("速度显示测试节点已启动")
    print("订阅话题: /vehicle/wheel_speeds")
    print("消息类型: vehicle_can_bridge/WheelSpeeds")
    print("*"*50 + "\n")
    
    rospy.Subscriber('/vehicle/wheel_speeds', WheelSpeeds, speed_callback)
    
    try:
        rospy.spin()
    except KeyboardInterrupt:
        print("\n测试节点已停止")

if __name__ == '__main__':
    main()

