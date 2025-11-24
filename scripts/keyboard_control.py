#!/usr/bin/env python3

import rospy
import sys, select, termios, tty
from geometry_msgs.msg import Twist

msg = """
控制车辆移动 (20Hz固定频率):
---------------------------
移动控制:
   q    w    e
        s
   a         d
        x

速度调节:
   i/k : 增加/减少线速度
   o/l : 增加/减少角速度

按键说明:
w/x : 前进/后退
a/d : 左转/右转 (边前进边转)
q/e : 左转/右转 (原地旋转)
s   : 停止
i/k : 线速度 +0.1/-0.1 m/s
o/l : 角速度 +0.1/-0.1 rad/s
CTRL-C 退出

提示: 持续以20Hz频率发送，控制更平滑稳定
"""

def getKey(settings):
    """非阻塞获取按键"""
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], 0.01)  # 10ms超时，提高按键检测灵敏度
    if rlist:
        key = sys.stdin.read(1)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        return key
    else:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        return ''

def vels(speed, turn):
    return "当前设置:\t线速度 %.2f m/s\t角速度 %.2f rad/s" % (speed, turn)

if __name__=="__main__":
    settings = termios.tcgetattr(sys.stdin)
    
    rospy.init_node('keyboard_control')
    pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
    
    # 从参数服务器读取配置
    publish_frequency = float(rospy.get_param("~publish_frequency", 50))  # 发布频率
    speed = float(rospy.get_param("~speed", 0.0))  # 默认速度改为0
    turn = float(rospy.get_param("~turn", 0.0))    # 默认角速度改为0
    
    # 速度调节步长
    speed_step = float(rospy.get_param("~speed_step", 0.1))  # 线速度调节步长 m/s
    turn_step = float(rospy.get_param("~turn_step", 0.1))    # 角速度调节步长 rad/s
    
    # 速度限制
    max_speed = float(rospy.get_param("~max_speed", 0.8))    # 最大线速度 m/s
    max_turn = float(rospy.get_param("~max_turn", 2.0))      # 最大角速度 rad/s
    
    # 创建定时器（可配置频率）
    rate = rospy.Rate(publish_frequency)
    
    rospy.loginfo(f"键盘控制启动: 发布频率={publish_frequency}Hz, 最大速度={max_speed}m/s")
    
    # 当前速度状态（保持上一次的指令）
    x = 0.0
    th = 0.0
    
    try:
        print(msg)
        print(vels(speed, turn))
        print("\n开始以30Hz频率发送控制指令...")
        
        while not rospy.is_shutdown():
            # 非阻塞检查按键
            key = getKey(settings)
            
            # 根据按键更新速度状态
            if key:
                # 方向控制
                if key in ['w', 'W']:
                    x = speed
                    th = 0
                    print("前进: 线速度=%.2f m/s" % x)
                elif key in ['s', 'S']:
                    x = 0
                    th = 0
                    print("停止")
                elif key in ['a', 'A']:
                    x = speed
                    th = turn
                    print("左转: 线速度=%.2f m/s, 角速度=%.2f rad/s" % (x, th))
                elif key in ['d', 'D']:
                    x = speed
                    th = -turn
                    print("右转: 线速度=%.2f m/s, 角速度=%.2f rad/s" % (x, th))
                elif key in ['q', 'Q']:
                    x = 0
                    th = turn
                    print("原地左转: 角速度=%.2f rad/s" % th)
                elif key in ['e', 'E']:
                    x = 0
                    th = -turn
                    print("原地右转: 角速度=%.2f rad/s" % th)
                elif key in ['x', 'X']:
                    x = -speed
                    th = 0
                    print("后退: 线速度=%.2f m/s" % x)
                
                # 速度调节
                elif key in ['i', 'I']:
                    speed = min(speed + speed_step, max_speed)
                    print("\r当前速度设置: 线速度=%.2f m/s, 角速度=%.2f rad/s            " % (speed, turn), end='', flush=True)
                elif key in ['k', 'K']:
                    speed = max(speed - speed_step, 0.0)
                    print("\r当前速度设置: 线速度=%.2f m/s, 角速度=%.2f rad/s            " % (speed, turn), end='', flush=True)
                elif key in ['o', 'O']:
                    turn = min(turn + turn_step, max_turn)
                    print("\r当前速度设置: 线速度=%.2f m/s, 角速度=%.2f rad/s            " % (speed, turn), end='', flush=True)
                elif key in ['l', 'L']:
                    turn = max(turn - turn_step, 0.0)
                    print("\r当前速度设置: 线速度=%.2f m/s, 角速度=%.2f rad/s            " % (speed, turn), end='', flush=True)
                
                # 退出
                elif key == '\x03':
                    print("\n收到退出信号，停止车辆...")
                    break

            # 构建并发布Twist消息（无论是否有按键，都以10Hz频率发送）
            twist = Twist()
            twist.linear.x = float(x)
            twist.linear.y = 0.0
            twist.linear.z = 0.0
            twist.angular.x = 0.0
            twist.angular.y = 0.0
            twist.angular.z = float(th)
            pub.publish(twist)
            
            # 保持10Hz频率
            rate.sleep()

    except Exception as e:
        print("\n发生错误: %s" % e)

    finally:
        # 发送停止指令
        print("\n发送停止指令...")
        twist = Twist()
        twist.linear.x = 0.0
        twist.linear.y = 0.0
        twist.linear.z = 0.0
        twist.angular.x = 0.0
        twist.angular.y = 0.0
        twist.angular.z = 0.0
        pub.publish(twist)
        
        # 恢复终端设置
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        print("键盘控制已退出") 