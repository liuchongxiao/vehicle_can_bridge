#!/usr/bin/env python3
"""
ROS控制测试脚本
模拟ROS发送cmd_vel消息到CAN总线，测试STM32的自动模式控制
"""

import rospy
import serial
import time
import struct

class ROSControlTester:
    def __init__(self, port="/dev/ttyUSB0", baudrate=2000000):
        self.ser = serial.Serial(port, baudrate, timeout=1)
        print(f"已连接到串口: {self.ser.portstr}")
        self.setup_can()
        
    def setup_can(self):
        """配置CAN总线"""
        def calculate_checksum(data):
            checksum = sum(data[2:])
            return checksum & 0xff
        
        # 配置命令：标准帧、可变长度协议、接收所有ID
        set_can_baudrate = [
            0xAA, 0x55, 0x12, 0x03, 0x01,  # 0x01=标准帧
            0x00, 0x00, 0x00, 0x00,        # 过滤器
            0x00, 0x00, 0x00, 0x00,        # 掩码
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00
        ]
        checksum = calculate_checksum(set_can_baudrate)
        set_can_baudrate.append(checksum)
        self.ser.write(bytes(set_can_baudrate))
        print("CAN配置命令已发送")
        time.sleep(0.5)
        
    def send_motor_command(self, erpm):
        """发送电机控制指令"""
        can_id = 2  # ROS控制CAN ID
        command_type = 0x02  # 速度控制指令码
        
        # 构建数据包
        data = [command_type]  # 指令码
        data.extend(struct.pack('>i', erpm))  # 4字节ERPM，大端序
        data.extend([0x00, 0x00, 0x00])  # 保留字节
        
        # 构建CAN帧
        frame = [
            0xAA,
            0xC0 | len(data),        # 0xC0=标准帧数据帧，低4位为数据长度
            can_id & 0xFF,           # ID低字节
            (can_id >> 8) & 0xFF,    # ID高字节
        ] + data + [0x55]           # 数据 + 结束符
        
        self.ser.write(bytes(frame))
        print(f"发送电机指令: ERPM={erpm}")
        
    def send_servo_command(self, angle):
        """发送舵机控制指令"""
        can_id = 2  # ROS控制CAN ID
        command_type = 0x03  # 舵机控制指令码
        
        # 将角度转换为PWM值
        servo_pwm = int(angle * 10)  # 角度 * 10 = PWM值
        
        # 构建数据包
        data = [command_type]  # 指令码
        data.extend(struct.pack('>h', servo_pwm))  # 2字节PWM，大端序
        data.extend([0x00, 0x00, 0x00, 0x00, 0x00])  # 保留字节
        
        # 构建CAN帧
        frame = [
            0xAA,
            0xC0 | len(data),        # 0xC0=标准帧数据帧，低4位为数据长度
            can_id & 0xFF,           # ID低字节
            (can_id >> 8) & 0xFF,    # ID高字节
        ] + data + [0x55]           # 数据 + 结束符
        
        self.ser.write(bytes(frame))
        print(f"发送舵机指令: 角度={angle}°, PWM={servo_pwm}")
        
    def test_forward(self):
        """测试前进"""
        print("\n=== 测试前进 ===")
        self.send_motor_command(200)  # 正向ERPM
        self.send_servo_command(90)   # 舵机中位
        time.sleep(2)
        
    def test_backward(self):
        """测试后退"""
        print("\n=== 测试后退 ===")
        self.send_motor_command(-200)  # 负向ERPM
        self.send_servo_command(90)    # 舵机中位
        time.sleep(2)
        
    def test_turn_left(self):
        """测试左转"""
        print("\n=== 测试左转 ===")
        self.send_motor_command(100)   # 低速
        self.send_servo_command(60)    # 左转角度
        time.sleep(2)
        
    def test_turn_right(self):
        """测试右转"""
        print("\n=== 测试右转 ===")
        self.send_motor_command(100)   # 低速
        self.send_servo_command(120)   # 右转角度
        time.sleep(2)
        
    def test_stop(self):
        """测试停止"""
        print("\n=== 测试停止 ===")
        self.send_motor_command(0)     # 停止
        self.send_servo_command(90)    # 舵机中位
        time.sleep(1)
        
    def run_test_sequence(self):
        """运行完整测试序列"""
        print("开始ROS控制测试序列...")
        print("请确保STM32处于自动模式（遥控器通道8 > 1500）")
        
        try:
            while True:
                print("\n选择测试项目:")
                print("1. 前进")
                print("2. 后退") 
                print("3. 左转")
                print("4. 右转")
                print("5. 停止")
                print("6. 完整测试序列")
                print("0. 退出")
                
                choice = input("请输入选择 (0-6): ").strip()
                
                if choice == '0':
                    break
                elif choice == '1':
                    self.test_forward()
                elif choice == '2':
                    self.test_backward()
                elif choice == '3':
                    self.test_turn_left()
                elif choice == '4':
                    self.test_turn_right()
                elif choice == '5':
                    self.test_stop()
                elif choice == '6':
                    print("\n运行完整测试序列...")
                    self.test_forward()
                    self.test_stop()
                    self.test_backward()
                    self.test_stop()
                    self.test_turn_left()
                    self.test_stop()
                    self.test_turn_right()
                    self.test_stop()
                    print("完整测试序列完成!")
                else:
                    print("无效选择，请重新输入")
                    
        except KeyboardInterrupt:
            print("\n测试被用户中断")
        finally:
            self.test_stop()  # 确保停止
            self.ser.close()
            print("串口已关闭")

if __name__ == "__main__":
    # 创建测试器实例
    tester = ROSControlTester()
    
    # 运行测试
    tester.run_test_sequence() 