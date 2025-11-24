import serial
import string
import binascii
import time
import datetime

strFrameType = ""
strFrameFormat = ""
len2 = 0
id = 0
target_can_id = 1  # 目标CAN ID
print("CAN消息接收程序 - 修复版本")
print("使用与can_debug.py相同的配置参数")

ser = serial.Serial("/dev/ttyUSB2", 2000000, timeout=1)
print(f"已连接到串口: {ser.portstr}")

# 清空缓冲区
ser.reset_input_buffer()
ser.reset_output_buffer()

def calculate_checksum(data):
    """计算校验和"""
    checksum = sum(data[2:])
    return checksum & 0xff

# 使用与can_debug.py相同的配置
set_can_baudrate = [
    0xAA,     # 0  包头
    0x55,     # 1  包头
    0x12,     # 2  类型：使用可变长度协议 (关键修改！)
    0x03,     # 3  CAN波特率：500kbps
    0x01,     # 4  帧类型：标准帧
    0x00,     # 5  过滤器ID1 - 接收所有消息 (关键修改！)
    0x00,     # 6  过滤器ID2 
    0x00,     # 7  过滤器ID3
    0x00,     # 8  过滤器ID4
    0x00,     # 9  掩码ID1 - 接收所有消息 (关键修改！)
    0x00,     # 10 掩码ID2
    0x00,     # 11 掩码ID3
    0x00,     # 12 掩码ID4
    0x00,     # 13 CAN模式：正常模式
    0x00,     # 14 自动重传：启用
    0x00,     # 15 保留
    0x00,     # 16 保留
    0x00,     # 17 保留
    0x00,     # 18 保留
]

# 计算校验和
checksum = calculate_checksum(set_can_baudrate)
set_can_baudrate.append(checksum)

# 发送配置命令
ser.write(bytes(set_can_baudrate))
print("CAN配置命令已发送 - 使用可变长度协议，接收所有消息")
print(f"配置命令: {' '.join([f'{b:02x}' for b in set_can_baudrate])}")

# 等待配置生效
time.sleep(0.5)

# 读取配置响应
response = ser.read(100)
if response:
    print(f"设备响应: {' '.join([f'{b:02x}' for b in response])}")
else:
    print("未收到设备响应")

print("\n开始监听CAN消息...")
print("=" * 80)

message_count = 0
buffer = bytearray()

while True:
    try:
        # 使用与can_debug.py相同的数据读取方式
        if ser.in_waiting > 0:
            new_data = ser.read(ser.in_waiting)
            buffer.extend(new_data)
            
            # 处理缓冲区数据
            while len(buffer) > 0:
                # 寻找帧头
                if buffer[0] != 0xAA:
                    buffer.pop(0)
                    continue
                
                if len(buffer) < 2:
                    break
                    
                control_byte = buffer[1]
                
                # 确定帧长度
                if (control_byte & 0xC0) == 0xC0:  # CAN数据帧
                    data_length = control_byte & 0x0F
                    if (control_byte & 0x20):  # 扩展帧
                        frame_length = 7 + data_length
                    else:  # 标准帧
                        frame_length = 5 + data_length
                elif control_byte == 0x55:  # 设备状态
                    frame_length = 20
                else:
                    # 假设最小长度为5
                    frame_length = 5
                
                if len(buffer) < frame_length:
                    break
                
                # 提取帧
                frame_data = buffer[:frame_length]
                buffer = buffer[frame_length:]
                
                # 解析CAN帧
                if (frame_data[0] == 0xAA) and (frame_data[1] & 0xC0 == 0xC0):
                    data_len = frame_data[1] & 0x0F
                    frame_type = "Remote Frame" if (frame_data[1] & 0x10) else "Data Frame"
                    id_type = "Extended Frame" if (frame_data[1] & 0x20) else "Standard Frame"
                    
                    if id_type == "Standard Frame":
                        expected_length = 5 + data_len
                    else:
                        expected_length = 7 + data_len
                    
                    if len(frame_data) >= expected_length:
                        if id_type == "Standard Frame":
                            can_id = (frame_data[3] << 8) | frame_data[2]
                            can_data = frame_data[4:4+data_len] if data_len > 0 else []
                            end_marker = frame_data[4+data_len] if len(frame_data) > 4+data_len else None
                        else:
                            can_id = (frame_data[5] << 24) | (frame_data[4] << 16) | (frame_data[3] << 8) | frame_data[2]
                            can_data = frame_data[6:6+data_len] if data_len > 0 else []
                            end_marker = frame_data[6+data_len] if len(frame_data) > 6+data_len else None
                        
                        if end_marker == 0x55:  # 检查结束标记
                            message_count += 1
                            current_time = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
                            
                            # 显示所有接收到的消息，但高亮目标ID
                            if can_id == target_can_id:
                                print(f"[{current_time}] 🎯 目标CAN ID {target_can_id} (消息#{message_count}):")
                                print(f"  📨 CAN ID: 0x{can_id:04X} ({can_id})")
                                print(f"  📊 数据长度: {data_len} 字节")
                                if can_data:
                                    hex_data = ' '.join([f'0x{b:02X}' for b in can_data])
                                    print(f"  📦 数据: {hex_data}")
                                else:
                                    print(f"  📦 数据: (无数据)")
                                print(f"  🏷️  帧类型: {id_type}")
                                print(f"  📋 帧格式: {frame_type}")
                                raw_hex = ' '.join([f'{b:02x}' for b in frame_data])
                                print(f"  🔍 原始数据: {raw_hex}")
                                print("=" * 80)
                            else:
                                # 显示其他ID的消息（用于调试）
                                if message_count <= 10:  # 只显示前10条其他消息
                                    print(f"[{current_time}] CAN ID 0x{can_id:04X} (数据: {' '.join([f'0x{b:02X}' for b in can_data]) if can_data else '无数据'})")
                                elif message_count == 11:
                                    print("...")
                                    print(f"(继续监听，只显示目标ID {target_can_id}的消息)")
                                    print("=" * 80)
                        else:
                            print(f"数据包结束符错误: 期望0x55, 实际0x{end_marker:02x}")
                            raw_hex = ' '.join([f'{b:02x}' for b in frame_data])
                            print(f"原始数据: {raw_hex}")
        else:
            time.sleep(0.01)
            
    except KeyboardInterrupt:
        print(f"\n🛑 程序被用户中断")
        print(f"📊 总共接收到 {message_count} 条消息")
        break
        
    except Exception as e:
        print(f"读取错误: {e}")
        time.sleep(0.1)

# 关闭串口
ser.close()
print("✅ 串口已关闭") 