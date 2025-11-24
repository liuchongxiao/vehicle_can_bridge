import serial
import time

print("CAN发送程序 - 发送标准帧到CAN ID=2")

# 串口号请根据实际情况修改
ser = serial.Serial("/dev/ttyUSB0", 2000000, timeout=1)
print(f"已连接到串口: {ser.portstr}")

def calculate_checksum(data):
    """计算校验和"""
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
ser.write(bytes(set_can_baudrate))
print("CAN配置命令已发送")
time.sleep(0.5)

# 发送标准帧，CAN ID=2，数据=0x12 0x34 0x56
can_id =6
data = [0x12, 0x34, 0x56]
dlc = len(data)
frame = [
    0xAA,
    0xC0 | dlc,        # 0xC0=标准帧数据帧，低4位为数据长度
    can_id & 0xFF,     # ID低字节
    (can_id >> 8) & 0xFF,  # ID高字节
] + data + [0x55]      # 数据 + 结束符

print("开始循环发送CAN消息...")
print("按 Ctrl+C 停止发送")
print("=" * 50)

try:
    count = 0
    while True:
        ser.write(bytes(frame))
        count += 1
        print(f"第{count}次发送: CAN ID={can_id}, 数据={[hex(b) for b in data]}")
        time.sleep(0.1)  # 每秒发送一次
        
except KeyboardInterrupt:
    print(f"\n🛑 用户中断，总共发送了 {count} 次")
    
ser.close()
print("串口已关闭")
