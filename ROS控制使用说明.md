# ROS控制系统使用说明

## 系统概述

本系统实现了ROS与STM32的通信控制，支持手动/自动模式切换：

- **手动模式**：遥控器控制（PPM信号）
- **自动模式**：ROS控制（cmd_vel话题）

## 系统架构

```
ROS节点 (cmd_vel_to_can_node)
    ↓ 订阅 /cmd_vel
    ↓ 转换为CAN消息
    ↓ 发布到 /can_tx
CAN桥接节点 (can_bridge_node)
    ↓ 订阅 /can_tx
    ↓ 发送到串口
    ↓ 接收串口数据
    ↓ 发布到 /can_rx
STM32 (CAN接收)
    ↓ 解析ROS消息
    ↓ 控制电机和舵机
```

## 硬件连接

### CAN总线连接
- **CAN1**: PA11(RX), PA12(TX) - 连接电机驱动器
- **CAN2**: PB12(RX), PB13(TX) - 连接ROS控制节点
- **终端电阻**: 总线两端各加120Ω

### 遥控器连接
- **PPM信号**: FS-iA6B接收机 → STM32 PA6 (TIM3_CH1)
- **通道映射**:
  - 通道1: 舵机控制
  - 通道3: 电机控制
  - 通道5: 安全开关
  - 通道8: 手动/自动模式切换

## 软件配置

### 1. ROS节点配置

#### 启动ROS节点
```bash
# 启动完整的控制系统（推荐）
roslaunch vehicle_can_bridge complete_control.launch

# 或者只启动基本功能
roslaunch vehicle_can_bridge auto_control.launch
```

#### 参数配置
```yaml
# 车辆物理参数
wheel_base: 0.3        # 轮距 (m)
wheel_radius: 0.05     # 轮子半径 (m)
max_linear_speed: 2.0  # 最大线速度 (m/s)
max_angular_speed: 1.0 # 最大角速度 (rad/s)

# 控制参数
linear_scale: 1.0      # 线速度缩放因子
angular_scale: 1.0     # 角速度缩放因子

# CAN通信参数
can_id: 2              # 发送的CAN ID
motor_can_id: 1        # 电机CAN ID
servo_can_id: 2        # 舵机CAN ID
```

### 2. STM32配置

#### 控制模式切换
- **手动模式**: 遥控器通道8 < 1500
- **自动模式**: 遥控器通道8 > 1500

#### 安全开关
- **系统激活**: 遥控器通道5 > 1500
- **安全模式**: 遥控器通道5 < 1500

## 通信协议

### ROS到STM32的消息格式

#### 电机控制消息 (CAN ID=2)
```
数据格式: [0x02] [ERPM_4字节] [保留字节]
- 0x02: 速度控制指令码
- ERPM: 4字节大端序，电机转速
- 保留字节: 3字节，填充0
```

#### 舵机控制消息 (CAN ID=2)
```
数据格式: [0x03] [PWM_2字节] [保留字节]
- 0x03: 舵机控制指令码
- PWM: 2字节大端序，舵机PWM值
- 保留字节: 5字节，填充0
```

### 转换关系

#### 线速度 → 电机ERPM
```
ERPM = 线速度 * 60 / (2 * PI * 轮子半径)
```

#### 角速度 → 舵机角度
```
舵机角度 = 90° + 角速度 * 30°/rad
PWM值 = 舵机角度 * 10
```

## 使用方法

### 1. 启动系统

1. **启动STM32**：烧录程序到STM32F407ZGT6
2. **启动ROS节点**：
   ```bash
   roslaunch vehicle_can_bridge auto_control.launch
   ```
3. **连接遥控器**：确保PPM信号正常

### 2. 模式切换

1. **手动模式**：
   - 遥控器通道8 < 1500
   - 使用遥控器控制电机和舵机

2. **自动模式**：
   - 遥控器通道8 > 1500
   - ROS通过cmd_vel话题控制

### 3. 发送控制指令

#### 通过ROS话题
```bash
# 发送前进指令
rostopic pub /cmd_vel geometry_msgs/Twist "linear:
  x: 1.0
  y: 0.0
  z: 0.0
angular:
  x: 0.0
  y: 0.0
  z: 0.0"

# 发送左转指令
rostopic pub /cmd_vel geometry_msgs/Twist "linear:
  x: 0.5
  y: 0.0
  z: 0.0
angular:
  x: 0.0
  y: 0.0
  z: 0.5"
```

#### 通过测试脚本
```bash
# 运行测试脚本
python3 vehicle_can_bridge/scripts/test_ros_control.py
```

### 4. 监控状态

#### 查看控制模式
```bash
# 订阅控制模式话题
rostopic echo /control_mode
```

#### 查看CAN消息
```bash
# 监听CAN总线消息
python3 vehicle_can_bridge/scripts/receive_fixed.py
```

## 安全机制

### 1. 掉线保护
- **遥控器掉线**: 自动刹车，停止所有控制
- **ROS消息超时**: 500ms无消息自动切换到手动模式

### 2. 安全开关
- **通道5关闭**: 完全安全模式，停止所有控制
- **通道5打开**: 系统激活，允许控制

### 3. 模式切换
- **自动→手动**: ROS消息超时或手动切换
- **手动→自动**: 收到ROS消息且通道8>1500

## 调试方法

### 1. 串口调试
STM32通过UART1输出调试信息：
```
MODE SWITCH: AUTO (ROS Control)
ROS Motor Cmd: ERPM=200
ROS Servo Cmd: PWM=900
```

### 2. CAN总线监控
使用CAN分析仪或脚本监控CAN消息：
```bash
python3 vehicle_can_bridge/scripts/receive_fixed.py
```

### 3. ROS话题监控
```bash
# 监控cmd_vel话题
rostopic echo /cmd_vel

# 监控控制模式
rostopic echo /control_mode
```

## 故障排除

### 1. 电机不响应
- 检查CAN总线连接
- 确认电机驱动器使能
- 验证CAN ID配置

### 2. 舵机不响应
- 检查舵机电源
- 验证PWM信号连接
- 确认舵机角度范围

### 3. 模式切换失败
- 检查遥控器通道8设置
- 确认PPM信号正常
- 验证ROS消息格式

### 4. ROS消息丢失
- 检查CAN总线负载
- 确认波特率设置
- 验证消息格式

## 性能参数

### 通信性能
- **CAN波特率**: 500kbps
- **消息频率**: 10Hz (电机), 20Hz (舵机)
- **超时时间**: 500ms (ROS消息)

### 控制精度
- **电机控制**: ±500 ERPM
- **舵机控制**: 0-180度
- **响应时间**: <100ms

### 安全参数
- **掉线检测**: 500ms
- **安全开关**: 通道5阈值1500
- **模式切换**: 通道8阈值1500

## 扩展功能

### 1. 多电机支持
可以扩展为双电机差速转向：
```c
// 左电机控制
g_ros_left_erpm = linear_x - angular_z * wheel_base / 2;
// 右电机控制  
g_ros_right_erpm = linear_x + angular_z * wheel_base / 2;
```

### 2. 传感器反馈
可以添加编码器反馈：
```c
// 读取编码器数据
int32_t encoder_count = read_encoder();
// 计算实际速度
float actual_speed = encoder_count * encoder_scale;
```

### 3. 路径规划
可以集成ROS导航功能：
```bash
# 启动导航节点
roslaunch navigation_launch navigation.launch
```

---

**注意事项**：
1. 首次使用前请仔细检查硬件连接
2. 确保遥控器安全开关正常工作
3. 测试时请在小范围内进行
4. 定期检查CAN总线连接状态 