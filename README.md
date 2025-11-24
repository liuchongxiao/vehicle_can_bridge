# vehicle_can_bridge

ROS1 车辆 CAN 桥接与控制包：将 ROS `/cmd_vel` 命令转换为 CAN 帧下发到 STM32/驱动器，同时回收 CAN 反馈并提供速度监控、串口桥接和键盘遥控等辅助工具。本 README 汇总项目结构、配置方式与常见用法，便于直接发布到 GitHub。

## 功能特性
- **CmdVel → CAN**：`cmd_vel_to_can_node` 将线/角速度限制、缩放后编码成组合控制帧（ERPM + 舵机角度）。
- **CAN ↔ 串口桥接**：`can_bridge_node` 负责与 USB-CAN/STM32 串口通信，转发 `/can_tx` 与 `/can_rx` 并解析反馈角度、角速度。
- **速度查询与显示**：`speed_query_node`、`speed_monitor.py` 定时查询 1~4 号驱动器 ERPM，发布 `/vehicle/speed_response` 与 `WheelSpeeds.msg`。
- **键盘遥控测试**：`keyboard_control.py` 在 20~50 Hz 固定频率输出 `/cmd_vel`，支持动态调节速度/角速度。
- **集中化参数**：所有车辆、控制与串口参数均放在 [`config/vehicle_params.yaml`](config/vehicle_params.yaml)，修改后无需重新编译。
- **安全退车**：`cmd_vel_to_can_node` 在节点退出时自动发送多次零速指令，防止车辆失控。

## 目录结构
```
vehicle_can_bridge/
├── CMakeLists.txt
├── package.xml
├── README.md               # 当前文件
├── config/
│   ├── README.md           # 车辆参数说明
│   └── vehicle_params.yaml # 车辆/电机/控制参数
├── include/vehicle_can_bridge/
├── launch/
├── msg/WheelSpeeds.msg
├── scripts/                # Python 工具与测试脚本
├── src/                    # C++ 核心节点
└── *.md                    # 深度说明文档（速度话题/角度转换等）
```

## 运行环境与依赖
- Ubuntu 20.04 + ROS Noetic（任意 ROS1 发行版均可，自行调整依赖）
- Catkin 工作空间（示例：`~/catkin_base`）
- 主要依赖：`roscpp`、`rospy`、`geometry_msgs`、`std_msgs`、`can_msgs`、`serial`、`socketcan_interface`

安装依赖示例：
```bash
sudo apt install ros-${ROS_DISTRO}-serial ros-${ROS_DISTRO}-socketcan-interface
rosdep install --from-paths src --ignore-src -r -y
```

## 快速开始
1. 将功能包放入 `catkin_ws/src` 并编译：
   ```bash
   cd ~/catkin_base
   catkin_make
   source devel/setup.bash
   ```
2. 根据车辆实际参数修改 [`config/vehicle_params.yaml`](config/vehicle_params.yaml)。常用字段包括：
   - `wheel_base / wheel_diameter / max_linear_speed / max_angular_speed`
   - `motor_pole_pairs / max_erpm`
   - `linear_scale / angular_scale`
   - 串口端口、键盘控制频率等（见 `config/README.md`）
3. 连接 USB-CAN/STM32 串口（默认 `/dev/ttyUSB0`、2 Mbps）。
4. 选择合适的 launch 文件启动：
   ```bash
   # CAN 桥接 + cmd_vel 转换（推荐上线）
   roslaunch vehicle_can_bridge complete_control.launch

   # 自动控制 + 键盘遥控 + 速度监控（调试场景）
   roslaunch vehicle_can_bridge auto_control.launch

   # 仅运行速度查询节点
   roslaunch vehicle_can_bridge speed_query.launch

   # 单独测试键盘 teleop
   roslaunch vehicle_can_bridge keyboard_control.launch
   ```

## 核心节点与话题
| 节点 | 订阅 | 发布 | 作用 |
| --- | --- | --- | --- |
| `cmd_vel_to_can_node` | `/cmd_vel`, `/vehicle/speed_query` | `/can_tx`, `/control_mode`, `/vehicle/speed_response` | 将线/角速度转换为 ERPM + 舵机角度组合帧，提供速度查询工具并在退出时强制停车 |
| `can_bridge` | `/can_tx`, `/vehicle/speed_query` | `/can_rx`, `/vehicle/servo_angle`, `/vehicle/angular_velocity`, `/vehicle/twist`, `/vehicle/speed_response`, `/can_bridge_status` | 串口↔CAN 桥接，解析驱动器反馈并输出姿态/速度信息 |
| `speed_query_node` (C++) / `speed_monitor.py` (Python) | `/can_rx` | `/vehicle/speed_response`, `/vehicle/wheel_speeds` | 1~4 号驱动器 ERPM 查询与线速度换算 |
| `keyboard_control.py` | —— | `/cmd_vel` | 键盘 teleop，支持实时调整速度/角速度和固定发布频率 |

自定义消息：[`msg/WheelSpeeds.msg`](msg/WheelSpeeds.msg) 用于发布四个电机的线速度（单位 m/s）。

## CAN 帧格式与示例
让二次开发更轻松：以下整理 `vehicle_can_bridge` 常用的发送/接收帧格式及十六进制示例。

### ROS → STM32/驱动器
| 类型 | CAN ID | DLC | 字节定义 | 说明 |
| --- | --- | --- | --- | --- |
| 组合控制帧 | `0x06` | 8 | `[0]` 指令码 `0x01`; `[1-4]` 左轮 ERPM（大端 32bit，当前左右同值）; `[5-6]` 舵机角度 `0~180`°（大端 16bit，90 为中位）; `[7]` 保留 | 由 `cmd_vel_to_can_node` 发送，STM32 收到后拆分成驱动器和舵机命令 |
| 速度查询（驱动器协议） | `1~4` | 5 | `[0] 0x04`, `[1-4] 0x00` | 查询对应驱动器当前 ERPM，`cmd_vel_to_can_node`/`speed_monitor.py` 使用 |
| 速度查询（USB-CAN 模块直写） | `1~4` | 2 | `[0] 0x0F`, `[1] 0x01` | `speed_query_node` 直接走串口发送，模块会自动补尾部字节 |

**示例（线速度 0.5 m/s、角速度 0.2 rad/s）**  
以默认 `motor_pole_pairs=15`、`wheel_diameter=0.225`:  
`0x06 01 00 00 02 F8 00 87 00 00`  
含义：`0x01` 为组合控制、`0x000002F8`=760 ERPM、`0x0087`≈135° 舵机。

### 驱动器/STM32 → ROS
| 来源 | CAN ID | DLC | 字节定义 | 说明 |
| --- | --- | --- | --- | --- |
| 驱动器速度反馈 | `1~4` | ≥6 | `[0]=0x04/0x0F`, `[1]=0x01`, `[2-5]` ERPM（大端 32bit），其余字节保留 | `can_bridge`、`speed_monitor.py` 会解析 ERPM 并推送 `/vehicle/speed_response` 与 `WheelSpeeds` |
| STM32 舵机角度反馈 | `0x05` | 2 | `[0-1]` 舵机角度 `0~180`°（大端 16bit） | `can_bridge` 会进一步计算角速度并发布 `/vehicle/servo_angle` `/vehicle/angular_velocity` `/vehicle/twist` |

**示例：驱动器 1 响应**  
`ID=0x01, Data=[0x04,0x01,0x00,0x00,0x02,0xF8]` → ERPM=760，约 0.6 m/s。  
**示例：舵机角度**  
`ID=0x05, Data=[0x00,0x87]` → 舵机角度 135°，对应车辆向左转。

> 若需要扩展多电机差速，可在 `cmd_vel_to_can_node::sendCombinedControlCommand()` 中分别计算左右 ERPM，再将协议扩展为 `[1-4]` 左轮、`[5-8]` 右轮；STM32 端同步升级即可。

## 常用参数
详见 [`config/README.md`](config/README.md)，以下列出最常修改的部分：
- `cmd_vel_to_can_node`：`wheel_diameter`、`motor_pole_pairs`、`max_linear_speed`、`max_erpm`、`linear_scale`、`angular_scale`、`auto_query`。
- `can_bridge`：`port`、`baudrate`、`enable_debug`、`servo_center_angle`、`steering_ratio`、`max_steering_angle`。
- `keyboard_control`：`publish_frequency`、`max_speed`、`max_turn`、`speed_step`、`turn_step`。
- `speed_monitor` / `speed_query_node`：`query_rate`(Hz)、`motor_pole_pairs`、`wheel_diameter`/`wheel_radius`。

修改 YAML 后直接重新启动对应 launch 即可，无需 `catkin_make`。

## 速度查询与 `/vehicle/wheel_speeds`
- `auto_control.launch` 默认会启动 `scripts/speed_monitor.py`，该节点定时发送 `0x0F 0x01` 查询帧到 1~4 号驱动器，从 `/can_rx` 中解析 ERPM 并转换成线速度后发布到 `/vehicle/wheel_speeds`（`WheelSpeeds.msg`）。
- 如果 `rostopic echo /vehicle/wheel_speeds` 看到全 0，优先确认 `speed_monitor` 是否正在运行（`rosnode list | grep speed_monitor`）以及 CAN 线路/驱动器 ID 是否正常反馈。
- `launch/speed_query.launch` 对应的 `speed_query_node` 是独立的 C++ 工具：它直接通过串口下发查询帧并把结果打印/发布到 `/vehicle/speed_response`，适合不想启动整套系统时单独调试。两者功能重叠，可根据场景取其一。
- 查询频率、磁极对数、轮径等参数都在 `config/vehicle_params.yaml` 或 launch 文件中配置，调高 `query_rate`/`query_frequency` 可获得更快的速度更新，但要注意 CAN 总线负载。

## 调试与监控
- 话题检查：`rostopic echo /can_bridge_status`, `/vehicle/speed_response`, `/vehicle/wheel_speeds`, `/vehicle/servo_angle`。
- 键盘遥控：`rosrun vehicle_can_bridge keyboard_control.py`（或 launch）。默认持续发布，退出前会自动发送停机指令。
- CAN 抓包：`scripts/can_monitor.py`、`scripts/receive_fixed.py` 可直接串口监听帧，`scripts/send.py`/`test_*` 提供快速联调示例。
- 速度监控：`scripts/speed_monitor.py` 自动向 CAN 发送 `0x0F 0x01` 查询并将 ERPM 转换为线速度，可用于 GUI/日志展示。

## 故障与扩展文档
仓库中还提供更细分的中文说明：
- [`故障排查指南.md`](故障排查指南.md)
- [`速度话题说明.md`](速度话题说明.md) / [`速度话题改进说明.md`](速度话题改进说明.md)
- [`角度转换功能说明.md`](角度转换功能说明.md)
- [`组合控制消息说明.md`](组合控制消息说明.md)
- [`速度监控说明.md`](速度监控说明.md)
- [`ROS控制使用说明.md`](ROS控制使用说明.md)

发布到 GitHub 时可一并引用这些文档，方便团队成员深入了解协议与调试方法。

## License
本项目在 [`package.xml`](package.xml) 中声明为 MIT License，可按需在仓库根目录补充 `LICENSE` 文件。
