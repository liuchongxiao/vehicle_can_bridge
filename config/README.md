# 车辆参数配置说明

## 📝 配置文件位置

所有车辆参数都集中在配置文件中，无需在launch文件中重复定义：

### 配置文件
- **`config/vehicle_params.yaml`** - 车辆参数配置文件（✅ 推荐修改这个文件）

### Launch文件
- `launch/complete_control.launch` - 完整控制系统
- `launch/auto_control.launch` - 自动控制+键盘控制

---

## 🔧 可配置参数

### 1. 车辆物理参数

| 参数名 | 默认值 | 单位 | 说明 |
|--------|--------|------|------|
| `wheel_base` | 0.3 | m | 轮距（左右轮距离） |
| `wheel_diameter` | 0.225 | m | 轮子直径（225mm） |
| `max_linear_speed` | 0.8 | m/s | 最大线速度 |
| `max_angular_speed` | 1.0 | rad/s | 最大角速度 |

### 2. 电机参数

| 参数名 | 默认值 | 单位 | 说明 |
|--------|--------|------|------|
| `motor_pole_pairs` | 15 | - | 电机磁极对数 |
| `max_erpm` | 1000 | ERPM | 最大电机转速 |

### 3. 控制参数

| 参数名 | 默认值 | 单位 | 说明 |
|--------|--------|------|------|
| `linear_scale` | 1.0 | - | 线速度缩放因子 |
| `angular_scale` | 1.0 | - | 角速度缩放因子 |

### 4. 键盘控制参数

| 参数名 | 默认值 | 单位 | 说明 |
|--------|--------|------|------|
| `publish_frequency` | 50 | Hz | **cmd_vel发布频率（重要！）** |
| `max_speed` | 0.8 | m/s | 最大线速度 |
| `max_turn` | 2.0 | rad/s | 最大角速度 |
| `speed_step` | 0.1 | m/s | 速度调节步长 |
| `turn_step` | 0.1 | rad/s | 角速度调节步长 |

---

## 📊 ERPM与速度换算

### 计算公式

```
ERPM = 线速度(m/s) × 磁极对数 × 60 / (π × 轮径)
```

### 对照表（轮径225mm，磁极对数15）

| 线速度 | ERPM | RPM | 速度(km/h) |
|--------|------|-----|-----------|
| 0.2 m/s | 255 | 17 | 0.7 |
| 0.4 m/s | 509 | 34 | 1.4 |
| 0.6 m/s | 764 | 51 | 2.2 |
| **0.8 m/s** | **1018** | **68** | **2.9** |
| 1.0 m/s | 1273 | 85 | 3.6 |

---

## 🛠️ 如何修改参数

### 方法1: 修改配置文件（推荐✅）

直接编辑 `config/vehicle_params.yaml`:

```yaml
# cmd_vel_to_can_node 参数
cmd_vel_to_can_node:
  # 车辆物理参数
  wheel_base: 0.3              # 轮距 (m)
  wheel_diameter: 0.225        # 轮子直径 (m) - 修改这里
  max_linear_speed: 0.8        # 最大线速度 (m/s) - 修改这里
  max_angular_speed: 1.0       # 最大角速度 (rad/s)
  
  # 电机参数
  motor_pole_pairs: 15         # 电机磁极对数 - 修改这里
  max_erpm: 1000               # 最大ERPM - 修改这里
```

修改后直接运行launch文件即可，**无需重新编译**！

### 方法2: 临时覆盖参数

在launch文件中添加特定参数覆盖（不推荐，会造成配置分散）：

```xml
<node name="cmd_vel_to_can_node" pkg="vehicle_can_bridge" type="cmd_vel_to_can" output="screen">
    <rosparam command="load" file="$(find vehicle_can_bridge)/config/vehicle_params.yaml" />
    <!-- 临时覆盖某个参数 -->
    <param name="max_erpm" value="2000" />
</node>
```

---

## ⚙️ 常见配置场景

### 场景1: 提高最大速度到1.5 m/s

编辑 `config/vehicle_params.yaml`:

```yaml
cmd_vel_to_can_node:
  max_linear_speed: 1.5        # 改为1.5 m/s
  max_erpm: 1910               # 1.5 * 1273 ≈ 1910
```

### 场景2: 更换不同直径的轮子（如255mm）

编辑 `config/vehicle_params.yaml`:

```yaml
cmd_vel_to_can_node:
  wheel_diameter: 0.255        # 改为255mm
  max_erpm: 900                # 0.8 m/s → ~900 ERPM
```

### 场景3: 使用不同磁极对数的电机（如20对）

编辑 `config/vehicle_params.yaml`:

```yaml
cmd_vel_to_can_node:
  motor_pole_pairs: 20         # 改为20对
  max_erpm: 1358               # 0.8 m/s → ~1358 ERPM
```

---

## 🔄 修改配置文件后

**无需重新编译**！直接运行launch文件即可：

```bash
# 修改 config/vehicle_params.yaml 后
roslaunch vehicle_can_bridge complete_control.launch

# 配置立即生效！
```

**注意**: 如果修改了C++源代码，才需要重新编译：

```bash
cd ~/catkin_base
catkin_make
```

---

## 🛡️ 安全特性

### 1. 自动停止功能

节点退出时（Ctrl+C）会自动发送停止指令，确保车辆安全停止。

```cpp
~CmdVelToCANNode() {
    // 节点退出时发送停止指令
    sendCombinedControlCommand(0.0, 0.0);  // 发送零速度
}
```

### 2. 发布频率说明

**重要**: `publish_frequency` 决定了ROS向STM32发送速度指令的频率。

| 频率 | 效果 | 推荐场景 |
|------|------|---------|
| 10 Hz | 可能卡顿 | ❌ 不推荐 |
| 20 Hz | 基本流畅 | ✅ 低速场景 |
| **50 Hz** | **非常平滑** | ✅ **推荐（默认）** |
| 100 Hz | 过高，无明显改善 | ⚠️ 可能浪费资源 |

**配置方法**: 修改 `config/vehicle_params.yaml`:

```yaml
keyboard_control:
  publish_frequency: 50    # 修改这个值来调整频率
```

---

## 📖 参考文档

- `vehicle_params.yaml` - 完整配置文件模板
- `ROS控制使用说明.md` - ROS控制详细说明

