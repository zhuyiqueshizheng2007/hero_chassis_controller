# 任务 4 · rm_hw 的设计思路

![数据流](figs/fig_rm_hw_flow.png)

## 1. `RmRobotHW` 的类成员

`RmRobotHW` 继承 `hardware_interface::RobotHW`，职责是"持有数据、接口、传动和 CAN 总线"，实现 `init / read / write`。

| 组 | 成员 | 意义 |
|---|---|---|
| 通信 | `can_buses_` | 每个 CAN 口一个 `CanBus`，真正的收发线程 |
| 接口（执行器侧） | `act_state_interface_`、`effort_act_interface_`、`act_extra_interface_` | 以 raw（编码器计数、电流）表示的执行器空间 |
| 接口（其他） | `robot_state_interface_`、`imu_sensor_interface_`、`gpio_*`、`tof_radar_interface_` | 机器人状态、IMU、GPIO、雷达 |
| 传动 | `transmission_loader_`、`robot_transmissions_`、`act_to_jnt_state_`、`jnt_to_act_effort_` | 执行器空间 ↔ 关节空间的双向换算器 |
| 限幅与数据 | `effort_jnt_saturation_interface_`、`soft_limits`、`effort_joint_handles_`、`bus_id2act_data_`、`urdf_*` | 力矩限幅、系数表、URDF |

## 2. `RmRobotHWLoop`

只起调度作用：`loop_thread_`、`loop_running_`（原子标志）、`loop_hz_`、`last_time_`、`elapsed_time_`、
`controller_manager_`、`hardware_interface_`，按 `loop_hz` 循环调用 `read → update → write`。

## 3. `init()` 的顺序

```
① parseActCoeffs   → actuator_coefficient.yaml（act2pos/act2vel/act2effort/max_out）
② parseActData     → actuators（bus、id、type、lp_cutoff_frequency），注册执行器接口
③ imus / tof / gpios
④ new CanBus       → 每个 bus 一个对象
⑤ loadUrdf         → 从参数服务器取 robot_description
⑥ setupTransmission→ TransmissionInterfaceLoader 注册 EffortJointInterface
⑦ setupJointLimit  → 从 URDF / rosparam 读限位
```

## 4. `read()` / `write()` 的时序

**read**：`CanBus::read` → 故障判定（0.1 s 无帧或温度 >99 ℃ 置 `halted`）→
`act_to_jnt_state_->propagate()` → **把所有 cmd 清零** → 读 GPIO。

清零的原因：控制器在 `read()` 之后才 `update()`，先清零可以保证"没有控制器时只输出零力矩"。

**write**：`jnt_to_act_effort_->propagate()`（不限幅）→ 备份 `cmd_effort` →
`enforceLimits`（饱和 + 软限位）→ **再 propagate 一次** → `CanBus::write()` → 发布 `/actuator_states`。

两遍 propagate 的原因：限幅改的是关节侧命令，必须再换算一次才能写回执行器。

## 5. `CanBus` 的帧转换

**反馈**（`CanBus::read`）：

```cpp
q_raw  = (data[0] << 8) | data[1];
qd_raw = (data[2] << 8) | data[3];
int16_t cur = (data[4] << 8) | data[5];
temp = data[6];
// 多圈：相邻帧跳变超过 4096 认为过圈
pos    = act2pos * (q_raw + 8191*q_circle) + offset;
vel    = act2vel * qd_raw;        // 后接低通
effort = act2effort * cur;
```

**指令**（`CanBus::write`）：

```cpp
int id = can_id - 0x201;                                   // 0x204 → 3
double cmd = minAbs(effort2act * exe_effort, max_out);     // N·m → raw，限幅 ±16384
rm_frame0_.data[2*id]     = cmd >> 8;                      // 0x200，大端
rm_frame0_.data[2*id + 1] = cmd & 0xFF;
```

## 6. 与 `hero_chassis_controller` 的交互

```
setupTransmission() 注册 EffortJointInterface
   ↓
控制器 init():  getHandle("left_front_wheel_joint") → &raw_joint_data.effort_cmd
控制器 update(): setCommand(effort) 写它
rm_hw write():  jnt_to_act_effort 读它 → /19.2032 → ×effort2act → 0x204 帧
```

## 7. 实测验证

| 项 | 理论 | 实测 | 偏差 |
|---|---|---|---|
| 关节速度 / CAN 转速 | 0.10472/19.2032 = 0.005453 | **0.005476** | **+0.4%** |
| 指令 raw ↔ 关节力矩 | 546 × 1.907e-5 × 19.2032 | **0.200 N·m** | 等于 `effort_limit` |

![一致性](figs/fig_rpm_velocity.png)

读方向用标准差比而不是逐点回归，是为了消掉 50 Hz 采样与 1 kHz CAN 的时间错位，以及 150 Hz 低通的相位滞后。
