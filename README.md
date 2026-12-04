# hero_chassis_controller

**基于 `rm_template` 模板开发的英雄机器人麦克纳姆轮底盘控制器（仿真 + 实车）**

## 功能

- 四路独立 PID 轮速控制（`control_toolbox::Pid`，参数见 `config/controllers.yaml`）
- 逆运动学：`/cmd_vel` → 四轮期望转速
- 正运动学：四轮实际转速 → 里程计 `/odom` 与 `odom → base_link`
- 同一份控制器代码支持 Gazebo 仿真与实车（`rm_hw`），只换硬件层

## 更新记录

| 版本 | 变更 |
|---|---|
| v0.1 | 控制器初版：逆/正运动学、四路 PID、`/odom` 与 TF |
| v0.2 | 新增实车配置 `config/hw_config.yaml` 与 `launch/rm_hw_bench.launch`；补齐运行期依赖；完成三组 PID 实验；补充接口与数据流说明（见下文「设计要点」） |

## 依赖与安装

| 项 | 版本 |
|---|---|
| OS / ROS | Ubuntu 20.04 / Noetic |
| 构建 | `catkin_tools`（`catkin build`） |

```bash
apt install -y ros-noetic-control-toolbox ros-noetic-pluginlib \
               ros-noetic-hardware-interface ros-noetic-controller-interface \
               ros-noetic-joint-state-controller ros-noetic-controller-manager \
               ros-noetic-geometry-msgs ros-noetic-nav-msgs ros-noetic-tf \
               ros-noetic-xacro ros-noetic-rm-gazebo ros-noetic-rm-hw
```

> `rm_gazebo` 必须手动装：`rm_description_for_task` 只在 `<plugin>` 标签里引用
> `librm_robot_hw_sim.so`，`package.xml` 没声明，`rosdep` 不会装。缺了它仿真里
> 不会出现 `controller_manager`，`spawner` 会卡在 `Waiting for service ...`。

## 编译

```bash
source /opt/ros/noetic/setup.bash
cd ~/catkin_ws_backup
catkin build hero_chassis_controller && source devel/setup.bash
```

## 运行

**仿真**（顺序不能反：`controller_manager` 由 gzserver 插件创建）

```bash
roslaunch rm_description_for_task hero.launch          # 终端 1
roslaunch hero_chassis_controller load_controller.launch   # 终端 2
```

**实车**（单电机联调版，`hw_config.yaml`：`can1`、`left_front` → `0x204`）

```bash
sudo ip link set can1 up type can bitrate 1000000
candump -ta can1,204:7FF                    # 确认 1 kHz 反馈
roslaunch hero_chassis_controller rm_hw_bench.launch
roslaunch hero_chassis_controller load_controller.launch
rostopic pub -r 20 /cmd_vel geometry_msgs/Twist '{linear: {x: 0.05}}'
rostopic pub -1 /cmd_vel geometry_msgs/Twist '{}'
```

验证：`rosservice call /controller_manager/list_controllers` 两个 `running`；
`rostopic hz /joint_states` 约 50 Hz。

## 话题与参数

| 话题 | 类型 | 方向 | 说明 |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | 订阅 | `linear.x/y`(m/s)、`angular.z`(rad/s) |
| `/odom` | `nav_msgs/Odometry` | 发布 | `frame_id=odom`，`child_frame_id=base_link` |
| `/tf` | `tf2_msgs/TFMessage` | 发布 | `odom → base_link` |
| `/joint_states` | `sensor_msgs/JointState` | 发布 | 四轮关节状态，50 Hz |
| `/actuator_states` | `rm_msgs/ActuatorState` | 发布 | 实车专有：电流、温度 |

| 参数 | 单位 | 说明 |
|---|---|---|
| `effort_limit` | N·m | 关节侧力矩限幅，当前 **0.2** |
| `<轮>/p`、`i`、`d` | — | 四组独立 PID，`<轮>` = `left_front` / `right_front` / `left_back` / `right_back` |
| `<轮>/i_clamp_max`、`min` | N·m | 积分限幅 |
| `<轮>/antiwindup` | bool | 抗积分饱和 |

## 设计要点

**接口注册**：`EffortJointInterface` 不是控制器注册的，而是 `transmission_interface`
加载 URDF 时按 `<hardwareInterface>` 加载 provider 注册进 `RobotHW`，
handle 指向 `raw_joint_data.effort_cmd`。该字段是功能性的，写成
`PositionJointInterface` 会注册错接口。详见 [`doc/03_interface.md`](doc/03_interface.md)。

**数据流**：`CanBus::read` → `ActData`（raw）→ `actuatorToJointState` → `JointHandle` →
控制器；反向经 `jointToActuatorEffort` 写回 `0x200` 帧。详见 [`doc/04_rm_hw.md`](doc/04_rm_hw.md)。

**解耦**：控制器只依赖抽象接口，不依赖 `rm_hw` / `rm_gazebo`，两者仅通过
`EffortJointInterface` 在运行时握手。详见 [`doc/05_package.md`](doc/05_package.md)。

## 实验数据

| 项 | 理论 | 实测 | 偏差 |
|---|---|---|---|
| 关节速度 / 转速 | 0.005453 rad/s per rpm | **0.005476** | **+0.4%** |
| 指令 raw ↔ 关节力矩 | 546 × 1.907e-5 × 19.2032 | **0.200 N·m** | 等于 `effort_limit` |

三组 PID 阶跃（`/cmd_vel.x = 0.05 m/s`，目标 0.656 rad/s）：

| 配置 | 超调 | 稳态误差 | `0x200` 饱和占比 |
|---|---|---|---|
| p=0.1, i=1.0 | +95% | 0% | 9% |
| p=0.5, i=0.1 | **+42%** | −9.5% | 5% |
| p=1.5, i=0.05 | +53% | +0.4% | **95%** |

结论：`i` 过大导致积分饱和；`p` 加到 1.5 后输出长期顶在 `effort_limit`，瓶颈从增益变成力矩上限。

## 文档索引

| 文档 | 内容 |
|---|---|
| [`doc/01_motor_basics.md`](doc/01_motor_basics.md) | 任务 1：电流—力矩、减速比、编码器、齿隙 |
| [`doc/02_can_protocol.md`](doc/02_can_protocol.md) | 任务 2：帧格式与换算、`cansend`/`candump` |
| [`doc/03_interface.md`](doc/03_interface.md) | 任务 3：接口注册与使用 |
| [`doc/04_rm_hw.md`](doc/04_rm_hw.md) | 任务 4：`RmRobotHW` 设计 |
| [`doc/05_package.md`](doc/05_package.md) | 任务 5：包结构与依赖 |
| [`doc/06_pid_tuning.md`](doc/06_pid_tuning.md) | 任务 6：PID 设计与实验 |
| [`doc/07_transmission.md`](doc/07_transmission.md) | 任务 7：actuator 与 joint 的映射 |

## 已知局限

1. 单电机联调：`hw_config.yaml` 只把 `left_front` 映射到真实电机（ID 4），其余为占位；
2. PID 未定稿：三组参数在**手持、未固定**的电机上测得，只能做相对比较；
3. `effort_limit = 0.2 N·m` 为保守值，装车后可按机械强度放宽。

## License

BSD 3-Clause，见 [LICENSE](LICENSE)。
