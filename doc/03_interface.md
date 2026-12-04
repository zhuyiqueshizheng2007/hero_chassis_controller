# 任务 3 · 接口（interface）的注册与使用

![注册](figs/fig_registration.png)

## 1. `hardware_interface` 在 ros_control 中的位置

```
控制器 hero_chassis_controller      ← 只认 EffortJointInterface
        │
controller_manager / ros_control     ← 框架层：调度、资源冲突检查
        │
硬件层 rm_hw（实车） / rm_gazebo（仿真）
```

`hardware_interface` 提供的是"**以名字索引的句柄表**"：

- `JointStateInterface`：只读，`pos / vel / eff` 三个指针；
- `JointCommandInterface` 及其子类 `EffortJointInterface` / `VelocityJointInterface` / `PositionJointInterface`：可写，多一个 `cmd` 指针。

`EffortJointInterface` 本身是空子类，存在的意义只有两点：让三种控制方式在**类型系统**上区分开（`InterfaceManager` 按类型名存 map，互不覆盖），以及用 `ClaimResources` 策略保证同一关节不被两个控制器同时占用。

## 2. 注册方式：`TransmissionInterfaceLoader`

主链路是 `TransmissionInterfaceLoader::load(urdf)`，分三步：

1. **解析**：`TransmissionParser` 把 URDF 的 `<transmission>` 读成 `TransmissionInfo`；
2. **建传动对象**：`TransmissionClassLoader` 按 `type`（`transmission_interface/SimpleTransmission`）找插件，产出 `Transmission`；
3. **建接口**：`RequisiteProviderClassLoader` 按 joint 的 `<hardwareInterface>` 字符串找 provider（`hardware_interface/EffortJointInterface` → `EffortJointInterfaceProvider`），由 provider 完成接口注册。

注册发生在 `transmission_interface/src/effort_joint_interface_provider.cpp`：

```cpp
if (!robot_hw->get<EffortJointInterface>())
  robot_hw->registerInterface(&joint_interfaces.effort_joint_interface);

for (const auto& joint_info : transmission_info.joints_) {
  if (hasResource(name, interface)) continue;
  RawJointData& raw = raw_joint_data_map[name];
  JointHandle handle(joint_interfaces.joint_state_interface.getHandle(name),
                     &raw.effort_cmd);          // 命令写进这块 double
  interface.registerHandle(handle);
}
```

两个要点：

- **接口对象属于 loader，不属于 `RmRobotHW`**，因此 rm_hw 的 `init()` 里看不到 `registerInterface(&effort_joint_interface_)`；
- URDF 里的 `<hardwareInterface>` 是**功能性**字符串，写成 `PositionJointInterface` 就会注册成位置接口，控制器 `get<EffortJointInterface>()` 直接拿到 `nullptr`。

![加载链路](figs/fig_loading_chain.png)

## 3. 控制器如何使用它

```cpp
// init()
front_left_joint_ = hw->getHandle("left_front_wheel_joint");   // 拿到 &effort_cmd
// update()
double v = front_left_joint_.getVelocity();                    // 读 raw_joint_data.velocity
front_left_joint_.setCommand(effort);                          // 写 raw_joint_data.effort_cmd
```

`getHandle` 抛出的 `HardwareInterfaceException` 在 `init()` 里被 `try/catch` 转成 `return false`，避免异常进入实时循环。

## 4. 现场证据

`rosservice call /controller_manager/list_controllers` 中，`controller/hero_chassis_controller`
的 `claimed_resources` 列出了四个关节，说明 URDF 的 transmission 与 provider 链路是通的：

```
hardware_interface: "hardware_interface::EffortJointInterface"
resources: [left_back_wheel_joint, left_front_wheel_joint,
            right_back_wheel_joint, right_front_wheel_joint]
```
