# 任务 5 · 包结构与依赖

![依赖](figs/fig_deps.png)

## 1. 架构与设计依据

```
应用层   hero_chassis_controller       只依赖 EffortJointInterface
            │ depend: hardware_interface, controller_interface,
            │         pluginlib, control_toolbox, geometry_msgs, nav_msgs, tf
框架层   controller_manager / ros_control
            ├── rm_hw（实车硬件层）──► socketcan_interface ──► CAN
            └── gazebo_ros_control / rm_gazebo（仿真硬件层）
描述层   rm_description_for_task（URDF + <transmission>，仿真与实车共用）
```

**设计依据**：控制器只 `#include` 抽象头文件，因此 `package.xml` 里没有 `rm_hw`，也没有 `gazebo_ros_control`。
两者只在运行期通过 `EffortJointInterface` 握手——图里它们是**虚线**而非实线，正因如此，换硬件层时控制器一行不用改。

## 2. `package.xml`

| 依赖 | 类型 | 依据 |
|---|---|---|
| `roscpp`、`controller_interface`、`hardware_interface`、`control_toolbox`、`pluginlib`、`geometry_msgs`、`nav_msgs`、`tf` | `<depend>` | 代码里的 `#include` |
| `joint_state_controller`、`controller_manager` | `<exec_depend>` | 只出现在 launch 里 |
| `<export><controller_interface plugin=.../></export>` | — | pluginlib 入口 |

验证：

```bash
rosdep check hero_chassis_controller
rospack depends1 hero_chassis_controller        # 8 条 <depend> + 2 条 <exec_depend>
catkin clean -y && catkin build hero_chassis_controller --no-deps
rospack plugins --attrib=plugin controller_interface | grep hero_chassis_controller
```

`--no-deps` 是关键：清空 build/devel 后仍能构建成功（6 s），说明**没有未声明的隐藏依赖**。

## 3. `CMakeLists.txt`

```cmake
find_package(catkin REQUIRED COMPONENTS roscpp control_toolbox pluginlib
             hardware_interface controller_interface geometry_msgs nav_msgs tf)
catkin_package(INCLUDE_DIRS include CATKIN_DEPENDS <同上>)
add_library(${PROJECT_NAME} src/HeroChassisController.cpp)   # 编译成插件库
target_link_libraries(${PROJECT_NAME} ${catkin_LIBRARIES})
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})
```

`CATKIN_DEPENDS` 必须与 `package.xml` 一致，否则下游 `find_package` 拿不到头文件。

## 4. 复用性与"仿真 / 实车"的区分

控制器只认 `EffortJointInterface`，所以：

| | 仿真 | 实车 |
|---|---|---|
| 硬件层 | `rm_gazebo`（`librm_robot_hw_sim.so`） | `rm_hw`（`RmRobotHW`） |
| 启动 | `hero.launch` + `load_controller.launch` | `rm_hw_bench.launch` + `load_controller.launch` |
| 控制器代码 | 不变 | 不变 |

复用性还体现在参数层：PID 与 `effort_limit` 都在 `config/controllers.yaml`，仿真与实车可以各用一份 yaml，而不用改代码。
