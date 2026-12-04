# 任务 7 · actuator 与 joint 的映射

## 1. joint 与 actuator 的区别

|  | joint（关节） | actuator（执行器） |
|---|---|---|
| 定义 | 运动学链上的一个自由度，URDF 里用 `<joint>` 描述 | 物理上的一个电机，对应 CAN 上的一帧 |
| 单位 | rad、rad/s、N·m（SI） | 编码器计数、rpm、转矩电流 |
| 数量关系 | 一般 1 个 joint 对 1 个 actuator | 差速传动中 1 个 joint 可由多个执行器驱动 |
| 谁关心 | 控制器、运动学、TF | 硬件层、驱动 |

## 2. 为什么需要 transmission

1. **减速比**：电机转 19.2 圈，轮子转 1 圈；
2. **符号与镜像**：右侧轮子反装，负的传动比把方向翻过来，四个轮子的"正方向"在关节空间里才一致；
3. **单位归一**：同一套控制器要能驱动 M3508 / GM6020 / 2006，它们的 raw 量纲不同；
4. **多执行器耦合**：差速传动由两个电机共同决定一个 joint 的位置/力矩。

一句话：**transmission 是关节空间与执行器空间之间的汇率表**。

## 3. 位置、速度、力矩的换算

设 $i = \dfrac{\text{actuator}}{\text{joint}}$：

$$
q_{act} = i\,q_{jnt} + q_{offset}
$$

对时间求导（$q_{offset}$ 为常数）：

$$
\omega_{act} = i\,\omega_{jnt}
$$

由功率守恒 $P = \tau_{jnt}\omega_{jnt} = \tau_{act}\omega_{act}$，代入上式：

$$
\tau_{jnt}\,\omega_{jnt} = \tau_{act}\,i\,\omega_{jnt}
\quad\Longrightarrow\quad
\tau_{act} = \frac{\tau_{jnt}}{i}
$$

**位置和速度是乘，力矩是除**——这是最容易记反的一条。

## 4. 本车的实际参数

`rm_description_for_task/urdf/hero/chassis.urdf.xacro`：

```
left_front   19.2032
right_front -19.2032
left_back    19.2032
right_back  -19.2032
```

19.2032 = 3591/187，即 M3508 P19 的减速比；右侧为负是镜像安装。负号同时作用在三条公式上，功率不受影响（负负得正）。

## 5. 数值例子

| 给定 | 换算 | 结果 |
|---|---|---|
| 关节 1 N·m | $\tau_{act}=1/19.2032$，raw $=\tau_{act}/\text{act2effort}$ | 0.0521 N·m → **2731**（0x0AAB） |
| 关节 1 rad/s | $\omega_{act}=19.2032$，rpm $=\omega_{act}/0.10472$ | **183 rpm** |
| 关节 1 rad | $19.2032/\text{act2pos}$ | 25037 counts = 3 圈 + 461 |

## 6. 与 rm_hw 系数的分工

```
关节空间 ──×i──► 执行器空间 ──÷act2pos/vel/effort──► CAN raw
```

- `act2pos / act2vel / act2effort`：raw ↔ 执行器空间（单电机标定）；
- `i`：执行器空间 ↔ 关节空间（减速比与镜像）。

两者不能混用：`act2effort` 里已经含有 $K_t$，如果再乘一次减速比就会差 19.2 倍。
