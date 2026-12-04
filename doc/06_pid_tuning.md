# 任务 6 · PID 速度控制

![调参](figs/fig_pid_tuning.png)

## 1. 配置

`config/controllers.yaml`（每个轮子一个独立命名空间）：

```yaml
controller:
  hero_chassis_controller:
    type: hero_chassis_controller/HeroChassisController
    effort_limit: 0.2
    left_front:  {p: 0.5, i: 0.1, d: 0.0, i_clamp_max: 0.3, i_clamp_min: -0.3, antiwindup: true}
```

## 2. 启动

```bash
sudo ip link set can1 up type can bitrate 1000000
roslaunch hero_chassis_controller rm_hw_bench.launch      # 硬件层
roslaunch hero_chassis_controller load_controller.launch  # spawner
```

## 3. 控制链路

```
/cmd_vel → 逆运动学（目标 ω_i）→ PID（error = ω_target − ω_measured）
        → effort 限幅 → setCommand → transmission → 0x200 帧
```

逆运动学：

$$
\begin{bmatrix}\omega_{FL}\\ \omega_{FR}\\ \omega_{BL}\\ \omega_{BR}\end{bmatrix}
= \frac{1}{r}\begin{bmatrix}1 & -1 & -k\\ 1 & 1 & k\\ 1 & 1 & -k\\ 1 & -1 & k\end{bmatrix}
\begin{bmatrix}v_x\\ v_y\\ \omega_z\end{bmatrix},\quad r=0.07625,\ k=0.4
$$

## 4. 三组参数的实测对比

指令 `/cmd_vel.linear.x = 0.05 m/s`（关节目标 0.656 rad/s），50 Hz 采样：

| 配置 | 峰值 | 超调 | 稳态 | 稳态误差 | 波动 std | `0x200` 饱和占比 |
|---|---|---|---|---|---|---|
| p=0.1, i=1.0 | 1.278 | +95% | 0.655 | 0% | 0.132 | 9% |
| p=0.5, i=0.1 | 0.931 | **+42%** | 0.594 | −9.5% | 0.146 | 5% |
| p=1.5, i=0.05 | 1.001 | +53% | 0.659 | +0.4% | 0.154 | **95%** |

**三条结论**：

1. `i` 从 1.0 降到 0.1 去掉了积分饱和，超调 95% → 42%；
2. 但积分不足留下 −9.5% 的稳态误差——摩擦与死区需要一点积分补；
3. `p` 加到 1.5 后 **95% 的指令帧顶在 546（= 0.2 N·m）**，进入 bang-bang，超调反弹到 53%。

**结论的本质**：瓶颈已经从"积分饱和"变成"力矩上限"。继续加 `p` 没有意义，要么抬 `effort_limit`，要么加前馈。

## 5. 异常判断

| 现象 | 判断 | 处理 |
|---|---|---|
| `/joint_states` 全 0，但话题仍在发 | 先看 `ip -details link show can1` | 若是 `ERROR-PASSIVE` + 零帧，是供电问题 |
| `0x200` 有值、`0x204` rpm 恒 0 | 堵转 | 立即停控制器，检查机械 |
| 指令顶在 546 不再变化 | 输出饱和 | 降增益或抬 `effort_limit` |
| 稳态有固定偏差 | 死区 / 积分不足 | 加小积分并开 antiwindup |
