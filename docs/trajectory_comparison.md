# 四条固定航向轨迹的对照实验

一次选择一个入口。默认连续飞 5 圈，第一圈起步时加速，最后一圈结束前减速。中间各圈共用同一条时间律，不重复起飞或悬停。四组都从地面起转，垂直上升 1 m，悬停 2 s 并通过起点检查，再沿轨迹加速、巡航、减速，最后悬停。全程保持起飞时的航向，滚转和俯仰由控制器决定。共用同一架无人机、位置 PID、几何姿态环和九次速度过渡曲线。

| 实验入口 | 默认几何参数 | 轨迹长度 | 3 m/s 巡航时间 |
|---|---|---:|---:|
| [圆形](../configs/04_experiments/circle.yaml) | 半径 5 m，水平五圈 | 157.080 m | 49.899 s |
| [圆角正方形](../configs/04_experiments/square.yaml) | 边长 10 m，每个顶点沿两边各退 3 m | 183.854 m | 58.824 s |
| [螺旋](../configs/04_experiments/helix.yaml) | 半径 1 m，5 圈，上升 5 m | 31.811 m | 8.143 s |
| [三维八字](../configs/04_experiments/figure_eight.yaml) | 水平半幅 5 m 和 2.5 m，两环各升高 2 m | 159.791 m | 50.803 s |

## 圈数、方向和偏航

- `turns` 控制带方向的圈数。圆形、圆角正方形、八字形取非零整数，负值沿同一条路径反向飞行。八字的两个环合计一圈。螺旋沿用原有规则，允许非整数，`climb_height_m` 是全部圈的总升高量。默认五圈共上升 5 m。
- `yaw_mode: fixed` 配合 `yaw_offset_rad: 0.0` 保持初始航向。`tangent` 让机头跟随水平切线。两种模式均可加偏航偏移。起点航向与目标不同时，只在第一次加速期间平滑对齐。终点保持最终航向。
- `path_rotation_rad` 在圆形、正方形和八字形中绕起点旋转几何路径，相对于初始航向逆时针为正。螺旋用世界系的 `initial_phase_rad` 设置起点相对圆心的方位。改变偏航不会旋转几何路径。
- 圆角正方形和八字形在切向模式下使用保守偏航角速度上界做预检。上界可能高于实际峰值。报告中 `yaw_rate_upper_bound_by_phase_rad_s` 给出上界，此时全局精确峰值留空。
- 要复现旧的单圈闭合路径配置，请显式设置 `turns: 1`。旧的螺旋切向航向可用 `yaw_mode: tangent` 恢复。[helix_fixed.yaml](../configs/04_experiments/helix_fixed.yaml) 保留为兼容入口。独立的悬停和直线测试不受影响。

## 运行与取数

在仓库根目录预检。预检会显示圈数、航向模式、弧长、阶段时长和目标速率。实际推力与倾角检查需要在后端初始化后执行。

```bash
for name in circle square helix figure_eight; do
    python -m isaac_drone validate --config "configs/04_experiments/$name.yaml"
done
```

在 Isaac Lab 环境中例如运行三维八字。

```bash
python main.py --config configs/04_experiments/figure_eight.yaml --visualizer none --livestream 0
```

要修改实验参数可在对应的 `04_experiments` 文件中覆盖 `trajectory` 字段，或新建如下实验。更换路径时替换第一行的父文件名。

```yaml
extends: figure_eight.yaml
trajectory:
  turns: 5
  yaw_mode: fixed
  yaw_offset_rad: 0.0
  cruise_speed_m_s: 3.0
  max_tangential_acceleration_m_s2: 3.0
estimation:
  mode: closed_loop
  kind: eskf
```

用各次运行的 `cruise.csv` 或筛选 `trajectory_phase == "cruise"`。跨阶段的物理步不计入巡航。各轨迹长度、巡航时间和曲率范围不同，建议先按每次飞行计算 RMSE，再在相同条件下比较。单凭这四组结果无法单独归因于空间维度或曲率。

## 恒定速率的数学定义

以起点悬停位置为局部原点，X 向初始机头前方，Y 向左，Z 向上。参考速率是世界系三维速度向量的模长。设总弧长为 $L$，沿程距离为 $s=L\sigma(t)$，巡航时 $\dot s=v_c$。对任意正则参数曲线 $r(u)$，有

$$
q(u)=\|r'(u)\|,\quad \dot u=\dot s/q(u),\quad
\|\dot r\|=\|r'(u)\dot u\|=v_c.
$$

[共用代码](../isaac_drone/c_flight_control/l1_trajectory/closed_path.py)对弧长关系连续求导到四阶，计算速度、加速度、Jerk 和 Snap。弯道仍有法向加速度 $v_c^2\kappa$。配置中的最大切向加速度只约束加减速，默认两段各约 2.461 s。距离不足会拒绝规划，刚好用完距离时没有巡航段。

- [圆形](../isaac_drone/c_flight_control/l1_trajectory/circle.py)采用 $u=s/R$，局部位置为 $(R\sin u,R(1-\cos u),0)$。
- [正方形](../isaac_drone/c_flight_control/l1_trajectory/square.py)从一条边的中点出发。每个角的归一化弧长 $w$ 从 0 增至 1，切线方向转过 $\frac{\pi}{2}(35w^4-84w^5+70w^6-20w^7)$。积分单位切向量得到位置。切线角的一至三阶导数在两端为零，直线和转角连接处的位置到 Snap 连续。退让距离 `corner_setback_m` 须在 0 与半边长之间，圆角曲率随位置变化。
- [螺旋](spiral_math.md)按三维弧长推进，包含垂直分量。固定航向与切向航向共享位置轨迹。
- [三维八字](../isaac_drone/c_flight_control/l1_trajectory/figure_eight.py)采用 $(A\sin u,B\sin 2u,H\sin^2u)$。以高斯积分建立四分之一周期的弧长表，利用对称性和带区间保护的牛顿法反求参数。起点、中途交叉点和终点等高，两环最远端都比中心高 $H$。中途交叉时继续匀速飞行。

## CPU 合成刚体验证

下表为默认五圈、固定航向、种子 0 的单次结果，物理步长 5 ms，控制周期 10 ms，无风和物理失配。每一步取步末真实速度模长与 3 m/s 的差，计算巡航段速率 RMSE。估计器组通过带噪传感器和 ESKF 闭环控制。八次飞行均跑完自动时长并通过最终悬停检查。巡航参考速率最大绝对误差小于 $10^{-12}$ m/s。实际速度有跟踪误差，尚待 Isaac Lab 验证。

| 轨迹 | 真值反馈速率 RMSE（m/s） | ESKF 反馈速率 RMSE（m/s） |
|---|---:|---:|
| 圆形 | 0.000030 | 0.04179 |
| 圆角正方形 | 0.000334 | 0.04159 |
| 固定航向螺旋 | 0.001254 | 0.06985 |
| 三维八字 | 0.001250 | 0.04169 |

历史对照中额外运行原切向螺旋时，ESKF 组曾连续悬停达标，但在仿真结束时偏航误差为 0.122 rad，超过 0.10 rad 上限，最终验收失败。控制器、滤波器和验收门槛均保持不变。

用 `python -m pytest -q tests/test_experiment_paths.py` 复核几何、恒速、解析导数、接缝和起飞前检查。该测试用位置差分独立校验速度，差分不参与飞控。
