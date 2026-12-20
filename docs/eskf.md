# 15 维误差状态卡尔曼滤波器

## 运行对照实验

在已配置 Isaac Lab 的仓库根目录运行以下命令。前两条只检查配置和资产。

```bash
python -m isaac_drone validate --config configs/04_experiments/helix_feedback.yaml
python -m isaac_drone validate --config configs/04_experiments/helix_eskf.yaml
python -m isaac_drone run --config configs/04_experiments/helix_feedback.yaml --visualizer none --livestream 0
python -m isaac_drone run --config configs/04_experiments/helix_eskf.yaml --visualizer none --livestream 0
```

[真值组](../configs/04_experiments/helix_feedback.yaml)与 [ESKF 组](../configs/04_experiments/helix_eskf.yaml)共用物理模型、轨迹、随机种子和全部控制参数。原 `helix.yaml` 的高增益与二阶差分会放大带噪反馈，两份新配置都降低了位置 PID 增益。分环控制器可用 `derivative_tau_s` 平滑推力数值导数。两级一阶低通各用权重 $\Delta t/(\tau+\Delta t)$，示例取 $\tau=0.06$ s，直接计算的参考 jerk 和 snap 保持原值。默认值 0 保留旧行为。两组采用原来的起点和终点悬停判据。

其他实验可在 `extends` 列表末尾加入 [../02_modules/estimation/eskf.yaml](../configs/02_modules/estimation/eskf.yaml)。也可同时设置 `estimation.mode=closed_loop` 和 `estimation.kind=eskf`，省略参数时使用内置默认值。五种分环控制和三种整机 NMPC 共用同一 VehicleState。滤波器切换不会自动调整控制器增益。

## 数学和接口

[初始化与时间调度](../isaac_drone/e_sensing/estimation/eskf.py)以已知的起始根链接位姿、速度和标称质心为先验，地面起飞使用指令放置高度。两类零偏初值为零。传感器按实际质心生成带噪测量，滤波器只使用标称安装杆臂和采样时间戳。传感器真值、模拟磁干扰和实际推力不会进入滤波更新。原有任务检查和评估仍使用仿真真值。

[预测与校正](../isaac_drone/e_sensing/estimation/fusion.py)中 $R$ 将机体系 FLU 向量转到世界系 ENU，局部右误差满足 $R_{true}=R\exp([\delta\theta]_\times)$。误差按三个一组排列：

$$
\delta x=[\delta p_W,\delta v_W,\delta\theta_B,\delta b_g,\delta b_a]^T,\qquad P\in\mathbb R^{15\times15}.
$$

去除安装旋转、零偏及 IMU 杆臂向心和切向加速度后，质心比力为 $f$。每步使用首尾平均角速度更新姿态。比力按后端约定用步首或中点姿态旋转。

$$
a_W=R_{pair} f+g_W,\quad p^+=p+v\Delta t+\tfrac12 a_W\Delta t^2,\quad
v^+=v+a_W\Delta t,\quad R^+=R\exp([\bar\omega\Delta t]_\times).
$$

一阶误差动力学的非零块为 $F_{pv}=I$、$F_{v\theta}=-R_{pair}[f]_\times$、$F_{v b_a}=-R_{pair}$、$F_{\theta\theta}=-[\bar\omega]_\times$ 和 $F_{\theta b_g}=-I$。令 $A=F\Delta t$，采用 $\Phi=I+A+A^2/2$。用梯形法近似过程噪声积分。杆臂补偿的额外噪声通过等效过程噪声近似。输出姿态为 wxyz 四元数，机体角速度取最新陀螺读数减去估计零偏。

| 观测 | 预测值 | 单位 |
|---|---|---|
| 磁力计，转到机体系后 | $R^T m_W$ | µT |
| 气压计 | $(p+Rr_{baro})_z$ | m |
| GPS 天线 | $p+Rr_{gps}$ 和 $v+R(\omega\times r_{gps})$ | m、m/s |

每次观测用 $\nu=z-h(x)$、$S=HPH^T+V$ 算出 $\nu^TS^{-1}\nu$。超过 NIS 阈值跳过本次校正。通过后用 Joseph 形式更新协方差，注入姿态右乘增量，姿态误差重置雅可比取 $I-[\delta\theta]_\times/2$。气压计漂移、磁干扰和 GPS 位置时间相关性未增广进状态。滤波器噪声参数是仿真整定初值，独立于噪声生成器。自动 GPS 位置标准差取驱动标准差除以 $\sqrt{1-a^2}$ 再乘 `gps_position_scale`，随机游走 $a=1$ 时需明确指定三轴标准差。

## 方案 D 的时间线

[Pixhawk 配置](../configs/02_modules/sensors/pixhawk.yaml)要求 IMU 在每个物理步同步可用，默认 200 Hz。磁力计和气压计为 50 Hz，GPS 为 10 Hz。120 ms 是仿真假设。缓存长度按启用传感器的最大延迟自动确定。

1. 0.10 s 的 GPS 读数在 0.22 s 到达，滤波器取 0.095 s 的后验。
2. 从 0.10 s 的 IMU 预测重新开始。同一时刻按磁力计、气压计、GPS 的顺序更新，每条观测在重建的时间线上只使用一次。
3. 重算后续 24 步到 0.22 s，包括其间已收到的所有观测。控制器下一次查询拿到当前估计。物理状态、历史指令、已写入的记录均不回退。

`telemetry.jsonl` 的 `estimation` 包含协方差对角线、零偏、采样时刻、重算步数和门限判定。[记录格式](telemetry.md)区分真值减估计值、参考减估计值、参考减真值。比较轨迹控制时用最后一项，单独评估滤波时用第一项。

`python -m pytest -q tests/test_eskf.py` 验证回溯等价性、杆臂、异常测量、八种控制器接线和 CPU 合成刚体螺旋飞行。该后端不能替代 Isaac Lab 或实机验证。
