# ARL-Robot-1 的五种控制方法

参考 Ali 等的 *CAPE: Control Algorithm Performance Evaluation under Learned Vehicle Dynamics Models*，第 IV 节、第 4–5 页、表 II 和式 (13)–(22)。原文比较赛车的转向与油门控制。以下无人机方程、参数和分组均为 V6 的实验设计，尚未在 Isaac Lab 中验证。

| 方法 | 位置环 + 同一套 Lee SO(3) 姿态环 | 整机联合优化 | 代码中改变了什么 |
|---|---|---|---|
| PID | `pid` | 本轮不设 | 沿用位置误差、速度误差、位置积分和加速度前馈 |
| RISE | `rise` | 本轮不设 | 用三维滤波误差和平滑符号函数积分产生加速度修正 |
| Nominal NMPC | `nominal_nmpc` | 同名 | 固定标称模型 |
| Adaptive NMPC | `adaptive_nmpc` | 同名 | 根据历史反馈更新推力与加速度的比例 |
| Robust NMPC | `robust_nmpc` | 同名 | 用预测残差补偿扰动，收紧软跟踪走廊 |

论文式 (13)–(16) 的 PID 和 RISE 反馈没有定义四旋翼姿态动力学及四桨联合控制律。V6 只把这两种反馈接入位置环。三种 NMPC 可以替换预测模型和决策变量，因此各有分环和整机两种实现。此处的范围限定只适用于本项目。

## 如何做对照

从仓库根目录预检批量配置。两份文件都以 `default.yaml` 悬停为起点，使用同一机型、时钟、反馈来源和扰动设置。

```bash
python batch.py --config configs/04_experiments/cape_cascaded.yaml --dry-run
python batch.py --config configs/04_experiments/cape_full_state.yaml --dry-run
```

- [分环组](../configs/04_experiments/cape_cascaded.yaml)固定姿态增益，仅切换位置环。先在同一条轨迹上比较五种方法。
- [整机组](../configs/04_experiments/cape_full_state.yaml)按同一种 NMPC 分别与分环组配对，比较架构变化。两组的输入维度和代价项不同，不能直接用求解器内部代价排名。
- 更换轨迹时，在两份批量文件中把 `base` 同时改成 `helix.yaml`。分环组只切换 `controller.position`，共用 [PID 和姿态增益](../configs/01_base/controllers/geometric.yaml)。整机组按行替换 `controller`。两组的 NMPC 参数均来自 [cape.yaml](../configs/01_base/controllers/cape.yaml)。先核对巡航速度、最大切向加速度、推力余量和参考序列，再在 Isaac Lab 环境去掉 `--dry-run` 启动仿真。不要把预检当成完成了飞行。
- 为区分自适应和鲁棒反馈的作用，后续可在同一轨迹上单独引入质量失配或风场。理想模型下三种 NMPC 的结果可能很接近。比较位置误差、饱和比例、计算时间和任务完成情况。

## 两条控制路径

[调度器](../isaac_drone/b_experiments/loop.py)每个控制周期调用 `compute(state, setpoint, dt_s)`。规划完成后，`bind_reference` 让 NMPC 读取未来的**参考轨迹**。反馈只来自当前和过去的状态。默认控制周期 0.01 s，预测步长为 4 个控制周期，8 步覆盖 0.32 s。每次只使用第一条指令，下一控制周期重新求解。

**分环**由 [CascadedController](../isaac_drone/c_flight_control/controllers/cascaded.py) 组合。L2 返回世界系推力 $F_W$（N）和限幅标记。L3 用推力方向和期望偏航角求目标姿态，总推力为 $T=\max(0,F_W^T R e_3)$，几何姿态反馈求机体系力矩 $\tau_B$（N·m）。L4 将 $[T,\tau_B]$ 分配给四桨。

**整机**由 [FullStateNMPC](../isaac_drone/c_flight_control/controllers/nmpc.py) 联合预测质心位置、速度、姿态和机体角速度。$R$ 从机体系旋转到世界系，$J$ 为质心惯量，$g_W$ 指向下方。标称连续模型为

$$
\dot p=v,\quad m\dot v=mg_W+Re_3 T,\quad
\dot R=R[\omega]_\times,\quad J\dot\omega=\tau_B-\omega\times J\omega.
$$

决策量是四桨推力除以标称单桨悬停推力。预测时用分配矩阵正向计算总推力与力矩。输出是四桨目标推力（N），省去独立位置环、姿态环和逆向推力分配。运行时仍执行逐桨限幅、起转和推力换算。

## 控制律与论文的对应关系

令 $e_p=p_d-p$、$e_v=v_d-v$。以下误差均在世界系表达。

**[PID](../isaac_drone/c_flight_control/l2_position/pid.py)** 对应式 (13) 的反馈思想。沿用 V6 已有的 $a_c=a_d+K_p e_p+K_d e_v+K_i\int e_p\,dt$ 和积分限幅。

**[RISE](../isaac_drone/c_flight_control/l2_position/rise.py)** 借鉴式 (15)–(16) 的组合误差和符号积分。三维试验版采用

$$
r=e_v+\lambda e_p,\qquad \dot z=\beta\tanh(r/\epsilon),\qquad
a_c=a_d+\lambda e_v+k_r r+z.
$$

$\epsilon$ 的单位为 m/s，$z$ 为 m/s²。代码对积分逐轴限幅，并在推力或分配受限时回退本步积分。PID 和 RISE 均由 $F_W=m(a_c-g_W)$ 求推力，再应用飞行限制。原文转向变化率及赛车增益不能直接用于无人机。

**[三种 NMPC](../isaac_drone/c_flight_control/controllers/nmpc.py)** 共用式 (17) 的滚动优化思路。在位置与输入增量代价上增加速度误差。分环模型用倾斜方向和推重比预测平移，假定姿态及时跟随。整机模型还惩罚航向误差、角速度误差和过大倾角。求解器采用有限次阻尼 Gauss–Newton 迭代和投影搜索。输入范围通过投影约束，跟踪走廊、整机倾角和预测加速度采用软惩罚。该实现未提供递归可行性、稳定性或实时性保证。

- **Nominal** 保持标称参数固定。令 $s$ 为上一拍指令推力在世界系的标称比力，单位 m/s²。
- **Adaptive** 对应式 (18) 的在线参数更新。取 $y=\Delta v/\Delta t-g_W$，在滑动窗口估计 $\alpha=\operatorname{clip}(\sum s^T y/\sum s^T s,0.65,1.35)$，用于预测 $a=g_W+\alpha s$。此版本采用在线最小二乘，尚未训练论文中的离线预测器。单个比例无法区分质量误差和推力系数误差。
- **Robust** 对应式 (19)–(22)。将一步位置预测偏差的模截断为 $r_k$，把软走廊半径从 $c$ 减到 $c-(m_0+\gamma r_k)$。用限幅后的 $y-s$ 补偿平移加速度。默认使用仿真真值反馈，可切换到 V6 的[统一 ESKF](eskf.md)。此原型单独使用标称参数，未叠加 Adaptive 的更新。传感器噪声与时延会影响差分残差。

## 可验证范围

[测试](../tests/test_cape.py)覆盖组合限制、分环共用姿态控制、整机绕过姿态与分配、参考预览、模型更新、重置、初始偏差和短时平移加偏航跟踪。CPU 合成刚体的惯量和旋翼参数与 ARL 模型不同。八组均测试了 ESKF 反馈接线。Isaac Lab / PhysX 闭环、求解耗时分布、参数整定及鲁棒性实验仍需单独验证。

记录中可查 `controller.position_control`、`controller.attitude_control` 或 `controller.full_state`。NMPC 的 `thrust_scale`、`disturbance_w_m_s2`、`margin_m` 和 `prediction_cost` 分别记录比例、加速度补偿、走廊收紧量与内部代价。用 `control_updated` 筛选实际计算时刻。
