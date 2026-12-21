# Version6 实验配置

四轨迹对照请看[固定航向实验](trajectory_comparison.md)。其余单次实验可从 `configs/04_experiments/` 下的 `default.yaml`（定点悬停）、`line.yaml`（水平直线）或 `helix.yaml`（螺旋上升）开始。这些入口都使用 PID 位置环、几何姿态环和仿真真值反馈，保留带噪声的传感器记录，默认关闭物理扰动。

在仓库根目录执行以下命令。第一行只检查配置和 USD 文件，第二行在 Isaac Lab 环境里运行无界面实验。

```bash
python -m isaac_drone validate --config configs/04_experiments/helix.yaml
python main.py --config configs/04_experiments/helix.yaml --visualizer none
```

## PID baseline

[默认增益](../configs/01_base/controllers/geometric.yaml)按世界系 X、Y、Z 轴依次为 $K_p=[5,5,8]$、$K_d=[6,6,4]$、$K_i=[0.5,0.5,0.5]$。悬停、直线、螺旋和 ESKF 组沿用这套参数。D 项直接使用速度误差。姿态环按[解析前馈](spiral_math.md)计算期望角速度和角加速度。原来使用推力差分的配置见 [2a55f21](https://github.com/Pengcheng1208/isaac-drone-sim/tree/2a55f215d1ee342a79c583a9544bcc66062a0fc3/configs)。

以下旧螺旋整定记录使用切向航向。要复现请设置 `trajectory.yaw_mode=tangent`。新的五圈固定航向结果见[四轨迹对照](trajectory_comparison.md)。

在 CPU 合成刚体上移除反馈差分后，旧高增益螺旋组失稳。旧 ESKF 配置在种子 0–5 中有 3 次未通过起点检查。比较多组水平增益后，保留 ESKF 对照组的 P、I 和垂直 D，将水平 D 从 2.5 调到 6。筛选要求按时通过原起点检查、完成轨迹并连续悬停 2 s。姿态增益、估计器及验收条件保持不变。

| 3 m/s 匀速巡航 | 真值反馈位置 RMSE | ESKF 各次位置 RMSE 的均值 | ESKF 各次范围 |
|---|---:|---:|---:|
| 32 m 直线 | 2.32 cm | 6.28 cm | 3.98–10.10 cm |
| 半径 1 m、5 圈、爬升 5 m 的螺旋 | 2.37 cm | 8.21 cm | 5.69–10.94 cm |

使用 `tests/support/synthetic.py` 的合成刚体，物理步长 5 ms，控制周期 10 ms，最大切向加速度 3 m/s²，关闭风和物理失配。真值组各用种子 0。ESKF 组各用 `simulation.seed` 0–11，其中 0–5 用于筛选，6–11 用于追加验证。26 次飞行全部完成，起转结束至首次完成悬停均未触发分配限幅。起点检查中最大位置误差约 9.93 cm，接近 10 cm 门槛。结果仅覆盖这些仿真条件，仍需 Isaac Lab 验证。

按 `trajectory_phase == "cruise"` 筛选每个物理步，对 `basic.position_error_norm_m` 求均方根。该字段比较当前保持的参考位置与步末质心真值，包含采样时差。ESKF 组可运行 `helix_eskf.yaml`，直线组使用 `line.yaml` 同时设置 `estimation.mode=closed_loop` 和 `estimation.kind=eskf`。

## 统一起飞与轨迹交接

[共用起飞代码](../isaac_drone/c_flight_control/l1_trajectory/takeoff.py)从复位时的真实质心和航向建立参考。地面起转 2 s，垂直上升 1 m，减速到零，保持水平和初始航向悬停 2 s。垂直加速度峰值为 3 m/s²。以上为仿真初值，可在 [ground_launch.yaml](../configs/02_modules/trajectories/ground_launch.yaml) 和 [takeoff.yaml](../configs/02_modules/trajectories/takeoff.yaml) 调整。

出发时，仿真真值须已连续 0.5 s 满足位置误差 ≤ 0.10 m、速度 ≤ 0.10 m/s、三维姿态误差角 ≤ 0.10 rad、角速度 ≤ 0.20 rad/s。未达标会中止本次实验，避免改变计划时序或强行写回机体状态。每个物理步的 `start_hover_check` 记录检查结果。比较起点时，取 `released=true` 那一行的 `pre_step_state`。不同工况的实际初值允许在容差内变化。放行前，预测控制器的预览终止于起点悬停参考。

直线沿初始航向前进 32 m。螺旋使用相同起点，需要调整航向时在加速期间平滑完成。所有运动轨迹均沿原路径减速到零，随后保持终点位置和末端航向。起点悬停不触发终点判据。

## 只提取巡航数据

- `mission_phase` 依次为 `spin_up`、`takeoff`、`start_hover`、路径名（`line`、`circle`、`square`、`helix` 或 `figure_eight`）和 `hold`。
- `trajectory_phase` 按参考速度曲线划分为 `accelerate`、`cruise`、`decelerate`。起飞和悬停不参加这三段统计。控制器持有的参考采样时刻到物理步结束必须完全位于同一段内，跨界行留空，仍计入大阶段。实际速度偏离目标的样本仍会保留，便于公平比较误差。
- `cruise.csv` 自动保存匀速段的全部物理步，列与 `basic.csv` 相同。即使预览 CSV 降采样，巡航数据仍保留全频率。如果没有完整巡航步，就没有该文件和对应指标。原始传感器数据仍保存在 `telemetry.jsonl`，传感器测量时间可能早于数据发布时刻。
- `metrics.json` 中的 `phases.cruise.position_error_rms_m` 给出巡航段位置误差。路径总指标已经包含三个子段，不能与子段指标重复累加。历史日志没有这些标签，不能直接作为巡航样本。

```bash
python -m isaac_drone compare runs/A runs/B --phase cruise
python batch.py --config configs/04_experiments/helix_speed_sweep.yaml --rank cruise.position_error_rms_m --dry-run
```

## 速度和加速度

在 `04_experiments/` 里新建实验 YAML，或直接继承默认值。两项在合并后的各运动轨迹配置中都必填。纯悬停没有沿程速度。

```yaml
extends: helix.yaml
trajectory:
  cruise_speed_m_s: 3.0
  max_tangential_acceleration_m_s2: 3.0
```

速度沿三维路径测量，单位为 m/s。加速度限定速度大小的变化率，单位为 m/s²。即使处于匀速段，仍需向心加速度。起飞使用独立的 `takeoff_acceleration_m_s2`。起转仍由 `vehicle.launch.spin_up_s` 独立指定。

[五档速度实验](../configs/04_experiments/helix_speed_sweep.yaml)将切向峰值固定为 3 m/s²，逐档设置 1 至 5 m/s。需要联合扫描时，在第二个列表填多个值。预检命令如下。

```bash
python batch.py --config configs/04_experiments/helix_speed_sweep.yaml --dry-run
```

### 默认值的依据

下表记录增加起点悬停前的选参实验（提交 `1e83b43`）。采用半径 1 m、5 圈、爬升 5 m 的螺旋，使用默认 PID、几何姿态环、真值反馈和无风 CPU 合成刚体。用最高测试速度 5 m/s 检查匀速窗口。表中误差仅统计螺旋段的位置误差，力矩取标称前馈采样的最大模长。

| 切向峰值 (m/s²) | 匀速时间 (s) | 位置 RMS (cm) | 峰值力矩 (N·m) |
|---:|---:|---:|---:|
| 2.0 | 0.21 | 2.57 | 0.0418 |
| 2.5 | 1.44 | 2.76 | 0.0418 |
| 3.0 | 2.26 | 2.91 | 0.0418 |
| 4.0 | 3.29 | 3.10 | 0.0558 |

在这组候选值中，3 m/s² 能在 5 m/s 时保留超过两秒的匀速数据，同时比 4 m/s² 需要的峰值力矩小。5 m/s 时单桨标称峰值推力已接近上限的 91.4%，因此日常默认速度选 3 m/s，此时单桨标称峰值约为上限的 45.8%。这些数值只适用于本次合成模型对照，尚待 Isaac Lab 验证。

运行前用 `validate` 查看 `reference_timing`。每次运行的 `config.json` 和 `README.md` 都记录两个参数，`metadata.json` 的 `trajectory_feasibility.timing.phases` 记录各段时长。更换速度会改变实验时长，对比跟踪误差时建议使用同一阶段的指标。

## 只改变一项

[带风螺旋](../configs/04_experiments/helix_wind.yaml)与无风实验共用参考轨迹。起转结束后，世界 X 轴出现 OU 湍流。默认起转 2 s。地面起飞配置的 `effects.wind.start_time_s` 为 `null`，自动采用最终的 `vehicle.launch.spin_up_s`。指定数字可覆盖此行为。

```bash
python -m isaac_drone validate --config configs/04_experiments/helix_wind.yaml
python main.py --config configs/04_experiments/helix_wind.yaml --visualizer none
```

默认环境参数中的气动系数留空。[wind_demo.yaml](../configs/02_modules/environment/wind_demo.yaml) 显式给出未标定的演示值，可用于验证方向、单位和调用链。正式实验需要替换为辨识值。

如需复用同一工况，可在 `configs/04_experiments/` 新建一个 YAML 文件。下面的例子只修改质量失配，仿真质量是控制器标称质量的 1.1 倍。

```yaml
extends: helix.yaml
uncertainty:
  enabled: true
  model:
    mass: true
model_mismatch:
  mass_ratio: 1.1
```

质量失配保留实际机体，调整控制器和可行性检查使用的标称参数。保持相同的初始状态、轨迹几何、速度和最大切向加速度，参考轨迹的时序就保持一致。

在相同轨迹和控制器下对照无环境载荷与带风载荷，可先预检两组实验。

```bash
python batch.py --config configs/04_experiments/helix_wind.yaml --dry-run --grid 'uncertainty.environment.wind=[false,true]'
```

若想单独比较湍流的影响，保持风场与阻力开启，再对照 `effects.wind.turbulence.enabled`。均值、阵风和梯度均为零且湍流关闭时，飞行中的机身仍有静风阻力。

## 配置文件分工

`extends` 支持一个路径或一组路径，按文件所在目录解析。列表从左到右合并，最后应用当前文件与命令行覆盖值。映射逐层合并，列表整体替换。改变轨迹的 `kind` 或控制器的 `architecture` 会整体替换该模块。例如从 `hold` 切换到 `helix` 时，不会继承悬停目标。

| 路径（相对 configs/） | 负责的参数 |
|---|---|
| `01_base/simulation.yaml` | 仿真步长、控制间隔、场景、记录与视频 |
| `01_base/drone/arl_robot_1.yaml` | USD、初始条件、螺旋桨和电机、分配器、失配比例 |
| `03_tasks/base.yaml`、`03_tasks/hold.yaml` | 公共模块组合、空中定点悬停任务 |
| `01_base/controllers/cape.yaml` | RISE 和三种 NMPC 的默认参数 |
| `02_modules/controllers/cascaded.yaml` | 分层控制选择。默认使用 `position: pid` 配合 `attitude: geometric` |
| `01_base/controllers/geometric.yaml`、`02_modules/controllers/flight_limits.yaml` | 默认增益和限制、运动任务共用飞行包线 |
| `02_modules/trajectories/` | 参考轨迹与任务完成判据 |
| `02_modules/sensors/pixhawk.yaml` | 采样、安装位置、噪声与偏差、延迟、传感器种子与反馈来源 |
| `02_modules/environment/effects.yaml`、`wind_demo.yaml` | 风速分布与机身气动参数、未标定的演示值 |
| `02_modules/uncertainty/switches.yaml` | 模型、执行器和环境的开关及执行器和环境种子 |

## 传感器与反馈来源

所有实验共用 [pixhawk.yaml](../configs/02_modules/sensors/pixhawk.yaml)。传感器采样时保留各自的噪声、偏差、漂移、振动、量化和延迟设置。GPS 默认在 0.10 s 采样，经过 0.12 s 延迟后于 0.22 s 发布第一条读数。调整物理扰动开关不会清零这些参数。传感器种子 `seeds.sensors` 在这份文件中配置，留空时继承 `simulation.seed`。

| `estimation.mode` | 控制器输入 | 测量数据 |
|---|---|---|
| `truth` | 仿真真值 | 默认采样并记录，用于离线分析 |
| `closed_loop` | 滤波器输出 | 带时间戳的测量进入滤波器，真值对照字段只供记录和评估 |

真值组使用 `mode: truth` 和 `kind: null`。估计组使用 `mode: closed_loop` 和 `kind: eskf`，要求 IMU 每物理步无延迟采样。见 [ESKF 对照实验](eskf.md)。旧实验需要删除 `uncertainty.sensors` 和对应的批量变量。对比两种反馈时应保持物理扰动、参考轨迹和各随机种子一致。

## 物理不确定性开关

仅当 `uncertainty.enabled` 和相应分项均为 `true` 时，系统才会采用该项配置值。每次加载都从原始 YAML 重新解析，开关关闭不会改写文件。目录中的 `config.json` 保存本次实际生效的参数。修改实验时请从 YAML 入口重新加载，避免从已置零的记录反推原始参数。

- **模型失配**。使用 `uncertainty.model` 中的质心、质量、三轴惯量、推力系数和反扭矩开关。关闭时质心偏移为零，相应比例为 1。开启时需在 `model_mismatch` 指定希望测试的比例。
- **旋翼推力**。转速在当前物理步限幅生效，零指令立即停转。`uncertainty.actuator.thrust_coefficient` 单独启用各桨独立偏差。地面起飞的平滑起转由 `vehicle.launch.spin_up_s` 指定。
- **环境**。`uncertainty.environment.wind` 联动风场和机身阻力。OU 随机过程只生成风速。每个物理步根据机体相对空气速度求一次力和力矩，直接传到物理后端。控制器通过状态反馈感知运动变化。
- **随机种子**。Isaac 初始化使用 `simulation.seed`，四桨偏差使用独立的 `seeds.actuator`，外界扰动使用 `seeds.environment`。留空时继承 `simulation.seed`。

## 质心位置失配

[helix_com.yaml](../configs/04_experiments/helix_com.yaml) 继承 `helix.yaml`。同时开启 `uncertainty.enabled` 和 `uncertainty.model.center_of_mass` 后，`model_mismatch.com_offset_b_m` 三个分量一起生效。向量固定在机体系，单位为米，定义为实际质心减去标称质心。示例沿机体 +X 偏移 0.002 m，该数值用于演示，常规实验默认零偏移。

物理后端继续使用原来的质心、惯量和旋翼位置。只有飞控认为的质心和相应的推力力臂发生变化。分环控制的推力分配、整机 NMPC 的力矩预测、轨迹可行性检查共享同一标称矩阵。传感器安装位置、质心真值反馈和评估参考点保持不变。

四桨推力沿机体 +Z 时，若只存在质心偏移，实际力矩减标称力矩为 $[-Δy T, Δx T, 0]$，其中 $T$ 是合推力。合推力为 12 N 时，示例产生 +0.024 N·m 的俯仰力矩差。单独的 Z 偏移不改变这组平行推力的力矩。该实验不额外施加外力矩，也不自动改变质量和惯量。

```bash
python main.py --config configs/04_experiments/helix_com.yaml --visualizer none
python batch.py --config configs/04_experiments/helix_com.yaml --dry-run --grid 'model_mismatch.com_offset_b_m=[[0,0,0],[0.002,0,0],[0,0.002,0]]'
```

在 `config.json` 查看生效偏移，`metadata.json` 的 `backend.com_b` 与 `nominal_vehicle.mass_properties.com_b` 分别记录实际和标称质心。分析时可结合横滚、俯仰力矩差和巡航段位置误差。

## 电机偏差的两种来源

四桨标称系数 $K_0$ 取 `vehicle.thrusters.thrust_const_range` 两个端点 $L,H$ 的中点。调节偏差幅度时保持中点不变。飞控、轨迹可行性检查和分配器只使用标称参数。物理后端在重置时确定实际系数，飞行过程中保持不变。

- `uncertainty.model.thrust_coefficient` 启用四桨共同的 $r$，取值来自 `model_mismatch.thrust_coefficient_ratio`，默认 1。单独打开开关而保留 1 不会产生系统性偏差。
- `uncertainty.actuator.thrust_coefficient` 为每个电机独立抽取一次 $δ_i$，均匀分布在 $[-s,s]$，其中 $s=(H-L)/(H+L)$。关闭时 $δ_i=0$。每次抽样的四个偏差无需恰好相加为零。
- 物理系数 $K_i=K_0 r(1+δ_i)$。未触发物理限幅时，实际推力等于标称指令乘以 $r(1+δ_i)$。后端单独执行物理推力上下限，零指令仍然停转。

[电机偏差示例](../configs/04_experiments/helix_motor.yaml)使用 $r=0.95$、$s=0.05$ 和电机种子 13。每桨指令 4 N 时，单独开启 Model 得到每桨 3.8 N，同时打开两项后理论范围为 3.61 到 3.99 N。示例数值仅用于验证，未做硬件标定。切换控制器时保留相同种子和幅值，比较新一组电机时只换电机种子。

## 复现实验

电机随机偏差现在必须显式开启，旧版直接运行任务时的原生采样结果无法用新版本的相同种子复现。原有的独立随机外力、旋翼风和电机延迟参数已移除。旧螺旋配置还需删除 `takeoff_duration_s`、`helix_duration_s`、`thrust_utilization`，继承或填写上面的两个参数，并将 `simulation.duration_s` 设为 `null` 以自动计算仿真时长。要复现旧实验，请使用对应提交。

## 时间规划与控制方式

九次多项式用于速度过渡，两端的一至四阶导数为零。加减速各需 (315/128) × 巡航速度 ÷ 最大切向加速度。路径不足以达到设定速度时，配置检查会报出所需长度和可用长度。起飞前仍检查推力、倾角、总加速度及偏航角速度。详见[数学推导](spiral_math.md)。

`controller.architecture: cascaded` 将位置控制、姿态参考和姿态控制分别实现。使用 `architecture: full_state` 和 `algorithm` 选择整机控制。分环实验可直接指定 `controller.position`。加载器按所选方法读取 `controller_defaults`，再应用显式增益。注册名 `controller.kind` 由加载器生成。[CAPE 实验](cape.md)给出五个分环组合、三个整机组合及其验证范围。
