# Version6 实验配置

单次实验从 `configs/04_experiments/default.yaml`（定点悬停）或 `configs/04_experiments/helix.yaml`（起转、垂直起飞、螺旋上升、悬停）开始。两个入口都使用 PID 位置环、几何姿态环和仿真真值反馈，保留传感器采样，默认关闭不确定性。

在仓库根目录执行以下命令。第一行只检查配置和 USD 文件，第二行在 Isaac Lab 环境里运行无界面实验。

```bash
python -m isaac_drone validate --config configs/04_experiments/helix.yaml
python main.py --config configs/04_experiments/helix.yaml --visualizer none
```

## 速度和加速度

在 `04_experiments/` 里新建实验 YAML，或直接继承默认值。两项在合并后的螺旋配置中都必填。纯悬停没有沿程速度。

```yaml
extends: helix.yaml
trajectory:
  cruise_speed_m_s: 3.0
  max_tangential_acceleration_m_s2: 3.0
```

速度沿三维螺旋线测量，单位为 m/s。加速度限定速度大小的变化率，单位为 m/s²。即使处于匀速段，仍需向心加速度。起飞使用同一切向峰值和指定高度，改变螺旋速度不会改变起飞。起转仍由 `vehicle.launch.spin_up_s` 独立指定。

[五档速度实验](../configs/04_experiments/helix_speed_sweep.yaml)将切向峰值固定为 3 m/s²，逐档设置 1 至 5 m/s。需要联合扫描时，在第二个列表填多个值。预检命令如下。

```bash
python batch.py --config configs/04_experiments/helix_speed_sweep.yaml --dry-run
```

### 默认值的依据

采用半径 1 m、5 圈、爬升 5 m 的螺旋，使用默认 PID、几何姿态环、真值反馈和无风 CPU 合成刚体。用最高测试速度 5 m/s 检查匀速窗口。表中误差仅统计螺旋段的位置误差，力矩取标称前馈采样的最大模长。

| 切向峰值 (m/s²) | 匀速时间 (s) | 位置 RMS (cm) | 峰值力矩 (N·m) |
|---:|---:|---:|---:|
| 2.0 | 0.21 | 2.57 | 0.0418 |
| 2.5 | 1.44 | 2.76 | 0.0418 |
| 3.0 | 2.26 | 2.91 | 0.0418 |
| 4.0 | 3.29 | 3.10 | 0.0558 |

在这组候选值中，3 m/s² 能在 5 m/s 时保留超过两秒的匀速数据，同时比 4 m/s² 需要的峰值力矩小。5 m/s 时单桨标称峰值推力已接近上限的 91.4%，因此日常默认速度选 3 m/s，此时单桨标称峰值约为上限的 45.8%。这些数值只适用于本次合成模型对照，尚待 Isaac Lab 验证。

运行前用 `validate` 查看 `reference_timing`。每次运行的 `config.json` 和 `README.md` 都记录两个参数，`metadata.json` 的 `trajectory_feasibility.timing.phases` 记录各段时长。更换速度会改变实验时长，对比跟踪误差时建议使用同一阶段的指标。

## 只改变一项

[带风螺旋](../configs/04_experiments/helix_wind.yaml)与无风实验共用参考轨迹。起转 2 s 结束后，世界 X 轴出现 OU 湍流。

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

`extends` 支持一个路径或一组路径，按文件所在目录解析。列表从左到右合并，最后应用当前文件与命令行覆盖值。映射逐层合并，列表整体替换。改变 `kind` 会替换该模块全部参数。例如从 `hold` 切换到 `helix` 时，不会继承悬停目标。

| 路径（相对 configs/） | 负责的参数 |
|---|---|
| `01_base/simulation.yaml` | 仿真步长、控制间隔、场景、记录与视频 |
| `01_base/drone/arl_robot_1.yaml` | USD、初始条件、螺旋桨和电机、分配器、失配比例 |
| `02_modules/controllers/cascaded.yaml` | 分层控制选择。默认使用 `position: pid` 配合 `attitude: geometric` |
| `01_base/controllers/geometric.yaml`、`02_modules/controllers/helix.yaml` | 默认增益和限制、螺旋任务专用覆盖值 |
| `02_modules/trajectories/hold.yaml`、`02_modules/trajectories/helix.yaml` | 参考轨迹与任务完成判据 |
| `02_modules/sensors/pixhawk.yaml` | 采样频率、安装位置、误差幅值、延迟与反馈选择 |
| `02_modules/environment/effects.yaml`、`wind_demo.yaml` | 风速分布与机身气动参数、未标定的演示值 |
| `02_modules/uncertainty/switches.yaml` | 不确定性总开关、分项开关、独立种子 |

## 开关的生效规则

仅当 `uncertainty.enabled` 和相应分项均为 `true` 时，系统才会采用该项配置值。每次加载都从原始 YAML 重新解析，开关关闭不会改写文件。目录中的 `config.json` 保存本次实际生效的参数。修改实验时请从 YAML 入口重新加载，避免从已置零的记录反推原始参数。

- **模型失配**。使用 `uncertainty.model` 中的质量、三轴惯量、推力系数和反扭矩比例开关。关闭时相应比例为 1。开启时需在 `model_mismatch` 指定希望测试的比例。
- **旋翼推力**。转速在当前物理步限幅生效，零指令立即停转。`uncertainty.actuator.thrust_coefficient` 控制推力系数采样。地面起飞的平滑起转由 `vehicle.launch.spin_up_s` 指定。
- **测量**。`uncertainty.sensors` 中的传感器分项选择各自静态误差、量化与白噪声，GPS 分项还包括位置相关噪声。`bias_drift` 单独控制三轴传感器和气压计的漂移，`vibration` 控制 IMU 振动，`measurement_delay` 控制各通道延迟。开关不改变采样和安装位置。真值反馈下，改变测量误差只影响记录的传感器读数。正式实验使用 `estimation.mode: truth` 和 `kind: null`。旧版真值配置中的 `kind: passthrough` 会被忽略。透传实现只在测试中加载。融合算法接入前，`shadow` 和 `closed_loop` 配置会在启动仿真前报错。
- **环境**。`uncertainty.environment.wind` 联动风场和机身阻力。OU 随机过程只生成风速。每个物理步根据机体相对空气速度求一次力和力矩，直接传到物理后端。控制器通过状态反馈感知运动变化。
- **随机种子**。Isaac 初始化和电机参数采样使用 `seeds.actuator`，外界扰动使用 `seeds.environment`，传感器误差使用 `seeds.sensors`。留空时继承 `simulation.seed`。做配对实验时可固定电机和环境种子，仅改变传感器种子。

## 复现实验

原有的独立随机外力、旋翼风和电机延迟参数已移除。旧螺旋配置还需删除 `takeoff_duration_s`、`helix_duration_s`、`thrust_utilization`，继承或填写上面的两个参数，并将 `simulation.duration_s` 设为 `null` 以自动计算仿真时长。要复现旧实验，请使用对应提交。

## 时间规划与控制方式

九次多项式用于速度过渡，两端的一至四阶导数为零。加减速各需 (315/128) × 巡航速度 ÷ 最大切向加速度。路径不足以达到设定速度时，配置检查会报出所需长度和可用长度。起飞前仍检查推力、倾角、总加速度及偏航角速度。详见[数学推导](spiral_math.md)。

`controller.architecture: cascaded` 将位置控制、姿态参考和姿态控制分别实现。使用 `architecture: full_state` 和 `algorithm` 选择整机控制。通过 YAML 继承旧控制器时，同时将 `kind` 写成新注册名，以便整体替换旧增益。批量对照可用整个 `controller` 映射作为变量。[CAPE 实验](cape.md)给出五个分环组合、三个整机组合及其验证范围。
