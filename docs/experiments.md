# Version6 实验配置

单次实验从 `configs/04_experiments/default.yaml`（定点悬停）或 `configs/04_experiments/helix.yaml`（起转、垂直起飞、螺旋上升、悬停）开始。两个入口都使用 PID 位置环、几何姿态环和仿真真值反馈，保留传感器采样，默认关闭不确定性。

在仓库根目录执行以下命令。第一行只检查配置和 USD 文件，第二行在 Isaac Lab 环境里运行无界面实验。

```bash
python -m isaac_drone validate --config configs/04_experiments/helix.yaml
python main.py --config configs/04_experiments/helix.yaml --visualizer none
```

## 只改变一项

例如，在螺旋任务中只打开 OU 随机外力，并且固定环境种子。起转的前 2 秒没有外力。

```bash
python main.py --config configs/04_experiments/helix.yaml --visualizer none \
    --set uncertainty.enabled=true \
    --set uncertainty.environment.ou_force=true \
    --set 'effects.ou_wrench.force_std_w_n=[0.5,0.5,0.5]' \
    --set seeds.environment=13
```

如需复用同一工况，可在 `configs/04_experiments/` 新建一个 YAML 文件。下面的例子只修改质量失配，仿真质量是控制器和规划器标称质量的 1.1 倍。

```yaml
extends: helix.yaml
uncertainty:
  enabled: true
  model:
    mass: true
model_mismatch:
  mass_ratio: 1.1
```

质量失配沿用已有实现，保留实际机体，调整模型参数。最短时间规划也会读取模型参数。比较同一条参考轨迹时，应保持起始状态、几何和各段时长一致，并核对运行记录中的参考序列。

用同一组参数对照 OU 外力的开关效果，可以先验证两组实验。去掉 `--dry-run` 后再运行。

```bash
python batch.py --config configs/04_experiments/helix.yaml --dry-run \
    --set uncertainty.enabled=true --grid 'uncertainty.environment.ou_force=[false,true]'
```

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
| `02_modules/environment/effects.yaml` | OU、风场和其他外力模型的参数 |
| `02_modules/uncertainty/switches.yaml` | 不确定性总开关、分项开关、独立种子 |

## 开关的生效规则

仅当 `uncertainty.enabled` 和相应分项均为 `true` 时，系统才会采用该项配置值。每次加载都从原始 YAML 重新解析，开关关闭不会改写文件。目录中的 `config.json` 保存本次实际生效的参数。修改实验时请从 YAML 入口重新加载，避免从已置零的记录反推原始参数。

- **模型失配**。使用 `uncertainty.model` 中的质量、三轴惯量、推力系数和反扭矩比例开关。关闭时相应比例为 1。开启时需在 `model_mismatch` 指定希望测试的比例。
- **电机**。`uncertainty.actuator.thrust_coefficient` 选择实际每桨推力系数是否在给定区间采样。关闭时使用区间中点，默认 0.00001376312 N/(转/秒)²。`motor_time_constant` 关闭时采用区间上限，默认加速 0.08 s、减速 0.005 s，与原有规划所用上限相同。这些数值为仿真设定。是否启用电机响应滞后仍取决于 `vehicle.motor_model_enabled`。
- **测量**。`uncertainty.sensors` 中的传感器分项选择各自静态误差、量化与白噪声，GPS 分项还包括位置相关噪声。`bias_drift` 单独控制三轴传感器和气压计的漂移，`vibration` 控制 IMU 振动，`measurement_delay` 控制各通道延迟。开关不改变采样和安装位置。真值反馈下，改变测量误差只影响记录的传感器读数。正式实验使用 `estimation.mode: truth` 和 `kind: null`。旧版真值配置中的 `kind: passthrough` 会被忽略。透传实现只在测试中加载。融合算法接入前，`shadow` 和 `closed_loop` 配置会在启动仿真前报错。
- **环境**。`uncertainty.environment.ou_force` 和 `ou_torque` 各自控制 OU 外力和外力矩。默认力矩均值和标准差都是零，测试力矩时需给出幅值。启用其他风模型时仍需填写风速、作用模型和系数。V6 开关决定模型是否加载，`effects` 提供其参数。
- **随机种子**。Isaac 初始化和电机参数采样使用 `seeds.actuator`，外界扰动使用 `seeds.environment`，传感器误差使用 `seeds.sensors`。留空时继承 `simulation.seed`。做配对实验时可固定电机和环境种子，仅改变传感器种子。

## 复现实验

显式选择 `configs/03_tasks/arl_robot_1.yaml`、`configs/03_tasks/helix.yaml`、`configs/03_tasks/helix_moderate.yaml` 或 `configs/03_tasks/helix_rotor_wind.yaml` 可以沿用 Version5 的数值配置。旧入口不含 `uncertainty` 段，原有 `effects.*.enabled`、传感器误差与电机采样设置会直接生效。Python 中 `load_config()` 沿用旧版悬停设置，`load_config(EXPERIMENT_CONFIG)` 使用 V6 悬停配置。

## 时间规划与控制方式

在 `trajectory` 中修改半径、圈数、爬升高度和时长即可复用轨迹。时长留为 `null` 时规划器按约束自动选取时长，螺旋段可包含匀速巡航。给定固定时长时，九次多项式让两端的一至四阶导数为零，避免在起止点引入速度、加速度、加加速度和四阶导数的突变。这里使用固定解析公式，不需要从飞行数据拟合参数。

`controller.architecture: cascaded` 将位置控制、姿态参考和姿态控制分别实现。使用 `architecture: full_state` 和 `algorithm` 选择整机控制。通过 YAML 继承旧控制器时，同时将 `kind` 写成新注册名，以便整体替换旧增益。批量对照可用整个 `controller` 映射作为变量。[CAPE 实验](cape.md)给出五个分环组合、三个整机组合及其验证范围。
