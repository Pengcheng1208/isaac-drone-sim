# V6 实验配置

日常运行从 [04_experiments](04_experiments/) 选入口。想复用同一个飞行任务，只改实验条件时，在这层新建 YAML 即可。

| 目录 | 负责什么 | 什么时候改 |
|---|---|---|
| [01_base](01_base/) | 仿真时钟、机体、电机和控制器的默认参数 | 修改共用的物理设置或默认增益 |
| [02_modules](02_modules/) | 轨迹、控制器选择、传感器、环境和不确定性开关 | 维护可复用的单个模块 |
| [03_tasks](03_tasks/) | 组合模块，设置起始状态、起飞流程、轨迹和完成判据 | 定义一套可复用的飞行任务 |
| [04_experiments](04_experiments/) | 选择任务、覆盖本次实验条件，也可指定批量变量 | 做一次实验或一组对照实验 |

## 默认入口与控制器

命令行省略 `--config` 或在 Python 中调用 `load_config()`，都会读取 [default.yaml](04_experiments/default.yaml)。它使用 [hold.yaml](03_tasks/hold.yaml) 从空中定点悬停。六个任务共用 [base.yaml](03_tasks/base.yaml)，该文件只组合基础模块，运行时请选具体任务或实验。

- [cascaded.yaml](02_modules/controllers/cascaded.yaml) 选择位置 PID 和几何姿态环。[geometric.yaml](01_base/controllers/geometric.yaml) 中的 `controller_defaults.pid` 和 `controller_defaults.geometric` 分别提供两环增益。单次调参可用 `--set 'controller.position_kp=[5,5,8]'`。
- [cape.yaml](01_base/controllers/cape.yaml) 提供 RISE 和三种 NMPC 的初值。用 `--set controller.position=rise` 切换位置环，或用 `--set 'controller={architecture: full_state, algorithm: nominal_nmpc}'` 选择整机控制。加载器只将选中方法的参数写入生效配置，自动计算 `controller.kind`。
- [flight_limits.yaml](02_modules/controllers/flight_limits.yaml) 将五个运动任务的最大倾角和偏航角速度设为 80° 和 360°/s。悬停沿用基础值 60° 和 60°/s。
- 地面起飞时，`effects.wind.start_time_s: null` 表示在电机起转结束后起风，默认 2 s。填入数字可按仿真时钟单独指定起风时刻，包括 0 s。

## 固定航向的四轨迹对照

单次入口分别为 [circle.yaml](04_experiments/circle.yaml)、[square.yaml](04_experiments/square.yaml)、[helix.yaml](04_experiments/helix.yaml)、[figure_eight.yaml](04_experiments/figure_eight.yaml)。默认连续飞五圈，保持初始航向。每个入口都附有可取消注释的实验模板。参见[数学定义、运行命令与参考速率校验](../docs/trajectory_comparison.md)。

### 在哪里改参数

改 [02_modules/trajectories](02_modules/trajectories/) 下的同名文件会改变所有继承该轨迹的实验。只想修改本次条件时，在 `04_experiments` 下对应 YAML 中保留 `extends` 并覆盖所需的 `trajectory` 字段。

| 轨迹模块 | 几何字段 |
|---|---|
| [圆形](02_modules/trajectories/circle.yaml) | `radius_m`、`path_rotation_rad` |
| [圆角正方形](02_modules/trajectories/square.yaml) | `side_m`、`corner_setback_m`、`path_rotation_rad` |
| [三维八字](02_modules/trajectories/figure_eight.yaml) | `x_amplitude_m`、`y_amplitude_m`、`height_m`、`path_rotation_rad` |
| [螺旋](02_modules/trajectories/helix.yaml) | `radius_m`、`climb_height_m`、`initial_phase_rad` |

四种共用 `turns`、`yaw_mode`、`yaw_offset_rad`、`cruise_speed_m_s` 和 `max_tangential_acceleration_m_s2`。角度单位为弧度。起飞高度、起点悬停和放行条件集中在 [takeoff.yaml](02_modules/trajectories/takeoff.yaml)。

## 运动任务共用的起点和终点

| 模块 | 用途 |
|---|---|
| [ground_launch.yaml](02_modules/trajectories/ground_launch.yaml) | 地面放置、起转、风场起始时间和自动仿真时长 |
| [takeoff.yaml](02_modules/trajectories/takeoff.yaml) | 垂直起飞高度、独立起飞加速度、起点悬停时长和放行条件 |
| [各轨迹的几何与速度参数](02_modules/trajectories/) | 从起点悬停状态出发，按各自的几何路径加速、巡航和减速 |
| [completion.yaml](02_modules/trajectories/completion.yaml) | 终点悬停成功条件和超时判据 |

各轨迹的 PID 实验以及真值和 ESKF 对照组共用[默认位置 PID](01_base/controllers/geometric.yaml)。修改运动段速度或切向加速度不会改变起飞时序。

## 同一条螺旋轨迹，为什么有多份 helix.yaml？

- [轨迹模块](02_modules/trajectories/helix.yaml)定义半径 1 m、5 圈、爬升 5 m 的参考轨迹，继承起飞和完成条件。
- [螺旋任务](03_tasks/helix.yaml)配置地面起转、起飞、螺旋和终点悬停。直接运行任务层会使用任务的传感器误差。单桨随机偏差需通过实验开关启用。
- [螺旋实验](04_experiments/helix.yaml)继承螺旋任务，沿用位置 PID 和几何姿态控制，默认关闭物理扰动，记录带噪声的测量数据，飞控使用仿真真值。

任务回答“飞什么、怎么飞”，实验回答“选哪个任务、在什么条件下跑、比较什么”。具体任务也可以单独运行。现有 [batch.yaml](04_experiments/batch.yaml) 用悬停任务比较两组位置增益。

[五种位置环](04_experiments/cape_cascaded.yaml)和[三种整机控制](04_experiments/cape_full_state.yaml)是交给 `batch.py` 的两份批量配置。[控制方法和实验步骤](../docs/cape.md)说明了如何更换轨迹。

## 传感器与反馈来源

[传感器配置](02_modules/sensors/pixhawk.yaml)包含五路测量的固有误差、采样延迟和随机种子。`sensors.enabled` 决定是否采样。`estimation.mode` 决定飞控读取的状态。使用 `truth` 可以在记录带噪读数的同时直接用真值控制。`closed_loop` 可继承 [eskf.yaml](02_modules/estimation/eskf.yaml)，用 IMU 预测并按采样时间融合磁力计、气压计和 GPS。对照实验见 [helix_eskf.yaml](04_experiments/helix_eskf.yaml) 与 [helix.yaml](04_experiments/helix.yaml)。

[物理不确定性开关](02_modules/uncertainty/switches.yaml)只控制模型失配、执行器偏差和环境扰动。`seeds.sensors` 仍可在实验层覆盖。

## 速度对照实验

[2 m/s 螺旋](04_experiments/helix_moderate.yaml)直接继承螺旋任务，只覆盖巡航速度。它保留任务层的电机参数范围，默认没有启用任何单桨偏差。

[轨迹模块](02_modules/trajectories/helix.yaml)提供 `cruise_speed_m_s: 3.0` 与 `max_tangential_acceleration_m_s2: 3.0`。每次加载螺旋实验时都校验两项，可继承或在实验的 `trajectory` 下覆盖。起飞和螺旋段时长自动计算。纯悬停不需要这两个参数。

[批量速度实验](04_experiments/helix_speed_sweep.yaml)默认固定切向峰值 3 m/s²，遍历 1 到 5 m/s。修改第二个列表即可把加速度也作为实验变量。

```bash
python batch.py --config configs/04_experiments/helix_speed_sweep.yaml --dry-run
```

## 质心偏移对照实验

[质心失配示例](04_experiments/helix_com.yaml)在标准螺旋任务上仅开启质心失配。`com_offset_b_m` 按机体坐标系 XYZ 给出实际质心减去标称质心，单位为米。示例中飞控使用的质心比实际质心沿机体 X 轴少 2 mm。物理机体不变。

```bash
python batch.py --config configs/04_experiments/helix_com.yaml --dry-run --grid 'uncertainty.model.center_of_mass=[false,true]'
```

## 电机推力对照实验

[电机偏差示例](04_experiments/helix_motor.yaml)同时开启统一系数 0.95 和单桨独立偏差 ±5%。在同一个随机种子下，预检两项分别关闭、分别启用及同时启用的四组组合。

```bash
python batch.py --config configs/04_experiments/helix_motor.yaml --dry-run --grid 'uncertainty.model.thrust_coefficient=[false,true]' --grid 'uncertainty.actuator.thrust_coefficient=[false,true]'
```

## 风场对照实验

[带风螺旋实验](04_experiments/helix_wind.yaml)沿用相同的速度与切向加速度，采用[示例气动参数](02_modules/environment/wind_demo.yaml)。模型失配仍然关闭，传感器沿用相同的噪声参数。下列命令预检同一轨迹的两种环境条件。

```bash
python batch.py --config configs/04_experiments/helix_wind.yaml --dry-run --grid 'uncertainty.environment.wind=[false,true]'
```


目录编号用于整理文件。实际加载取决于 `extends`，相对路径从当前文件所在目录解析。多个父文件从左到右合并，再应用当前文件和命令行覆盖，最后按开关处理误差参数。检查运行目录的 `config.json` 可以确认生效值。

加载器只读取实际存在的路径。复现历史实验请检出对应提交。详见[实验配置](../docs/experiments.md)和[批量运行](../docs/batch.md)。
