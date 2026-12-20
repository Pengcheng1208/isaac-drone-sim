# Isaac Drone Sim · Version6

ARL-Robot-1 四旋翼飞控实验。飞行统一使用 Isaac Sim / Isaac Lab 的 PhysX 场景。控制器、轨迹、传感器、环境与记录可以分别配置。旧版本保存在分支 `isaac-drone/Version5`。

[配置目录说明](configs/README.md) · 日常实验从 `configs/04_experiments/` 开始。

## 运行一次实验

在已配置的 Isaac Lab 环境中，从仓库根目录运行。首次使用需通过 Git LFS 取得 USD 模型。开发依赖可用 `python -m pip install -e '.[dev]'` 安装。

```bash
python -m isaac_drone validate --config configs/04_experiments/helix.yaml
python main.py --config configs/04_experiments/helix.yaml --visualizer none --livestream 0
python -m isaac_drone runs
python analyze.py
```

[圆形、圆角正方形、固定航向螺旋和三维八字](docs/trajectory_comparison.md)共用起飞和起点悬停流程，默认保持初始航向并连续飞五圈。在[轨迹配置](configs/02_modules/trajectories/)中修改 `turns` 和 `yaw_mode`。轨迹按加速、巡航、减速分别记录，结束后保持终点。只比较匀速段时，直接读取每个运行目录的 `cruise.csv`，或执行 `python -m isaac_drone compare runs/A runs/B --phase cruise`。[阶段定义和起点检查](docs/experiments.md)

螺旋任务默认沿三维路径以 3 m/s 巡航，最大切向加速度为 3 m/s²。两项都可以在实验文件里设置，时长随之计算。[五档速度对照](configs/04_experiments/helix_speed_sweep.yaml)和[参数说明](docs/experiments.md)给出了预检方法。

无界面运行会启动独立的 Isaac Sim 进程，仍会使用 GPU。省略 `--config` 默认定点悬停。新入口 `configs/04_experiments/` 默认关闭物理扰动，记录带噪声的传感器读数，控制器直接使用仿真真值。[带风螺旋示例](configs/04_experiments/helix_wind.yaml)通过风速和机身相对运动计算气动力。转速指令在当前物理步限幅生效。详见[环境实验说明](docs/experiments.md)。

## 批量和数据

```bash
python batch.py --config configs/04_experiments/batch.yaml --dry-run
python batch.py --config configs/04_experiments/batch.yaml --output runs/hold-test
python batch.py --config configs/04_experiments/batch.yaml --output runs/hold-test --resume
```

单次实验在 `runs/` 下建立独立目录，批量实验的每组数据在 `points/` 下。配置、元数据、逐步原始遥测、基础 CSV、字段说明、指标和实验摘要自动保存。默认不出图、不录视频。下列离线命令中的路径请换成实际实验目录。

```bash
python analyze.py runs/hold-test/points/00
python export.py runs/hold-test/points/00
python -m isaac_drone plot runs/hold-test/points/00
```

导出需要 h5py，绘图需要 matplotlib。压缩的 `signals.h5` 便于读取数值序列，完整记录以 `telemetry.jsonl` 为准。磁盘空间有限时可以调大 `logging.every_n_steps` 降低 CSV 频率，原始遥测仍逐步写入。

## 飞控链路

[打开 Version6 交互式飞控架构图](https://isaac-drone-v6-explorer.golden-root-3835.chatgpt.site)，查看飞控流程和实验变量溯源。目录迁移后的文件路径以仓库内的源码索引为准。

[源码分区和飞控分层](isaac_drone/README.md)列出了六个功能区、四层算法和对应的 Python 入口。分层控制器由 [cascaded.py](isaac_drone/c_flight_control/controllers/cascaded.py) 组合。整机控制接口可接入独立算法。内置轨迹包括悬停、直线、圆形、圆角正方形、螺旋和三维八字，默认使用仿真真值，传感器独立采样。可选 [15 维 ESKF 闭环](docs/eskf.md)融合带噪测量并按 GPS 采样时刻回溯。真值透传仅用于回归测试。[CAPE 五种方法与两种架构](docs/cape.md)包括五组共用姿态环的对照实验和三组整机 NMPC 实验。新增控制律为仿真原型，尚未在 Isaac Lab 中验证。对照实验使用 [ESKF](configs/04_experiments/helix_eskf.yaml) 和[同增益真值反馈](configs/04_experiments/helix_feedback.yaml)。

运行 `python -m pytest -q` 检查数值、接口和回归测试。测试目录里的简化物理模型仅用于数值回归。

## 文档

- [实验变量和旧配置复现](docs/experiments.md) · [批量运行与续跑](docs/batch.md)
- [架构和坐标系](docs/architecture.md) · [参数和扩展](docs/configuration.md) · [螺旋轨迹与时间规划](docs/spiral_math.md)
- [数据字段、单位与采样时刻](docs/telemetry.md) · [服务器运行](docs/server_runbook.md)

## Example flight

![Follow-camera view of the helix flight](docs/media/helix_follow.gif)

This is a helix flight in Isaac Sim, recorded from the follow camera on 2026-10-20. The dashed green line is the reference trajectory. The helix has a radius of 1 m, 5 turns, and a 5 m climb, and the drone reaches 5.0 m/s. The run has no disturbance and no model mismatch, the controller uses the ground-truth state, and the motor response model is off. The maximum position error is 5.4 cm and the RMS error is 2.4 cm.

![3D trajectory and top view of the same flight](docs/media/helix_trajectory_3d.png)
