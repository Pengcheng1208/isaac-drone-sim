# V6 源码索引

在 [configs/04_experiments](../configs/04_experiments/) 选择实验条件。程序从 [main.py](../main.py) 或 `python -m isaac_drone` 进入。以下字母表示功能分区，飞控区里的 L1 至 L4 表示控制计算的先后关系。

## 六个功能区

| 目录 | 职责 | 建议先读 |
|---|---|---|
| [A 基础设施](a_infrastructure/) | 解析命令、读取配置、查找模型，提供坐标变换和通用类型 | [cli.py](a_infrastructure/cli.py)、[config/loader.py](a_infrastructure/config/loader.py) |
| [B 实验调度](b_experiments/) | 执行单次或批量实验，安排控制更新、物理步、采样及记录 | [runner.py](b_experiments/runner.py)、[loop.py](b_experiments/loop.py) |
| [C 飞行控制](c_flight_control/) | 生成参考轨迹，计算力和力矩，分配旋翼推力 | [controllers/cascaded.py](c_flight_control/controllers/cascaded.py) |
| [D 物理仿真](d_simulation/) | 连接 Isaac Lab 和 PhysX，施加旋翼推力和风场产生的气动力 | [isaaclab/backend.py](d_simulation/isaaclab/backend.py)、[vehicle/parameters.py](d_simulation/vehicle/parameters.py) |
| [E 感知与估计](e_sensing/) | 按各自时钟生成传感器读数，选择反馈来源并计算估计误差 | [sensors/suite.py](e_sensing/sensors/suite.py)、[estimation](e_sensing/estimation/) |
| [F 数据管理](f_data/) | 记录遥测、导出 HDF5、计算指标、绘图和录制视频 | [recording/recorder.py](f_data/recording/recorder.py)、[evaluation/metrics.py](f_data/evaluation/metrics.py) |

## C 区的四层飞控

| 层 | 主要输入 | 主要输出和代码 |
|---|---|---|
| [L1 轨迹规划](c_flight_control/l1_trajectory/) | 任务、时间、初始状态及飞行限制 | 参考位置、速度、加速度、高阶导数、航向及其导数。共用 [takeoff.py](c_flight_control/l1_trajectory/takeoff.py)，支持直线、圆形、圆角正方形、螺旋和三维八字。见[轨迹数学定义](../docs/trajectory_comparison.md) |
| [L2 位置控制](c_flight_control/l2_position/) | 世界系参考状态、反馈位置和速度、积分状态 | 限幅后的世界系推力向量（N）。见 [pid.py](c_flight_control/l2_position/pid.py) |
| [L3 姿态控制](c_flight_control/l3_attitude/) | 推力向量、参考航向、当前姿态和角速度 | [reference.py](c_flight_control/l3_attitude/reference.py) 求目标姿态与总推力（N），[geometric.py](c_flight_control/l3_attitude/geometric.py) 求机体系力矩（N·m） |
| [L4 推力分配](c_flight_control/l4_allocation/) | 机体系力和力矩、分配矩阵、每桨推力上下限 | 四个旋翼的目标推力（N）、分配残差及饱和标记。见 [allocator.py](c_flight_control/l4_allocation/allocator.py) |

[controllers](c_flight_control/controllers/) 定义整机控制接口并组合 L2 和 L3。B 区的 `MotionControlLoop` 调用参考轨迹、控制器和分配器，并将分配结果反馈给控制器以限制积分增长。直接输出四桨推力的控制器可以跳过力和力矩分配，仍需遵守推力限制。

[CAPE 实验](../docs/cape.md)使用 [RISE 位置反馈](c_flight_control/l2_position/rise.py)及[两种架构共用的预测控制代码](c_flight_control/controllers/nmpc.py)。[注册表绑定](c_flight_control/controllers/cape.py)决定是否调用共用姿态环。整机 NMPC 直接给出四桨推力，跳过 L2、L3 和 L4 的分配求解。

## 从一个物理步看各区如何协作

1. B 区的 `prepare_step()` 读取状态。默认配置下，每两个物理步更新一次参考值与控制指令。其余时刻保持上次指令。
2. L4 给出目标推力。转速指令限幅后在当前步生效。D 区通过 [wind.py](d_simulation/environment/wind.py) 计算风速，[drag.py](d_simulation/environment/drag.py) 求机身气动力和力矩，[pipeline.py](d_simulation/environment/pipeline.py) 将它们交给物理后端。驱动程序调用 `driver.step()` 推进 PhysX。
3. B 区的 `finish_step()` 读取步末状态，E 区按需采样，F 区记录这一物理步。当前基准用仿真真值反馈，传感器采样独立进行。

## 路径迁移

命令行和 Python 的 `load_config()` 默认使用 [悬停实验](../configs/04_experiments/default.yaml)。包根的 `cli.py` 和 `assets.py` 保留原脚本入口，旧查看器仍可使用 `from isaac_drone.sim.isaaclab import app`。直接导入内部模块的外部脚本需要切换到上表的新路径，例如：

```python
from isaac_drone.a_infrastructure.config import DEFAULT_CONFIG, load_config
from isaac_drone.b_experiments.loop import MotionControlLoop
from isaac_drone.c_flight_control.l2_position.pid import PositionPID
```
