# V6 实验配置

日常运行从 [04_experiments](04_experiments/) 选入口。想复用同一个飞行任务，只改实验条件时，在这层新建 YAML 即可。

| 目录 | 负责什么 | 什么时候改 |
|---|---|---|
| [01_base](01_base/) | 仿真时钟、机体、电机和控制器的默认参数 | 修改共用的物理设置或默认增益 |
| [02_modules](02_modules/) | 轨迹、控制器选择、传感器、环境和不确定性开关 | 维护可复用的单个模块 |
| [03_tasks](03_tasks/) | 组合模块，设置起始状态、起飞流程、任务时长和专用增益 | 定义一套可复用的飞行任务 |
| [04_experiments](04_experiments/) | 选择任务、覆盖本次实验条件，也可指定批量变量 | 做一次实验或一组对照实验 |

## 同一条螺旋轨迹，为什么有多份 helix.yaml？

- [轨迹模块](02_modules/trajectories/helix.yaml)定义半径 1 m、5 圈、爬升 5 m 的参考轨迹和完成条件。[控制模块](02_modules/controllers/helix.yaml)提供这条轨迹的专用增益与限制。
- [螺旋任务](03_tasks/helix.yaml)把上述模块与 [ARL-Robot-1 的悬停任务](03_tasks/arl_robot_1.yaml)组合，设置从地面起转 2 s、垂直起飞、跟踪螺旋和终点悬停。直接运行任务层会沿用旧版参数，包括起转结束后的 OU 随机外力。
- [螺旋实验](04_experiments/helix.yaml)继承螺旋任务，选择位置 PID 和几何姿态控制，默认关闭不确定性，保留传感器采样与仿真真值反馈。

任务回答“飞什么、怎么飞”，实验回答“选哪个任务、在什么条件下跑、比较什么”。为了复现旧实验，任务文件也可以单独运行，并保留原来的工况。现有 [batch.yaml](04_experiments/batch.yaml) 用悬停任务比较两组位置增益。

[五种位置环](04_experiments/cape_cascaded.yaml)和[三种整机控制](04_experiments/cape_full_state.yaml)是交给 `batch.py` 的两份批量配置。[控制方法和实验步骤](../docs/cape.md)说明了如何更换轨迹。

## 示例：只改变螺旋任务的随机外力

从仓库根目录执行。第一条检查 V6 基准配置及本地模型，第二条预检两组工况，不启动仿真。

```bash
python -m isaac_drone validate --config configs/04_experiments/helix.yaml
python batch.py --config configs/04_experiments/helix.yaml --dry-run \
  --set uncertainty.enabled=true --set seeds.environment=13 \
  --grid 'uncertainty.environment.ou_force=[false,true]'
```

需要保存单个工况时，可在 `04_experiments/` 新建 `helix_ou.yaml`，内容如下。外力的幅值取自 [effects.yaml](02_modules/environment/effects.yaml)。

```yaml
extends: helix.yaml
uncertainty:
  enabled: true
  environment:
    ou_force: true
seeds:
  environment: 13
```

目录编号用于整理文件。实际加载取决于 `extends`，相对路径从当前文件所在目录解析。多个父文件从左到右合并，再应用当前文件和命令行覆盖，最后按开关处理误差参数。检查运行目录的 `config.json` 可以确认生效值。

旧版 17 条仓库内 YAML 路径在项目加载器中保留兼容。如果旧路径上已有用户文件，优先读取该文件。外部脚本若直接读取磁盘文件，请使用新路径。更多细节见[实验配置](../docs/experiments.md)和[批量运行](../docs/batch.md)。
