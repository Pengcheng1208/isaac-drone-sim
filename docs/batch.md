# Isaac Sim 批量实验

在项目根目录执行。先展开并校验所有配置，预览前五组。预览不启动 Isaac Sim，也不创建实验目录。

```bash
python batch.py --config configs/04_experiments/batch.yaml --dry-run
```

样例以悬停为基准，比较两组位置增益。`base` 路径相对于该批量配置文件。`variables` 中的键沿用单次实验的 `--set` 路径，每个键后列出候选值，多项取笛卡尔积。

```yaml
base: default.yaml
variables:
  controller.position_kp:
    - [4.0, 4.0, 2.5]
    - [3.0, 3.0, 2.5]
```

在 Isaac Lab 环境中执行。默认串行，每组启动独立的无界面 Isaac Sim 进程，不自动出图。按需传入 `--figures`。如果需要并行，可显式指定 `--workers 2` 等值，请考虑同一设备上多个进程的显存占用。

```bash
python batch.py --config configs/04_experiments/batch.yaml --output runs/hold-test
python batch.py --config configs/04_experiments/batch.yaml --output runs/hold-test --resume
```

也可以直接向单次实验配置传入 `--grid`。例如对两组增益分别测试三个环境随机种子，显式开启 OU 外力，预览六组实验。

```bash
python -m isaac_drone sweep --config configs/04_experiments/helix.yaml \
  --set uncertainty.enabled=true --set uncertainty.environment.ou_force=true \
  --grid 'controller.position_kp=[[20,20,16],[18,18,16]]' \
  --grid 'seeds.environment=[0,1,2]' --dry-run
```

`--set` 与 `--device` 提供批次公共设置，网格变量最后生效。更改传感器误差前先检查反馈来源。使用真值反馈时，测量误差影响记录的传感器数据，但不会改变控制器输入。

## 文件管理

- `base/` 保存展开继承关系后的基础配置快照。所有进程读取同一份快照。
- `manifest.csv` 在首个进程启动前保存各组编号、实验变量和生效配置的 SHA-256。
- `points/00/` 等目录与单次运行输出一致。即使某组失败，下一组仍会继续。
- `summary.csv`、`summary.json`、`summary.md` 在批次结束后汇总。成功实验优先，默认按全程位置均方根误差升序排列。可以用 `--rank helix.position_error_rms_m` 指定飞行阶段。
- `--resume` 要求显式指定相同的 `--output` 和实验设置。仅跳过遥测结束事件与指标一致且成功的实验。失败或中断的记录保留，重试会写入 `points/00_2/` 等新目录。更改配置或变量组合时使用新的目录。

批次结束时，只要有实验未成功，命令就会返回退出码 2。预览只校验配置，物理可行性仍由每次 Isaac Sim 启动后的场景和机体检查决定。
