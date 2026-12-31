# 2026-12-30 前向转换与固定翼接管基线

本批比较同一机模在两种固定参数配置下的表现。实验沿正北 1.5 km 直线航段飞行，目标相对高度为 10 m，采用无风及自东向西 4 m/s 恒风。未加载学习控制器。

## 参数、脚本和记录

| 内容 | 文件与口径 |
|---|---|
| ArduPilot | [说明](ap/README.md)、[参数覆盖](ap/calibrated.parm)、[任务](ap/simulate.py)、[评估](ap/measure.py)、[20 次正式飞行](ap/validation/metrics.csv) |
| PX4 | [说明与依赖](px4/README.md)、[参数覆盖](px4/calibrated.json)、[任务](px4/fly.py)、[差压输入](px4/sensor/README.md)、[评估](px4/measure.py)、[20 次正式飞行](px4/validation/metrics.csv) |
| 参数快照 | [各组关键参数](public/parameters_by_group.json) 来自每架次实际飞控参数，逐项核对同一组的 10 次记录 |
| 正式汇总 | [40 次飞行](all_runs.csv) 用平台和架次联合索引。[8 组统计](summary.csv) 包含各指标最小值、平均值与最大值 |
| 飞行响应 | [1,540 行分组时序](public/mean_response.csv) 包括相对固定翼接管时刻的平均高度、空速、滚转角、俯仰角及高度范围，每 0.2 s 一点。ArduPilot 从 −10 s 开始，PX4 从 −7 s 开始，均止于 29.8 s |
| 无风详例 | ArduPilot [10 次对照](no_wind/wind0_metrics.csv)、[5 次校准飞行的切换事件](no_wind/transition_events.csv)、[校准前后高度曲线](no_wind/height_comparison.png) |
| 额外检查 | [ArduPilot 两次倍率复核](ap/realtime/matched.csv) 和配对复测的 [ArduPilot](paired_check/ap/metrics.csv)、[PX4](paired_check/px4/metrics.csv) 各两次均通过，单独统计 |
| 瞬态 | [transient.csv](transient.csv) 包含 40 次正式飞行和 2 次 ArduPilot 倍率复核，按 group 字段区分，不含配对复测 |

## 如何解释高度变化

`loss30` 表示目标高度 10 m 减去接管后 30 s 内的最低高度，负值记为零。`drop30` 从交接时的实际高度算起。`post_max_decline_m` 则是在整个观察窗口内，从任一高点到其后低点的最大回落。三者的起算高度可能不同。统计以原始时间轴为准，绘图重采样可能略过瞬时极值。

下图选用无风校准组中下偏最大的 ArduPilot 第 3 次飞行。飞控在 37.188 s 进入 AUTO，37.191 s 开始转换，46.284 s 确认固定翼接管。交接高度 10.270 m，接管后最低 9.751 m。因此最大下偏为 0.249 m，从交接高度下降了 0.519 m。切换判据与空速传感器插值的口径见[事件表](no_wind/transition_events.csv)。

![ArduPilot 无风校准第 3 次飞行的空速、高度和俯仰角](no_wind/r3_response.png)

[两平台校准后的姿态、空速及航迹曲线](calibrated.png) 显示了两种风况的均值和实测范围。两组均存在短时扰动。本批实验只检查转换及近直线接管，未验证阵风、大偏差入航、着陆或实机性能。

## 复核与本地复跑

以下命令从本目录执行。前两条只读取公开汇总。两份哈希清单对应发布时的平台脚本和摘要。

```bash
python3 verify.py
python3 stats.py
(cd ap && sha256sum -c checksums.txt)
(cd px4 && sha256sum -c checksums.txt)
```

复跑前按 [ArduPilot 说明](ap/README.md) 和 [PX4 说明](px4/README.md) 配置依赖和各自的环境变量。脚本运行在隔离的仿真环境中。ArduPilot 的默认参数来自对应版本的源码树。PX4 使用研究分支与自定义传感器，公开仓库未分发它依赖的固件、模型、世界生成器或 ROS 工作区。已有本地环境时，下列命令可将新结果写入独立目录，避免混入归档。

```bash
set -e
base="$PWD"
work="$(mktemp -d)"
mkdir "$work/ap" "$work/px4"
echo "$work"
python3 ap/reproduce.py "$work/ap/validation"
python3 ap/realtime_check.py "$work/ap/realtime"
python3 ap/compare_speed.py "$work/ap/realtime" "$work/ap/validation"
python3 px4/reproduce.py "$work/px4/validation"
python3 px4/measure.py "$work/px4/validation"
python3 compare.py "$work"
python3 transient.py "$work"
python3 export_summary.py "$work" "$work/public"
(cd "$work" && python3 "$base/no_wind/extract.py" "$work/ap" && python3 "$base/no_wind/figures.py" "$work/ap")
```

独立配对复测可单独执行 `python3 run_pair.py /path/to/new-results --seed 916`。完整复算需要本地 BIN、ULog 及传感器记录。原始日志、工作目录、编译产物及开发筛选数据均未发布。
