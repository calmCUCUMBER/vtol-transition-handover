# ArduPilot QuadPlane 前向转换与固定翼接管

在内置 `quadplane` 机模上比较原生飞控的示例默认参数与固定校准参数。实验未使用强化学习。仅供本机软件在环仿真，参数未经实机验证。

## 已保存的结果

[正式验证](validation/metrics.csv) 每组 5 次，共 20 次有效试验。表中为各组均值。[分组范围](validation/range.txt) 依次列出最小值、均值和最大值。

| 参数组 | 侧风 (m/s) | 转换时间 (s) | 交接高度 (m) | 交接空速 (m/s) | 接管后最大下偏 (m) | 通过筛查 |
|---|---:|---:|---:|---:|---:|---:|
| 默认 | 0 | 9.373 | 11.137 | 23.982 | 2.272 | 0/5 |
| 校准 | 0 | 9.147 | 10.259 | 26.006 | 0.222 | 5/5 |
| 默认 | 4 | 9.245 | 11.144 | 24.103 | 2.148 | 0/5 |
| 校准 | 4 | 8.969 | 10.322 | 26.133 | 0.142 | 5/5 |

默认组均完成转换，但高度下偏超限。校准后下偏减小，交接空速高于巡航目标约 1 m/s。正式验证设定 14 倍速，实际倍率受计算负载影响。[1 倍速复核](realtime/metrics.csv) 仅复跑校准组两种风况的 r3，均通过筛查，未并入正式统计。[配对结果](realtime/matched.csv) 含实际倍率中位数与最长采样间隔。每种风况一次复核不足以证明两种倍率等效。

## 工况与统计口径

- QLOITER 起飞，估计高度距 10 m 小于 0.30 m 且垂速绝对值小于 0.25 m/s，持续等待后切 AUTO。r1 至 r5 分别等待 3.5、4、4.5、5、5.5 s，每次独立启动。航线从起飞点向正北延伸 1.5 km，首航点接受半径 15 m，巡航空速 25 m/s。风向设为 90°，风速为 0 或 4 m/s。初始位置接近航线，结果不覆盖大偏差入航或阵风。
- [校准参数](calibrated.parm) 联合调整了 `TRIM_THROTTLE` 45 → 65、`TECS_SPDWEIGHT` 1 → 0.2、`TECS_PTCH_DAMP` 0.3 → 0.8、`TECS_TIME_CONST` 5 → 3 和 `PTCH_TRIM_DEG` 0 → −1.5。两组 `Q_TRANSITION_MS` 均为 5000。筛选和验证采用相同风况。
- `transition_s` 为日志中 `Transition started` 至 `Transition done` 的仿真时间。后者为零时刻，交接值取其后首个 SIM2 样本。高度取起飞前 25 个 SIM2.PD 样本的中位值减去当前 PD，空速和姿态取 ARSP、ATT 插值。接管后 30 s 内，`loss30` 为 10 m 减最低高度并截断至非负，`drop30` 为交接高度减最低高度。
- `passed` 是本次工程筛查结果。从转换开始到接管后 30 s，目标下偏须 ≤ 0.5 m，绝对高度误差 ≤ 1 m。航段内横向偏距 ≤ 3 m 且地面航迹角误差 ≤ 5° 持续 3 s 才算捕获，接管后第 10–30 s 须始终满足。其余空速、姿态、末 5 s 波动、旋翼和模式判据见 [measure.py](measure.py)。
- 正式试跑共 21 次。校准无风 r5 的一次 SIM2 采样间隔达 0.19992 s，超过 0.1 s 上限，按原设置重跑。原始 BIN、单次飞行文件、筛选记录及固件未上传，仓库内可直接复核汇总，重算轨迹需本地复跑。

## 本地复现

原环境使用 Linux、Python 3.10.12、numpy 1.21.5 和 pymavlink 2.4.49。可选绘图使用 matplotlib 3.5.1 和 Noto Sans CJK 字体。另备 [ArduPilot 源码及子模块](https://github.com/ArduPilot/ardupilot/tree/7a42a0819410c84646fed96b80cf532a51b8b6b6)，版本为 ArduPlane V4.8.0-dev，提交 `7a42a0819410c84646fed96b80cf532a51b8b6b6`。按该版本安装构建依赖，在源码根目录执行 `./waf configure --board sitl` 和 `./waf plane`。默认参数直接读取该源码树中的 `Tools/autotest/default_params/quadplane.parm`。

在本目录执行以下命令，将示例路径替换为本机源码根目录。外部校验文件记录原始固件和默认参数的 SHA-256。重新编译的固件可能因工具链等因素产生不同哈希，应记录差异。

```bash
export ARDUPILOT_ROOT=/path/to/ardupilot
sha256sum -c checksums.txt
python3 summarize.py validation
manifest="$PWD/ardupilot.sha256"
(cd "$ARDUPILOT_ROOT" && sha256sum -c "$manifest")
```

复跑时确保本机 TCP 21610、21620、21630、21640 等 SITL 端口空闲，依次运行两批试验。使用绝对路径指向新的结果目录，保留原有汇总。正式批次启动 4 个并行实例，1 倍速批次启动 2 个。

```bash
work="$(mktemp -d)"
echo "$work"
python3 reproduce.py "$work/validation"
python3 summarize.py "$work/validation" > "$work/validation/range.txt"
python3 realtime_check.py "$work/realtime"
python3 compare_speed.py "$work/realtime" "$work/validation"
# 可选，依赖本地复跑生成的轨迹
python3 plot.py "$work/validation"
```
