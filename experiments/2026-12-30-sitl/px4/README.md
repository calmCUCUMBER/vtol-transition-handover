# PX4 复合翼前向转换与接管基线

这里复现第三章 PX4 工程的原生转换分支，检验固定翼接管后 30 s 的高度、姿态、空速和直线跟踪。只适用于隔离的软件在环仿真，不能连接真机。校准组只改升降舵和巡航油门配平，两组均未加载强化学习策略。

## 正式组结果

[逐架次指标](validation/metrics.csv) 包含全部 20 架次。[简表](validation/diagnostics.txt) 各行依次为架次、通过或未通过的检查项、最低高度、最高高度、接管后最大下降量、最后 5 s 最大高度误差、捕获起始时间、最后 5 s 最大横向偏距、真值位置最大采样间隔和空速有效率。距离单位为 m，时间单位为 s。

| 组别 | 自东向西风速 (m/s) | 全部判据通过 | 相对 10 m 的最大欠高范围 (m) | 相对接管高度的最大下降量范围 (m) | 后 30 s 最小空速裕度的最差值 (m/s) |
|---|---:|---:|---:|---:|---:|
| 工程默认配平 | 0 | 0/5 | 1.224–1.399 | 1.152–1.339 | 1.080 |
| 工程默认配平 | 4 | 0/5 | 1.209–1.437 | 1.070–1.306 | 1.031 |
| 校准配平 | 0 | 5/5 | 0.050–0.167 | 0.258–0.382 | 1.114 |
| 校准配平 | 4 | 5/5 | 0.111–0.238 | 0.198–0.347 | 1.041 |

20 次均完成转换，日志与传感器核查均通过。默认组均在高度项未达标。校准组仍有短时下沉和上冲，最高达到 10.682 m，最后 5 s 高度峰峰值最大 0.079 m。表中两列下降量的参考面和起算时刻不同，不能互换。

## 运行环境与外部依赖

正式组使用 Ubuntu 22.04.5、Python 3.10.12、NumPy 1.21.5、pymavlink 2.4.49、pyulog 1.2.3、Gazebo Sim 8.11、ROS 2 Humble、Micro XRCE-DDS Agent 2.4.3。差压进程固定使用 `/usr/bin/python3`，需能导入 `rclpy`、`px4_msgs.msg.DifferentialPressure`、`gz.transport13`、`gz.msgs10` 和 NumPy。确保 `MicroXRCEAgent`、`gz` 在 PATH 中。

PX4 构建标识为 `v1.15.2-dirty`，基于 `4817c0618a1286846116e90c6eb8919efaa013cf`。这是带研究改动的工程，原生逻辑由 `standard.cpp` 的 `update_transition_state_native_snapshot()` 执行。仅检出该提交无法获得相同的编译产物、参数或 DDS 输入接口。

设置 `CH3_PX4_ROOT` 指向包含下列目录的外部研究工程根目录。仓库不附带该工程、二进制、模型、世界生成程序或 ROS 工作区。

| 相对根目录的默认位置 | 内容 | 可选覆盖变量 |
|---|---|---|
| `PX4-Autopilot/build_spiral` | 包含 `bin/px4` 与 `etc/`，支持外置 DDS 差压输入 | `CH3_PX4_BUILD` |
| `PX4-Autopilot/Tools/simulation/gz/models` | `standard_vtol` 和配套模型资源 | — |
| `PX4-Autopilot/src/modules/vtol_att_control/standard.cpp` | 原生模式分支源码，供哈希比对 | — |
| `scripts/generate_wind_qualification_world.py` | 生成启用风场的模型和世界 | `CH3_WORLD_GENERATOR` |
| `ros2_ws/src/ca_lsc_transition/worlds/nominal_empty.sdf` | 世界模板 | `CH3_WORLD_TEMPLATE` |
| `ros2_ws/install_ca/px4_msgs` | 与该分支一致的已安装消息包 | `PX4_MSG_PREFIX` |

## 执行

在本目录运行，先将示例根目录改为绝对路径。输出目录必须尚不存在。请使用隔离的仿真主机，避免与其他实例、DDS 域或端口冲突。MAVLink 走回环地址，Gazebo 使用随机分区。按实例号 i 分配 UDP 端口 19300+i、19500+i、19600+i 和 ROS_DOMAIN_ID 60+i。为匹配记录环境，DDS 使用 `ROS_LOCALHOST_ONLY=0`，不要假定网络完全限于本机。

```bash
export CH3_PX4_ROOT="/path/to/study-project"
sha256sum -c checksums.txt
python3 check_external.py --strict
python3 reproduce.py repeat_01
python3 measure.py repeat_01
```

[check_external.py](check_external.py) 只读检查外部文件和关键命令。[参考哈希](external_sha256.json) 中前四项取自正式组清单，世界模板在整理时补录。迁移后重新编译可能改变二进制哈希，可省略 `--strict` 查看差异。缺少文件或命令仍会报错。哈希只覆盖列出的文件，不能替代接口或仿真验证。

[reproduce.py](reproduce.py) 分两批运行，第一批为工程默认配平，第二批为校准配平，分别最多并行 4 个和 5 个实例。使用 1 倍速，无风与恒定侧风各 5 次，r1 至 r5 的 Gazebo 和差压噪声种子为 831 至 835。进程调度和估计器初值会影响结果。批处理的 [screen.py](screen.py) 数值仅供快速排查，正式指标由 [measure.py](measure.py) 从新生成的 ULog 和传感器记录计算，写入 `repeat_01/metrics.csv` 以及各架次的 `trace.csv` 和 `parameters.json`。

如果已配置另一个平台，在上一级目录可运行 `python3 run_pair.py repeat_pair --seed 916`，其 PX4 部分用 6、7 号实例各跑一次校准组，对应无风与 4 m/s 侧风。这是独立复测，种子以输出的 `run.json` 为准。交付的 `validation/` 只有正式组指标和简表，不能用来重新提取 ULog。

## 控制设置和任务

- [fly.py](fly.py) 的 `base` 记录全部共同覆盖参数。两组都用 `VT_NATIVE_STOCK=1`，且 `VT_UNLD_TEST_EN`、`VT_UNLD_FB_GAIN`、`FW_HO_MODE` 均为 0。混控与转换空速阈值为 8 和 13 m/s，最低与巡航空速为 12 和 15 m/s，前推转换油门和固定翼最大油门均为 0.45。每个实例复制私有启动目录，测量时用 ULog 初始参数核对配置。
- 默认组 `project` 保留工程的 `CA_SV_CS2_TRIM=0` 和 `FW_THR_TRIM=0.25`。校准组 `calibrated` 使用 [calibrated.json](calibrated.json) 覆盖为 0.24 和 0.26。两项在预试飞后一起冻结，当前比较无法分离各自的贡献。
- 机型为 4004 standard_vtol。AUTO.MISSION 起飞至相对高度 10 m，起点航点等待 8 s，发送 DO_VTOL_TRANSITION。正北 60 m 与 1500 m 航点定义目标直线，均为 10 m 高。任务末尾 2 km 处的 VTOL_LAND 用于任务完整性检查，仿真在固定翼接管后约 31 s 结束，不覆盖降落。
- [差压传感器](sensor/README.md) 根据机体轴向地速与 ENU 恒风计算轴向相对空速，添加标准差 1 Pa 的高斯差压噪声，仅向飞控提供传感器信号。关闭内置差压模拟 `SENS_EN_ARSPDSIM=0`。20 架次共 5250 条窗口内合成样本与 ULog 差压在 20 ms 容差内匹配。该项核查只验证输入一致性。

## 指标和范围

T 为开始前向转换，H 为进入固定翼，按 `vtol_vehicle_status` 的 3 → 1 → 4 确定，并由 `vehicle_status` 交叉检查。时间按仿真秒计算。相对高度由 NED 真值位置的前 25 个 z 样本中位数减当前 z 得到。姿态判据使用估计角，`sim_*` 另列真值。空速采用 `airspeed_validated` 的校准空速。

| 窗口 | 判据 |
|---|---|
| T 前 2 s | 高度误差绝对值 ≤ 0.30 m，垂速绝对值 ≤ 0.25 m/s |
| T 至 H+30 s | `max_abs_h_all` ≤ 1 m，`loss_all` 为相对 10 m 的最大欠高，需 ≤ 0.5 m。滚转、俯仰绝对值分别 ≤ 15°、10° |
| H 至 H+30 s | `min_margin30` 为最低校准空速减 12 m/s，需 > 0。`drop30` 为 H 时高度减窗口最低高度，单独报告 |
| H+1 至 H+30 s | 4 个升力电机归一化控制量为未启用或绝对值 ≤ 0.00001 |
| H+25 至 H+30 s | 高度误差绝对值、峰峰值均 ≤ 0.30 m。滚转、俯仰峰峰值均 ≤ 2°。空速相对 15 m/s 的误差绝对值 ≤ 1 m/s |

捕获判定要求任务序号和目标直线有效，沿程在 0 至 1500 m 之间，横向偏距绝对值 ≤ 3 m，地面航迹角误差绝对值 ≤ 5°。`capture_s` 记录相对 H 首次连续满足 3 s 的起点，另要求 H+10 至 H+30 s 全程满足。飞行须保持自动任务，无失效保护、任务失败或固定翼故障。还检查日志完整性、采样间隔和差压有效性，全部条件通过时 `passed=True`。

本组接管时已接近直线，捕获时间很短，不能据此判断大偏差入航的收敛能力。结果只覆盖此机模、任务、配平和两种恒风条件，未检验阵风、变化载荷、其他航段几何或实机气动精度。
