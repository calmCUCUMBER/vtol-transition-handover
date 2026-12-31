# PX4 SITL 侧风差压传感器

仅用于带 VT_NATIVE_STOCK 原生转换开关、订阅 differential_pressure 的本地 PX4 build_spiral。由上级飞行脚本搭建独立的 Gazebo 分区、DDS 域、Agent 和模型名。静风和恒定侧风使用同一传感器，保持 SENS_EN_ARSPDSIM=0，避免两套差压源竞争。ROS_LOCALHOST_ONLY 在该机的 Agent 组合中取 0，仍须使用独立 ROS_DOMAIN_ID、PX4_UXRCE_DDS_PORT、实例前缀和 GZ_PARTITION。不得将这些测试连接实机。

- 模型安装 Gazebo Sim 8 的 OdometryPublisher 插件，发布三维机体里程计至 `/model/<模型名>/odometry_gt`，请求频率 100 Hz。插件按仿真步长采样，实际间隔取决于离散步长。传感器每隔至少 125 ms 取一次，实测间隔常为 132 ms。
- 参照原工程 `scripts/paper_wind_pitot.py`，由姿态和 ENU 恒定风计算风在机头轴的投影，机体系前向速度减去此投影即轴向相对空速。用世界 z 坐标估算标准大气密度，带符号动压为 0.5 ρ u |u|，叠加标准差 1 Pa 的高斯噪声。不支持阵风和随时间变化的风。
- 经 ROS 2 发布到对应实例的 `/px4_i/fmu/in/differential_pressure`，两个时间戳均使用 Gazebo 采样时刻。只有压力与温度等传感器字段进入飞控，无外部控制指令。Gazebo 真值仅用于合成和记录。
- `pitot.ready` 意味着有 DDS 订阅者时已连续发送至少 5 次。飞控实际摄取的数据、有效性及切换必须由 ULog 复核。`pitot_sensor.csv` 按仿真时间记录整个观测流。
- 在上层 px4 目录运行 `python3 sensor/audit.py <飞行目录> [<飞行目录> ...]`。只传入已完成连续接管的外置差压飞行。窗口从 vtol_vehicle_status 首次为 1 至首次固定翼状态 4 后 30 秒。表格比较按 float32 舍入后与 ULog 数值一致且时间差在 20 ms 内的差压条数、最大采样间隔、空速源有效率及差压噪声。利用独立的 NED 姿态和对地速度记录与配置风矢量重算机头轴相对空速，核查速度投影符号。该核查无法单独证明风场气动力模型的精度。
