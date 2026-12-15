# tb4_health_monitor

面向 **TurtleBot 4（ROS 2 Humble + Ignition Gazebo Fortress）** 的 **C++ 多传感器健康诊断与自动化故障注入验证框架**。

核心主线：**接口审计 → 标准诊断聚合 → 零侵入故障注入 → 自动化量化验收**。

## 核心特性

1. **高低频解耦架构**：传感器回调（~62 Hz）仅做轻量状态提取；`diagnostic_updater` 以 **1 Hz** 按 `STALE → ERROR → WARN → OK` 优先级发布 `/diagnostics`，经 `diagnostic_aggregator` 树形聚合输出 `/diagnostics_agg` 与 `/diagnostics_toplevel_state`。
2. **仿真时钟与 RTF 免疫**：全链路启用 `use_sim_time:=true`，超时 `age_sec`、延迟 `stamp_delay_sec` 与 1.0 s 滑动窗口帧率 `rate_hz` 均绑定 ROS 时钟；实测 Gazebo RTF 降至 `0.43` 时基线仍稳在 `62.00 Hz`，零误报。
3. **语义校验防“假在线”**：新增激光最小量程饱和比检测（`saturated_ratio >= 0.80` 报 `ERROR`）与里程计全字段 `std::isfinite` 检查，拦截“频率正常但数据卡死或变 NaN”的隐蔽故障。
4. **QoS 兼容与分档 YAML 外置**：订阅端统一采用 `rclcpp::SensorDataQoS()` 兼容仿真与真机驱动；超时、最小帧率、`-90°` 外参及电池阈值（`20.0 s`、`0.0~1.0` 量纲）全部外置至 `config/monitor_params.yaml`。
5. **零侵入故障注入与 5/5 自动验收**：在独立工作空间移植扩展 `ros2_fault_injection`（Jazzy→Humble 适配 + `inject_nan`），配套自动化脚本输出 PASS/FAIL 量化报告。

## 系统架构与代理注入拓扑

```mermaid
flowchart LR
    S1["/scan (~62 Hz)"] --> FI["fault_injector_node (~/fi_ws)"]
    S2["/odom (~62 Hz)"] --> FI
    FI -->|/scan_injected, /odom_injected| NODE["tb4_health_node (C++17, 1 Hz)"]
    S3["/battery_state (<0.2 Hz)"] --> NODE
    S4["/hazard_detection (~62 Hz)"] --> NODE
    NODE -->|/diagnostics| AGG["diagnostic_aggregator (/TurtleBot4/*)"]
    AGG -->|/diagnostics_agg| TEST["run_fault_verification.py"]
    TEST -->|/fault_injection/set_fault_state| FI

---

#### 接着贴 **第 2 段**（追加 `README.md` 后半段 + 完整编译检查）：

```bash
cd ~/tb4_ref_src/tb4_health_ws/src/tb4_health_monitor

cat << 'EOF' >> README.md
## 5 类故障 + QoS 错配自动化验收结果

由 `scripts/run_fault_verification.py` 与 `scripts/verify_qos_mismatch.py` 实测采集（详细报告见 [reports/fault_verification_report.md](reports/fault_verification_report.md)，测试期间 Gazebo RTF ≈ `0.43`，基准 `use_sim_time:=true`）：

| 编号 | 故障场景 | 级别 | 实测告警文案 | 节点检出 (sim) | 聚合检出 (sim/wall) | 聚合恢复 (sim/wall) | 关键指标 | 结果 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| F1 | `/scan` 完全断流（100% 丢包） | ERROR | `Lidar: stream timeout` | 1.54 s | 1.72 s (4.07 s) | 1.16 s (2.73 s) | `age_sec=1.551, rate_hz=0.00` | PASS |
| F2 | `/scan` 降频（80% 丢包） | WARN | `LaserScan frequency low (suspected packet drop)` | 1.16 s | 1.60 s (3.73 s) | 0.85 s (1.85 s) | `rate_hz=17.00, age_sec=0.018` | PASS |
| F3 | `/scan` 时间戳滞后（1000 ms） | WARN | `LaserScan timestamp delay high` | 1.21 s | 1.57 s (3.67 s) | 1.77 s (3.84 s) | `stamp_delay_sec=1.023` | PASS |
| F4 | `/scan` 全帧 `0.164 m` 卡死 | ERROR | `LaserScan saturated at range_min (suspected stuck sensor)` | 0.37 s | 0.62 s (1.54 s) | 0.83 s (1.82 s) | `saturated_ratio=1.000 (640/640)` | PASS |
| F5 | `/odom` 位姿注入 `NaN` | ERROR | `Odometry contains NaN/Inf` | 0.42 s | 0.68 s (1.71 s) | 0.84 s (1.83 s) | `pos_x=nan, pos_y=nan, rate_hz=62.00` | PASS |
| F6 | QoS 错配（`BEST_EFFORT` 发 32 帧） | 对照 | `RELIABLE: 0 帧 (incompat=1)` vs `SensorDataQoS: 31 帧` | - | - | - | 验证 DDS “发布保证 >= 订阅要求” | PASS |

## 典型工程排障复盘

| 问题现象 | 排查手段 | 根因 | 修复与沉淀 |
| --- | --- | --- | --- |
| `/scan` 频率正常但全向卡死 `0.164 m` | 全帧分布统计 + `grep render_engine` | `create3.urdf.xacro:301` 默认 `ogre` 导致 Fortress `gpu_lidar` 失效 | 改 `ogre2` 恢复 `1.68~7.98 m`，并固化饱和比检测 |
| 回放 bag 时 `stamp_delay_sec` 飙至 `1.79e9 s` | 检查 bag 话题与回放参数 | bag 已含 `/clock`，叠加 `--clock` 导致双时钟打架 | 含 `/clock` 仿真 bag 回放禁加 `--clock` |
| 前向测距与车头障碍不符 | `tf2_echo base_link rplidar_link` | 雷达相对 `base_link` 绕 Z 轴旋转 `+90°` | 前向中心角参数化为 `-90°` |
| `ros2_fault_injection` 在 Humble 编不过 | 检查 `create_service` 签名 | Jazzy `ServicesQoS()` 与 Humble `rmw_qos_profile_t` 不兼容 | 改为 `.get_rmw_qos_profile()` 并扩展 `inject_nan` |

## 编译与复现

```bash
# 1. 编译本包
mkdir -p ~/tb4_health_ws/src && cd ~/tb4_health_ws/src
git clone <https://github.com/aletgtto-code/tb4_health_monitor.git> tb4_health_monitor
cd ~/tb4_health_ws && source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON

# 2. 常规运行（需先启动 turtlebot4_ignition.launch.py）
source ~/tb4_health_ws/install/setup.bash
ros2 launch tb4_health_monitor health_monitor.launch.py use_sim_time:=true

# 3. 故障注入自动验收（配合 ~/fi_ws 中的 fault_injector_node）
ros2 launch tb4_health_monitor health_monitor.launch.py \
  use_sim_time:=true scan_topic:=/scan_injected odom_topic:=/odom_injected
ros2 run tb4_health_monitor run_fault_verification.py
ros2 run tb4_health_monitor verify_qos_mismatch.py

```
