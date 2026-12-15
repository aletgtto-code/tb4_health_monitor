# TurtleBot 4 健康监测 5 类故障注入自动化验收报告

- **执行时间**：2026-12-15 16:00:20
- **通过率**：**5 / 5** (ALL PASS ✅)
- **链路拓扑**：`TurtleBot4 Gazebo -> ros2_fault_injection (/scan_injected, /odom_injected) -> tb4_health_node (1 Hz) -> diagnostic_aggregator (1 Hz)`
- **时间基准**：仿真时钟（`use_sim_time:=true`），括号内同时记录端到端墙钟参考耗时

| 编号 | 故障场景 | 期望/实测级别 | 实测告警文案 | 节点检出耗时 (`/diagnostics`, sim) | 聚合检出耗时 (`/diagnostics_agg`, sim / wall) | 聚合恢复耗时 (sim / wall) | 现场关键指标 | 结果 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| F1 | /scan 完全断流（100% 丢包） | ERROR / ERROR | `Lidar: stream timeout` | 1.54 s | 1.72 s (4.07 s) | 1.16 s (2.73 s) | `age_sec=1.551, rate_hz=0.00` | ✅ PASS |
| F2 | /scan 降频/高丢包（80% 丢包） | WARN / WARN | `LaserScan frequency low (suspected packet drop)` | 1.16 s | 1.60 s (3.73 s) | 0.85 s (1.85 s) | `rate_hz=17.00, age_sec=0.018` | ✅ PASS |
| F3 | /scan 时间戳滞后（延迟 1000 ms） | WARN / WARN | `LaserScan timestamp delay high` | 1.21 s | 1.57 s (3.67 s) | 1.77 s (3.84 s) | `stamp_delay_sec=1.023, rate_hz=13.00` | ✅ PASS |
| F4 | /scan 假在线全帧 0.164 m 卡死 | ERROR / ERROR | `LaserScan saturated at range_min (suspected stuck sensor)` | 0.37 s | 0.62 s (1.54 s) | 0.83 s (1.82 s) | `saturated_ratio=1.000, at_range_min_beams=640, front_min_dist_m=0.164` | ✅ PASS |
| F5 | /odom 位姿注入 NaN | ERROR / ERROR | `Odometry contains NaN/Inf` | 0.42 s | 0.68 s (1.71 s) | 0.84 s (1.83 s) | `pos_x=nan, pos_y=nan, rate_hz=62.00` | ✅ PASS |
