#!/usr/bin/env python3
"""
TurtleBot 4 健康监测自动化故障注入验证与量化采集脚本（任务 7 & 任务 8）
流程：基线确认 OK -> 服务注入故障 -> 监听 /diagnostics & /diagnostics_agg 断言告警并测检出耗时
     -> 服务清除故障 -> 断言恢复 OK 并测恢复耗时 -> 生成 PASS/FAIL Markdown 报告
"""

from dataclasses import dataclass
from datetime import datetime
import os
import sys
import time
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from ros2_fault_injection.srv import SetFaultState


LEVEL_NAMES = {0: "OK", 1: "WARN", 2: "ERROR", 3: "STALE"}


def level_to_int(level) -> int:
    if isinstance(level, (bytes, bytearray)):
        return level[0]
    return int(level)


@dataclass
class FaultCase:
    case_id: str
    title: str
    fault_id: str
    target_suffix: str
    expected_level: int
    expected_msg_substr: str
    metric_keys: List[str]
    detect_timeout_sim: float = 8.0
    recover_timeout_sim: float = 8.0
    settle_sim: float = 1.5


@dataclass
class CaseResult:
    case: FaultCase
    passed: bool
    node_detect_sim: Optional[float]
    agg_detect_sim: Optional[float]
    node_recover_sim: Optional[float]
    agg_recover_sim: Optional[float]
    agg_detect_wall: Optional[float]
    agg_recover_wall: Optional[float]
    observed_level: str
    observed_msg: str
    metrics_str: str
    note: str = ""


class FaultVerificationNode(Node):
    def __init__(self):
        super().__init__(
            "tb4_fault_verifier",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.cli = self.create_client(SetFaultState, "/fault_injection/set_fault_state")
        self.raw_states: Dict[str, Tuple[int, str, Dict[str, str], float]] = {}
        self.agg_states: Dict[str, Tuple[int, str, Dict[str, str], float]] = {}

        self.create_subscription(DiagnosticArray, "/diagnostics", self._on_raw, 20)
        self.create_subscription(DiagnosticArray, "/diagnostics_agg", self._on_agg, 20)

    def sim_now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _store(self, target_dict, msg: DiagnosticArray):
        t_sim = self.sim_now_sec()
        for st in msg.status:
            kv = {v.key: v.value for v in st.values}
            target_dict[st.name] = (level_to_int(st.level), st.message, kv, t_sim)

    def _on_raw(self, msg: DiagnosticArray):
        self._store(self.raw_states, msg)

    def _on_agg(self, msg: DiagnosticArray):
        self._store(self.agg_states, msg)

    def find_state(
        self, store: Dict[str, Tuple[int, str, Dict[str, str], float]], suffix: str
    ) -> Optional[Tuple[int, str, Dict[str, str], float]]:
        for name, val in store.items():
            if name.endswith(suffix):
                return val
        return None

    def spin_wait_sim(self, duration_sim: float):
        start = self.sim_now_sec()
        wall_deadline = time.monotonic() + max(duration_sim * 6.0, 15.0)
        while rclpy.ok() and (self.sim_now_sec() - start) < duration_sim:
            rclpy.spin_once(self, timeout_sec=0.02)
            if time.monotonic() > wall_deadline:
                break

    def wait_clock_ready(self, timeout_wall: float = 10.0) -> bool:
        deadline = time.monotonic() + timeout_wall
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.sim_now_sec() > 0.0:
                return True
        return False

    def set_fault(self, fault_id: str, active: bool, timeout_wall: float = 5.0) -> Tuple[bool, str]:
        req = SetFaultState.Request()
        req.fault_id = fault_id
        req.active = active
        fut = self.cli.call_async(req)
        deadline = time.monotonic() + timeout_wall
        while rclpy.ok() and not fut.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.01)
        if not fut.done():
            return False, "service call timed out"
        resp = fut.result()
        return bool(resp.success), str(resp.message)

    def wait_for_ok(self, suffix: str, timeout_sim: float = 10.0) -> bool:
        start_sim = self.sim_now_sec()
        wall_deadline = time.monotonic() + max(timeout_sim * 5.0, 20.0)
        while rclpy.ok() and (self.sim_now_sec() - start_sim) < timeout_sim and time.monotonic() < wall_deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            agg = self.find_state(self.agg_states, suffix)
            raw = self.find_state(self.raw_states, suffix)
            if agg and raw and agg[0] == 0 and raw[0] == 0:
                return True
        return False

    def run_case(self, case: FaultCase) -> CaseResult:
        print(f"\n[{case.case_id}] 开始测试：{case.title} (fault_id={case.fault_id})")

        # 1. 基线确认 OK
        if not self.wait_for_ok(case.target_suffix, timeout_sim=10.0):
            return CaseResult(
                case=case, passed=False,
                node_detect_sim=None, agg_detect_sim=None,
                node_recover_sim=None, agg_recover_sim=None,
                agg_detect_wall=None, agg_recover_wall=None,
                observed_level="N/A", observed_msg="Baseline not OK",
                metrics_str="-", note="测试前基线未处于 OK 状态",
            )

        # 2. 注入故障并开始计时
        ok, msg = self.set_fault(case.fault_id, True)
        if not ok:
            return CaseResult(
                case=case, passed=False,
                node_detect_sim=None, agg_detect_sim=None,
                node_recover_sim=None, agg_recover_sim=None,
                agg_detect_wall=None, agg_recover_wall=None,
                observed_level="N/A", observed_msg=msg,
                metrics_str="-", note=f"注入服务失败: {msg}",
            )
        t_inj_sim = self.sim_now_sec()
        t_inj_wall = time.monotonic()

        node_detect_sim = None
        agg_detect_sim = None
        agg_detect_wall = None
        obs_level = "N/A"
        obs_msg = ""
        obs_kv: Dict[str, str] = {}

        # 3. 监听检出告警
        wall_deadline = time.monotonic() + max(case.detect_timeout_sim * 5.0, 25.0)
        while rclpy.ok() and (self.sim_now_sec() - t_inj_sim) < case.detect_timeout_sim and time.monotonic() < wall_deadline:
            rclpy.spin_once(self, timeout_sec=0.01)
            raw = self.find_state(self.raw_states, case.target_suffix)
            agg = self.find_state(self.agg_states, case.target_suffix)

            if node_detect_sim is None and raw and raw[3] >= t_inj_sim:
                if raw[0] == case.expected_level and case.expected_msg_substr.lower() in raw[1].lower():
                    node_detect_sim = raw[3] - t_inj_sim

            if agg_detect_sim is None and agg and agg[3] >= t_inj_sim:
                if agg[0] == case.expected_level and case.expected_msg_substr.lower() in agg[1].lower():
                    agg_detect_sim = agg[3] - t_inj_sim
                    agg_detect_wall = time.monotonic() - t_inj_wall
                    obs_level = LEVEL_NAMES.get(agg[0], str(agg[0]))
                    obs_msg = agg[1]
                    obs_kv = agg[2]

            if node_detect_sim is not None and agg_detect_sim is not None:
                break

        # 稍微保持故障 1.0 s 仿真时间确认告警稳定，然后清除故障
        self.spin_wait_sim(1.0)
        ok_clr, msg_clr = self.set_fault(case.fault_id, False)
        t_clr_sim = self.sim_now_sec()
        t_clr_wall = time.monotonic()

        node_recover_sim = None
        agg_recover_sim = None
        agg_recover_wall = None

        # 4. 监听恢复 OK（跳过清除前的旧状态时间戳）
        wall_deadline = time.monotonic() + max(case.recover_timeout_sim * 5.0, 25.0)
        while rclpy.ok() and (self.sim_now_sec() - t_clr_sim) < case.recover_timeout_sim and time.monotonic() < wall_deadline:
            rclpy.spin_once(self, timeout_sec=0.01)
            raw = self.find_state(self.raw_states, case.target_suffix)
            agg = self.find_state(self.agg_states, case.target_suffix)

            if node_recover_sim is None and raw and raw[3] > t_clr_sim and raw[0] == 0:
                node_recover_sim = raw[3] - t_clr_sim

            if agg_recover_sim is None and agg and agg[3] > t_clr_sim and agg[0] == 0:
                agg_recover_sim = agg[3] - t_clr_sim
                agg_recover_wall = time.monotonic() - t_clr_wall

            if node_recover_sim is not None and agg_recover_sim is not None:
                break

        # 稳定等待，防止延迟队列尾帧串扰下一用例
        self.spin_wait_sim(case.settle_sim)

        metrics = [f"{k}={obs_kv[k]}" for k in case.metric_keys if k in obs_kv]
        metrics_str = ", ".join(metrics) if metrics else "-"

        passed = (
            ok_clr
            and node_detect_sim is not None
            and agg_detect_sim is not None
            and node_recover_sim is not None
            and agg_recover_sim is not None
        )
        note = "PASS" if passed else (
            f"未达预期(node_det={node_detect_sim}, agg_det={agg_detect_sim}, "
            f"node_rec={node_recover_sim}, agg_rec={agg_recover_sim})"
        )
        print(
            f"  -> {'✅ PASS' if passed else '❌ FAIL'} | 级别={obs_level} | 文案='{obs_msg}' | "
            f"节点检出={self._fmt(node_detect_sim)} | 聚合检出={self._fmt(agg_detect_sim)} | "
            f"聚合恢复={self._fmt(agg_recover_sim)} | 现场指标: {metrics_str}"
        )
        return CaseResult(
            case=case, passed=passed,
            node_detect_sim=node_detect_sim, agg_detect_sim=agg_detect_sim,
            node_recover_sim=node_recover_sim, agg_recover_sim=agg_recover_sim,
            agg_detect_wall=agg_detect_wall, agg_recover_wall=agg_recover_wall,
            observed_level=obs_level, observed_msg=obs_msg,
            metrics_str=metrics_str, note=note,
        )

    @staticmethod
    def _fmt(v: Optional[float]) -> str:
        return f"{v:.2f} s" if v is not None else "TIMEOUT"


def build_cases() -> List[FaultCase]:
    return [
        FaultCase(
            case_id="F1",
            title="/scan 完全断流（100% 丢包）",
            fault_id="scan_drop_all",
            target_suffix="tb4_health_node: Lidar Scan",
            expected_level=2,  # ERROR
            expected_msg_substr="stream timeout",
            metric_keys=["age_sec", "rate_hz"],
        ),
        FaultCase(
            case_id="F2",
            title="/scan 降频/高丢包（80% 丢包）",
            fault_id="scan_drop_80",
            target_suffix="tb4_health_node: Lidar Scan",
            expected_level=1,  # WARN
            expected_msg_substr="frequency low",
            metric_keys=["rate_hz", "age_sec"],
        ),
        FaultCase(
            case_id="F3",
            title="/scan 时间戳滞后（延迟 1000 ms）",
            fault_id="scan_delay_1s",
            target_suffix="tb4_health_node: Lidar Scan",
            expected_level=1,  # WARN
            expected_msg_substr="timestamp delay high",
            metric_keys=["stamp_delay_sec", "rate_hz"],
            detect_timeout_sim=10.0,
            recover_timeout_sim=10.0,
            settle_sim=2.5,
        ),
        FaultCase(
            case_id="F4",
            title="/scan 假在线全帧 0.164 m 卡死",
            fault_id="scan_stuck_min",
            target_suffix="tb4_health_node: Lidar Scan",
            expected_level=2,  # ERROR
            expected_msg_substr="saturated at range_min",
            metric_keys=["saturated_ratio", "at_range_min_beams", "front_min_dist_m"],
        ),
        FaultCase(
            case_id="F5",
            title="/odom 位姿注入 NaN",
            fault_id="odom_nan",
            target_suffix="tb4_health_node: Odometry",
            expected_level=2,  # ERROR
            expected_msg_substr="NaN/Inf",
            metric_keys=["pos_x", "pos_y", "rate_hz"],
        ),
    ]


def write_markdown_report(results: List[CaseResult], report_path: str):
    passed_cnt = sum(1 for r in results if r.passed)
    now_str = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    lines = [
        "# TurtleBot 4 健康监测 5 类故障注入自动化验收报告",
        "",
        f"- **执行时间**：{now_str}",
        f"- **通过率**：**{passed_cnt} / {len(results)}** ({'ALL PASS ✅' if passed_cnt == len(results) else 'HAS FAILURES ❌'})",
        "- **链路拓扑**：`TurtleBot4 Gazebo -> ros2_fault_injection (/scan_injected, /odom_injected) -> tb4_health_node (1 Hz) -> diagnostic_aggregator (1 Hz)`",
        "- **时间基准**：仿真时钟（`use_sim_time:=true`），括号内同时记录端到端墙钟参考耗时",
        "",
        "| 编号 | 故障场景 | 期望/实测级别 | 实测告警文案 | 节点检出耗时 (`/diagnostics`, sim) | 聚合检出耗时 (`/diagnostics_agg`, sim / wall) | 聚合恢复耗时 (sim / wall) | 现场关键指标 | 结果 |",
        "| --- | --- | --- | --- | --- | --- | --- | --- | --- |",
    ]
    fmt = lambda v: f"{v:.2f} s" if v is not None else "TIMEOUT"
    for r in results:
        exp_lvl = LEVEL_NAMES.get(r.case.expected_level, str(r.case.expected_level))
        lines.append(
            f"| {r.case.case_id} | {r.case.title} | {exp_lvl} / {r.observed_level} | `{r.observed_msg}` | "
            f"{fmt(r.node_detect_sim)} | {fmt(r.agg_detect_sim)} ({fmt(r.agg_detect_wall)}) | "
            f"{fmt(r.agg_recover_sim)} ({fmt(r.agg_recover_wall)}) | `{r.metrics_str}` | "
            f"{'✅ PASS' if r.passed else '❌ FAIL'} |"
        )
    lines.append("")
    with open(report_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))


def main():
    rclpy.init()
    node = FaultVerificationNode()
    cases = build_cases()
    results: List[CaseResult] = []
    default_report = os.path.abspath(
        os.path.join(os.path.dirname(__file__), "..", "reports", "fault_verification_report.md")
    )
    if not os.path.isdir(os.path.dirname(default_report)):
        default_report = os.path.abspath("fault_verification_report.md")
    report_path = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith("-") else default_report
    os.makedirs(os.path.dirname(os.path.abspath(report_path)), exist_ok=True)

    try:
        print("等待 /clock 与 /fault_injection/set_fault_state 服务就绪...")
        if not node.wait_clock_ready(10.0):
            print("❌ 未收到 /clock，请确认 Gazebo 仿真正在运行！")
            sys.exit(1)
        if not node.cli.wait_for_service(timeout_sec=10.0):
            print("❌ 未发现 /fault_injection/set_fault_state，请确认终端 3 代理节点已启动！")
            sys.exit(1)

        # 先确保所有故障初始关闭
        for c in cases:
            node.set_fault(c.fault_id, False)
        node.spin_wait_sim(1.0)

        for c in cases:
            results.append(node.run_case(c))

        write_markdown_report(results, report_path)
        passed_cnt = sum(1 for r in results if r.passed)
        print("\n" + "=" * 72)
        print(f"验收完成：{passed_cnt}/{len(results)} PASS")
        print(f"报告已保存至：{report_path}")
        print("=" * 72)
        with open(report_path, "r", encoding="utf-8") as f:
            print(f.read())
        sys.exit(0 if passed_cnt == len(results) else 1)
    finally:
        # 无论何种退出，确保清除全部注入故障
        for c in cases:
            try:
                node.set_fault(c.fault_id, False, timeout_wall=1.0)
            except Exception:
                pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
