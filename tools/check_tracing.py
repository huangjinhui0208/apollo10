#!/usr/bin/env python3
"""
Apollo Tracing v2 自检脚本
==========================
在编译之前运行,检查所有代码改动是否到位。
通过才能继续编译。

用法:
    python3 tools/check_tracing.py [--workspace /apollo_workspace]

所有检查通过时输出: ALL CHECKS PASSED
有失败时输出: FAILED: X checks failed,并列出每条失败原因。
"""

import argparse
import re
import sys
from pathlib import Path
from typing import List, Tuple

PASS = "\033[32m[PASS]\033[0m"
FAIL = "\033[31m[FAIL]\033[0m"
WARN = "\033[33m[WARN]\033[0m"
INFO = "\033[36m[INFO]\033[0m"


class Checker:
    def __init__(self, workspace: Path):
        self.ws = workspace
        self.failures: List[str] = []
        self.warnings: List[str] = []
        self.total = 0
        self.passed = 0

    def read(self, rel: str) -> str:
        p = self.ws / rel
        if not p.exists():
            return ""
        return p.read_text(errors="replace")

    def check(self, name: str, ok: bool, msg: str = "", warn_only: bool = False):
        self.total += 1
        if ok:
            self.passed += 1
            print(f"  {PASS} {name}")
        else:
            detail = f": {msg}" if msg else ""
            if warn_only:
                self.warnings.append(f"{name}{detail}")
                print(f"  {WARN} {name}{detail}")
            else:
                self.failures.append(f"{name}{detail}")
                print(f"  {FAIL} {name}{detail}")

    def contains(self, src: str, pattern: str) -> bool:
        return pattern in src

    def contains_re(self, src: str, pattern: str) -> bool:
        return bool(re.search(pattern, src))

    # ──────────────────────────────────────────────────────────────
    # 检查 A:PerfTraceRow 结构体有 trace_id 字段
    # ──────────────────────────────────────────────────────────────
    def check_perf_trace_row(self):
        print(f"\n{INFO} [A] PerfTraceRow 字段检查")
        src = self.read("modules/common/util/perf_trace_writer.h")
        self.check("PerfTraceRow 含 trace_id 字段",
                   "trace_id" in src and "uint64_t" in src)
        self.check("PerfTraceRow 含 parent_trace_id 字段",
                   "parent_trace_id" in src)
        self.check("APOLLO_TRACE_V2 宏存在",
                   "APOLLO_TRACE_V2" in src)
        self.check("APOLLO_TRACE 宏转发到 V2",
                   "APOLLO_TRACE_V2" in src and
                   re.search(r"#define APOLLO_TRACE\(", src) is not None)
        self.check("trace_id.h 存在",
                   (self.ws / "modules/common/util/trace_id.h").exists())

    # ──────────────────────────────────────────────────────────────
    # 检查 B:header.proto 加了 trace_id 字段
    # ──────────────────────────────────────────────────────────────
    def check_proto(self):
        print(f"\n{INFO} [B] header.proto 字段检查")
        src = self.read("modules/common_msgs/basic_msgs/header.proto")
        self.check("header.proto 含 fixed64 trace_id = 100",
                   "fixed64 trace_id = 100" in src)
        self.check("header.proto 含 repeated fixed64 parent_trace_ids = 101",
                   "parent_trace_ids = 101" in src)

    # ──────────────────────────────────────────────────────────────
    # 检查 C:感知 C++ 数据结构加了 trace_id 字段
    # ──────────────────────────────────────────────────────────────
    def check_data_structures(self):
        print(f"\n{INFO} [C] 感知数据结构 trace_id 字段检查")
        files = {
            "SensorFrameMessage":
                "modules/perception/common/onboard/inner_component_messages/inner_component_messages.h",
            "LidarFrameMessage":
                "modules/perception/common/onboard/inner_component_messages/lidar_inner_component_messages.h",
            "onboard::CameraFrame (camera_detection_component_messages.h)":
                "modules/perception/common/onboard/inner_component_messages/camera_detection_component_messages.h",
            "LidarFrame":
                "modules/perception/common/lidar/common/lidar_frame.h",
            "base::Frame":
                "modules/perception/common/base/frame.h",
        }
        for name, rel in files.items():
            src = self.read(rel)
            has_field = "trace_id" in src
            self.check(f"{name} 含 trace_id 字段", has_field)
            # 特别检查 Reset 清零
            if "lidar_frame.h" in rel or "frame.h" in rel:
                in_reset = self._in_reset_function(src)
                self.check(f"{name} Reset() 里清零 trace_id",
                           in_reset,
                           "LidarFramePool 复用对象,必须清零")

    def _in_reset_function(self, src: str) -> bool:
        """粗略检查 Reset 函数体里是否有 trace_id = 0"""
        m = re.search(r'void\s+Reset\s*\(\s*\)[^{]*\{(.+?)(?=\n\})', src, re.DOTALL)
        if not m:
            return False
        return "trace_id = 0" in m.group(1)

    # ──────────────────────────────────────────────────────────────
    # 检查 D:InternalProc 里 trace_id 可读
    # ──────────────────────────────────────────────────────────────
    def check_internal_proc_trace_id(self):
        print(f"\n{INFO} [D] InternalProc 里 trace_id 可读检查")

        # 类型 A:入参是 LidarFrameMessage,从 message->trace_id_ 读
        type_a = {
            "pointcloud_map_based_roi":
                "modules/perception/pointcloud_map_based_roi/pointcloud_map_based_roi_component.cc",
            "pointcloud_ground_detection":
                "modules/perception/pointcloud_ground_detection/pointcloud_ground_detection_component.cc",
            "lidar_detection":
                "modules/perception/lidar_detection/lidar_detection_component.cc",
            "lidar_detection_filter":
                "modules/perception/lidar_detection_filter/lidar_detection_filter_component.cc",
        }
        for name, rel in type_a.items():
            src = self.read(rel)
            in_internal = self._in_internal_proc(src)
            has_read = "message->trace_id_" in in_internal or "trace_id_" in in_internal
            self.check(f"{name} InternalProc 里读 trace_id_", has_read)
            self.check(f"{name} InternalProc 里用 APOLLO_TRACE_V2",
                       "APOLLO_TRACE_V2" in in_internal,
                       "InternalProc 里还在用老宏,trace_id 会是 0")

        # 类型 B2:lidar_tracking(in_message->trace_id_)
        src = self.read("modules/perception/lidar_tracking/lidar_tracking_component.cc")
        in_internal = self._in_internal_proc(src)
        self.check("lidar_tracking InternalProc 里读 trace_id_",
                   "trace_id_" in in_internal)

        # 类型 B2:camera_tracking(in_message->trace_id 无下划线)
        src = self.read("modules/perception/camera_tracking/camera_tracking_component.cc")
        in_internal = self._in_internal_proc(src)
        self.check("camera_tracking InternalProc 里读 trace_id(无下划线)",
                   "trace_id" in in_internal)

        # 类型 B1:入参是原始类型,检查签名里有 uint64_t trace_id 参数
        type_b1 = {
            "pointcloud_preprocess": (
                "modules/perception/pointcloud_preprocess/pointcloud_preprocess_component.h",
                "modules/perception/pointcloud_preprocess/pointcloud_preprocess_component.cc",
            ),
            "camera_detection_single_stage": (
                "modules/perception/camera_detection_single_stage/camera_detection_single_stage_component.h",
                "modules/perception/camera_detection_single_stage/camera_detection_single_stage_component.cc",
            ),
            "camera_detection_multi_stage": (
                "modules/perception/camera_detection_multi_stage/camera_detection_multi_stage_component.h",
                "modules/perception/camera_detection_multi_stage/camera_detection_multi_stage_component.cc",
            ),
            "radar_detection": (
                "modules/perception/radar_detection/radar_detection_component.h",
                "modules/perception/radar_detection/radar_detection_component.cc",
            ),
            "radar4d_detection": (
                "modules/perception/radar4d_detection/radar4d_detection_component.h",
                "modules/perception/radar4d_detection/radar4d_detection_component.cc",
            ),
        }
        for name, (h_rel, cc_rel) in type_b1.items():
            h_src = self.read(h_rel)
            cc_src = self.read(cc_rel)
            # .h 里 InternalProc 声明含 trace_id 参数
            h_ok = self._internal_proc_decl_has_trace_id(h_src)
            self.check(f"{name} .h InternalProc 声明含 trace_id 参数", h_ok)
            # .cc 里调用 InternalProc 时传了 trace_id
            cc_call_ok = self._internal_proc_call_has_trace_id(cc_src)
            self.check(f"{name} .cc InternalProc 调用传了 trace_id", cc_call_ok)

    def _in_internal_proc(self, src: str) -> str:
        """提取 InternalProc 函数体文本"""
        m = re.search(r'InternalProc[^{]+\{(.+?)(?=\n(?:bool|void|int)\s+\w+::\w+|\Z)',
                      src, re.DOTALL)
        return m.group(1) if m else ""

    def _internal_proc_decl_has_trace_id(self, h_src: str) -> bool:
        """检查 .h 里 InternalProc 声明含 trace_id 参数"""
        m = re.search(r'InternalProc\s*\([^)]+\)', h_src)
        if not m:
            return False
        return "trace_id" in m.group(0)

    def _internal_proc_call_has_trace_id(self, cc_src: str) -> bool:
        """检查 .cc 里 InternalProc 调用含 trace_id"""
        m = re.search(r'InternalProc\s*\([^)]+\)', cc_src)
        if not m:
            return False
        return "trace_id" in m.group(0)

    # ──────────────────────────────────────────────────────────────
    # 检查 E:fusion / lidar_output 在 SerializeMsg 之后补了 set_trace_id
    # ──────────────────────────────────────────────────────────────
    def check_serializer_patch(self):
        print(f"\n{INFO} [E] MsgSerializer 之后 set_trace_id 补丁检查")

        # fusion
        src = self.read(
            "modules/perception/multi_sensor_fusion/multi_sensor_fusion_component.cc")
        self.check("fusion set_trace_id(trace_F) 存在",
                   "set_trace_id" in src,
                   "MsgSerializer 不写 trace_id,必须在其后补")
        self.check("fusion UpdateActiveTraces 方法存在",
                   "UpdateActiveTraces" in src)
        self.check("fusion SnapshotActiveTraces 方法存在",
                   "SnapshotActiveTraces" in src)
        self.check("fusion add_parent_trace_ids 存在",
                   "add_parent_trace_ids" in src)

        # lidar_output
        src = self.read(
            "modules/perception/lidar_output/lidar_output_component.cc")
        self.check("lidar_output set_trace_id 存在",
                   "set_trace_id" in src,
                   "无-fusion 模式下必须在 Write 前补 trace_id")

    # ──────────────────────────────────────────────────────────────
    # 检查 F:下游模块 set_trace_id
    # ──────────────────────────────────────────────────────────────
    def check_downstream(self):
        print(f"\n{INFO} [F] 下游模块 trace_id 透传检查")
        modules = {
            "prediction": "modules/prediction/prediction_component.cc",
            "planning":   "modules/planning/planning_component/planning_component.cc",
            "control":    "modules/control/control_component/control_component.cc",
            "guardian":   "modules/guardian/guardian_component.cc",
        }
        for name, rel in modules.items():
            src = self.read(rel)
            self.check(f"{name} 含 set_trace_id",
                       "set_trace_id" in src,
                       "P2 阶段的透传代码缺失")

        # planning 专项:prediction_obstacles 是 shared_ptr,必须用 -> 不能用 ()
        planning_src = self.read(
            "modules/planning/planning_component/planning_component.cc")
        # 检查错误写法:prediction_obstacles() 加括号(把 shared_ptr 当函数调)
        bad_call = bool(re.search(r'prediction_obstacles\(\)', planning_src))
        self.check("planning prediction_obstacles 没有错误的 () 调用",
                   not bad_call,
                   "prediction_obstacles 是 shared_ptr 成员变量,不能加 (),应改为 prediction_obstacles->")
        # 检查正确写法:prediction_obstacles-> 或 prediction_obstacles !=
        good_access = bool(re.search(r'prediction_obstacles\s*(?:!=|-\s*>)', planning_src))
        self.check("planning prediction_obstacles 用 -> 正确访问",
                   good_access,
                   "应写 local_view_.prediction_obstacles->header().trace_id()")

        # guardian 专项:必须用 control_cmd_ / guardian_cmd_(带下划线)
        guardian_src = self.read("modules/guardian/guardian_component.cc")
        # 检查错误写法:不带下划线的局部变量名
        bad_ctrl = bool(re.search(r'\bcontrol_cmd\.header\(\)', guardian_src))
        bad_grdcmd = bool(re.search(r'\bguardian_cmd\.mutable_header\(\)', guardian_src))
        self.check("guardian 没有错误的无下划线变量名 control_cmd",
                   not bad_ctrl,
                   "应为 control_cmd_(类成员变量,带下划线)")
        self.check("guardian 没有错误的无下划线变量名 guardian_cmd",
                   not bad_grdcmd,
                   "应为 guardian_cmd_(类成员变量,带下划线)")
        # 检查正确写法
        good_ctrl = "control_cmd_.header().has_trace_id()" in guardian_src
        self.check("guardian 使用正确的 control_cmd_ 成员变量",
                   good_ctrl,
                   "插入位置应在 FillHeader 之前,变量名带下划线 _")

    # ──────────────────────────────────────────────────────────────
    # 检查 G:入口组件的 trace_id 生成和出口写入载体
    # ──────────────────────────────────────────────────────────────
    def check_entry_components(self):
        print(f"\n{INFO} [G] 入口组件 trace_id 生成检查")
        entries = {
            "pointcloud_preprocess":
                "modules/perception/pointcloud_preprocess/pointcloud_preprocess_component.cc",
            "camera_detection_single_stage":
                "modules/perception/camera_detection_single_stage/camera_detection_single_stage_component.cc",
            "camera_detection_multi_stage":
                "modules/perception/camera_detection_multi_stage/camera_detection_multi_stage_component.cc",
            "camera_detection_bev":
                "modules/perception/camera_detection_bev/camera_detection_bev_component.cc",
            "radar_detection":
                "modules/perception/radar_detection/radar_detection_component.cc",
            "radar4d_detection":
                "modules/perception/radar4d_detection/radar4d_detection_component.cc",
        }
        for name, rel in entries.items():
            src = self.read(rel)
            self.check(f"{name} 含 MakeTraceId",
                       "MakeTraceId" in src,
                       "入口组件必须生成 trace_id")
            self.check(f"{name} 含 trace_id.h include",
                       "trace_id.h" in src)

    # ──────────────────────────────────────────────────────────────
    # 检查 H:CSV 表头有 trace_id 列
    # ──────────────────────────────────────────────────────────────
    def check_csv_header(self):
        print(f"\n{INFO} [H] CSV 表头检查")
        src = self.read("modules/common/util/perf_trace_writer.cc")
        self.check("perf_trace_writer.cc CSV 表头含 trace_id 列",
                   "trace_id" in src)
        self.check("perf_trace_writer.cc Write() 写出 trace_id",
                   # 检查 row.trace_id 被写出
                   "row.trace_id" in src or "trace_id" in src)

    # ──────────────────────────────────────────────────────────────
    # 检查 I:运行时数据验证(如果有 CSV 目录)
    # ──────────────────────────────────────────────────────────────
    def check_runtime_data(self, data_dir: Path = None):
        if data_dir is None or not data_dir.exists():
            print(f"\n{INFO} [I] 运行时 CSV 验证  (跳过,未指定 --data-dir)")
            return

        print(f"\n{INFO} [I] 运行时 CSV 验证  ({data_dir})")
        import csv

        expected_kinds = {
            "perception.pointcloud_preprocess": {0x01},
            "perception.camera_detection_single_stage": {0x02},
            "perception.camera_detection_multi_stage": {0x02},
            "perception.camera_detection_bev": {0x02},
            "perception.radar_detection": {0x03},
            "perception.radar4d_detection": {0x03},
            "perception.multi_sensor_fusion": {0xF0},
        }
        downstream = ["prediction", "planning", "control", "guardian"]

        for csv_path in sorted(data_dir.glob("*.csv")):
            mod = csv_path.stem
            try:
                with open(csv_path) as f:
                    reader = csv.DictReader(f, delimiter="\t")
                    if "trace_id" not in (reader.fieldnames or []):
                        reader = csv.DictReader(open(csv_path), delimiter=",")

                    rows = list(reader)
                    if not rows:
                        continue
                    if "trace_id" not in rows[0]:
                        self.check(f"{mod} CSV 含 trace_id 列", False,
                                   "列不存在,底座未升级?")
                        continue

                    # 覆盖率
                    nonzero = sum(1 for r in rows if r.get("trace_id", "0") not in ("0", ""))
                    rate = nonzero / max(len(rows), 1)

                    # 检查入口组件
                    if mod in expected_kinds:
                        self.check(f"{mod} trace_id 覆盖率 ≥ 90%", rate >= 0.9,
                                   f"实际 {rate*100:.0f}%  ({nonzero}/{len(rows)})")
                        # kind 检查
                        kinds = set()
                        for r in rows:
                            tid = int(r.get("trace_id", "0") or "0")
                            if tid != 0:
                                kinds.add((tid >> 56) & 0xFF)
                        exp = expected_kinds[mod]
                        self.check(f"{mod} trace_id kind 正确 {[hex(k) for k in exp]}",
                                   kinds == exp,
                                   f"实际 kinds={[hex(k) for k in kinds]}")

                    # 检查中间组件:所有 phase 的 trace_id 应一致
                    elif any(mod.startswith(p) for p in [
                        "perception.pointcloud_map",
                        "perception.pointcloud_ground",
                        "perception.lidar_detection",
                        "perception.lidar_detection_filter",
                        "perception.lidar_tracking",
                        "perception.camera_location",
                        "perception.camera_tracking",
                        "perception.radar",
                    ]):
                        self.check(f"{mod} trace_id 覆盖率 ≥ 80%", rate >= 0.8,
                                   f"实际 {rate*100:.0f}%  中间组件 trace_id 仍有 0 → InternalProc 未修复")

                    # 下游
                    elif mod in downstream:
                        self.check(f"{mod} trace_id 覆盖率 ≥ 80%", rate >= 0.8,
                                   f"实际 {rate*100:.0f}%  下游透传未完成")

            except Exception as e:
                self.check(f"{mod} CSV 可读", False, str(e))

    # ──────────────────────────────────────────────────────────────
    # 汇总
    # ──────────────────────────────────────────────────────────────
    def summary(self) -> bool:
        print(f"\n{'='*60}")
        print(f"  总检查项: {self.total}   通过: {self.passed}   失败: {len(self.failures)}")
        if self.warnings:
            print(f"\n  警告({len(self.warnings)}):")
            for w in self.warnings:
                print(f"    {WARN} {w}")
        if self.failures:
            print(f"\n  失败项({len(self.failures)}):")
            for f in self.failures:
                print(f"    {FAIL} {f}")
            print(f"\n  FAILED: {len(self.failures)} checks failed")
            print(f"  请修复以上问题后再执行编译。")
            return False
        else:
            print(f"\n  \033[32mALL CHECKS PASSED\033[0m")
            print(f"  可以执行编译。")
            return True


def main():
    p = argparse.ArgumentParser(description="Apollo Tracing v2 自检脚本")
    p.add_argument("--workspace", default="/apollo_workspace",
                   help="工作空间路径(默认 /apollo_workspace)")
    p.add_argument("--data-dir", default=None,
                   help="运行时 CSV 目录(可选,用于验证 trace_id 覆盖率)")
    args = p.parse_args()

    ws = Path(args.workspace)
    if not ws.exists():
        print(f"{FAIL} 工作空间不存在: {ws}")
        sys.exit(1)

    data_dir = Path(args.data_dir) if args.data_dir else None

    print(f"{'='*60}")
    print(f"  Apollo Tracing v2 自检")
    print(f"  workspace: {ws}")
    if data_dir:
        print(f"  data_dir:  {data_dir}")
    print(f"{'='*60}")

    c = Checker(ws)
    c.check_perf_trace_row()
    c.check_proto()
    c.check_data_structures()
    c.check_internal_proc_trace_id()
    c.check_serializer_patch()
    c.check_downstream()
    c.check_entry_components()
    c.check_csv_header()
    c.check_runtime_data(data_dir)

    ok = c.summary()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()