"""Build an auditable source-LiDAR to Control timeline dataset.

Inputs are an analysis directory containing inputs/trace e2e_trace_v3 CSVs,
run_manifest.json, and optionally record_message_index.csv. Only native application
CLOCK_MONOTONIC_RAW endpoints are subtracted. Sensor header tags and record receipt
times remain in their own unverified domains. See README.md for policy semantics.
"""
from __future__ import annotations

import argparse
import bisect
import collections
import copy
import csv
import hashlib
import json
import math
from pathlib import Path


RAW = "CLOCK_MONOTONIC_RAW"
DEFAULT_SOURCE_SYNC_EVIDENCE = "用户固定说明：每次仿真前均完成服务器与Orin时间同步。"
UNSET = object()
SOURCE_REASON = "Sensor header physical-generation provenance and sensor-host to Orin clock calibration are unverified"
PERCEPTION = [
    ("perception.pointcloud_preprocess", "P1 Preprocess"),
    ("perception.pointcloud_map_based_roi", "P2 ROI"),
    ("perception.pointcloud_ground_detection", "P3 Ground"),
    ("perception.lidar_detection", "P4 Detection"),
    ("perception.lidar_detection_filter", "P5 Filter"),
    ("perception.lidar_tracking", "P6 Tracking"),
]
POLICIES = {
    "prediction_next_real_fusion_v1": "Complete Fusion output stream immediate successor; completion=Prediction proc_exit; analyst update-boundary policy",
    "perception_stage_next_ready_proxy_v1": "Next observed input-ready proxy in the full stage stream; completion=Writer entry; P1 ready=own input, P2-P7 ready=predecessor Writer entry",
    "perception_next_p1_proxy_v1": "Next observed P1 input; completion=associated Fusion Writer entry; pipeline update-boundary proxy",
    "planning_next_real_prediction_v1": "Immediate successor of the matched input in the complete Prediction output stream, including unconsumed messages; completion=Planning proc_exit; user-selected update boundary",
    "proc_stage_next_ready_proxy_v1": "Prediction/Planning direct proc stage: next same-stage ready proxy across full module/PID stream; ready=previous direct stage end; first stage uses complete upstream output stream; completion=stage exit",
    "control_callback_10ms_v1": "User budget: Control proc_enter to proc_exit strictly greater than 10ms is miss; equality meets",
}


def main_flow_deadline_specs(jobs, input_boundaries=None):
    """Build update boundaries before source-lineage filtering; never inherit a parent deadline."""
    specs, ready_streams = {}, collections.defaultdict(list)
    input_boundaries = input_boundaries or {}
    for module in ("prediction", "planning"):
        for job in jobs[module]:
            inp, cb = job["input"], job["callback"]
            input_ready, input_due = input_boundaries.get(job["id"], (None, None))
            if module == "planning":
                specs[job["id"]] = (input_due,
                    "planning_next_real_prediction_v1", input_ready, cb["end_ns"] if cb else None, "Planning proc_exit")
            spans = [s for s in job["stages"] if s["stage"] != "proc" and not s.get("worker") and str(s["tid"]) == str(inp["tid"])]
            direct = []
            for s in spans:
                start, end = ns(s["start_ns"]), ns(s["end_ns"])
                if start is None or not cb or ns(cb["start_ns"]) is None or start < ns(cb["start_ns"]):
                    continue
                if cb["end_ns"] is not None and (start > ns(cb["end_ns"]) or end is not None and end > ns(cb["end_ns"])):
                    continue
                if end is not None and any(p is not s and p["start_ns"] is not None and p["end_ns"] is not None
                    and ns(p["start_ns"]) <= start and ns(p["end_ns"]) >= end
                    and ns(p["end_ns"])-ns(p["start_ns"]) > end-start for p in spans):
                    continue
                direct.append(s)
            direct.sort(key=lambda s: int(s["start_ns"]))
            for i, stage in enumerate(direct):
                if i == 0:
                    specs[stage["id"]] = (input_due, "proc_stage_next_ready_proxy_v1", input_ready,
                        stage["end_ns"], "first main stage exit; complete upstream output stream input-ready proxy")
                else:
                    ready = ns(direct[i-1]["end_ns"])
                    ready_streams[(module, inp["pid"], stage["stage"])].append((stage, ready))
    for stream in ready_streams.values():
        ready_times = sorted({ready for _, ready in stream if ready is not None})
        for stage, ready in stream:
            pos = bisect.bisect_right(ready_times, ready) if ready is not None else len(ready_times)
            specs[stage["id"]] = (ready_times[pos] if pos < len(ready_times) else None,
                "proc_stage_next_ready_proxy_v1", str(ready) if ready is not None else None,
                stage["end_ns"], "stage exit; previous direct-stage end is input-ready proxy")
    for job in jobs["control"]:
        cb = job["callback"]
        release, completion = (cb["start_ns"], cb["end_ns"]) if cb else (None, None)
        specs[job["id"]] = (ns(release)+10_000_000 if release is not None else None,
            "control_callback_10ms_v1", release, completion, "Control proc_exit; budget starts at proc_enter")
    return specs


def read_csv(path):
    with Path(path).open(encoding="utf-8-sig", newline="") as handle:
        return list(csv.DictReader(handle))


def write_csv(path, rows, fields=None):
    fields = fields or list(dict.fromkeys(k for row in rows for k in row)) or ["status"]
    with Path(path).open("w", encoding="utf-8-sig", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        for row in rows:
            writer.writerow({k: json.dumps(v, ensure_ascii=False) if isinstance(v, (list, dict)) else v for k, v in row.items()})


def ns(value):
    return int(value) if value not in (None, "") else None


def delta_ms(end, start):
    return (ns(end) - ns(start)) / 1e6 if ns(end) is not None and ns(start) is not None else None


def quantile(values, q):
    ordered = sorted(values)
    if not ordered:
        return None
    pos = (len(ordered) - 1) * q
    low = int(pos)
    return ordered[low] + (ordered[min(low + 1, len(ordered) - 1)] - ordered[low]) * (pos - low)


def distribution(values):
    values = [v for v in values if v is not None]
    return {"count": len(values), "p50": quantile(values, .5), "p95": quantile(values, .95),
            "p99": quantile(values, .99), "max": max(values) if values else None,
            "method": "linear interpolation at (N-1)*q"}


def pack_payload(payload):
    """Lossless column/dictionary encoding; materialize only selected-frame nodes in UI.

    Short IDs are local to a source frame. original_id retains the full node key.
    Native ns strings go through the string dictionary, never JavaScript Numbers.
    """
    if payload.get("metadata", {}).get("codec"):
        return payload
    origin_key = "timeline_origin_ns" if all("timeline_origin_ns" in frame for frame in payload["frames"]) else "ingress_ns"
    frequencies = collections.Counter(k for frame in payload["frames"] for node in frame["nodes"] for k in node)
    frequencies["original_id"] = sum(len(f["nodes"]) for f in payload["frames"])
    columns = sorted(frequencies, key=lambda k: (-frequencies[k], k))
    string_fields = {k for frame in payload["frames"] for node in frame["nodes"] for k, value in node.items() if isinstance(value, str)}
    string_fields.update(("id", "parent_id", "original_id"))
    strings, string_index = [], {}

    def encode_string(value):
        if value not in string_index:
            string_index[value] = len(strings)
            strings.append(value)
        return string_index[value]

    result = {k: v for k, v in payload.items() if k != "frames"}
    result["schema_version"] = "runtime-tdfg-dashboard-v1-columnar"
    result["frames"] = []
    for frame in payload["frames"]:
        mapping = {node["id"]: "n" + str(i) for i, node in enumerate(frame["nodes"])}
        original_nodes = {node["id"]: node for node in frame["nodes"]}
        packed_frame = {k: v for k, v in frame.items() if k not in ("nodes", "edges", "control_uses", "planning_outputs")}
        packed_frame["nodes"] = []
        for node in frame["nodes"]:
            item = dict(node, original_id=node["id"], id=mapping[node["id"]])
            if item.get("parent_id") in mapping:
                item["parent_id"] = mapping[item["parent_id"]]
            derived = {"duration_ms": delta_ms(item.get("end_ns"), item.get("start_ns"))}
            for absolute, relative in (("start_ns", "start_ms"), ("end_ns", "end_ms"), ("deadline_ns", "deadline_ms"), ("publish_ns", "publish_ms"), ("callback_end_ns", "callback_end_ms"), ("deadline_completion_ns", "deadline_completion_ms")):
                derived[relative] = delta_ms(item.get(absolute), frame.get(origin_key))
            derive_keys = {k for k, value in derived.items() if k in item and item[k] == value}
            derive_keys.add("id")
            prefix = "w:" if item.get("frame_instance_id") is not None else "s:" if item.get("stage") else "j:"
            if item["original_id"] == prefix + str(item.get("event_id_begin") or item.get("event_id_end")):
                derive_keys.add("original_id")
            for key, other in (("label", "stage"), ("source_file", "source")):
                if key in item and other in item and item[key] == item[other]:
                    derive_keys.add(key)
            parent = original_nodes.get(node.get("parent_id"))
            if parent:
                for key in ("module", "pid", "tid", "trace_id", "proc_id"):
                    if key in item and key in parent and item[key] == parent[key]:
                        derive_keys.add(key)
            row = ["=" if k in derive_keys else encode_string(item[k]) if k in string_fields and isinstance(item.get(k), str) else item.get(k, "~") for k in columns]
            while row and row[-1] == "~":
                row.pop()
            packed_frame["nodes"].append(row)
        packed_frame["edges"] = [dict(e, source=mapping[e["source"]], target=mapping[e["target"]]) for e in frame["edges"]]
        packed_frame["control_uses"] = [dict(u, id=mapping[u["id"]], planning_node_id=mapping[u["planning_node_id"]]) for u in frame["control_uses"]]
        packed_frame["planning_outputs"] = [dict(p, planning_node_id=mapping[p["planning_node_id"]],
                                                  following_control_id=mapping.get(p.get("following_control_id"), p.get("following_control_id"))) for p in frame["planning_outputs"]]
        result["frames"].append(packed_frame)
    counters = [collections.Counter() for _ in columns]
    values_by_key = [{} for _ in columns]
    for frame in result["frames"]:
        for row in frame["nodes"]:
            for i in range(len(columns)):
                value = row[i] if i < len(row) else "~"
                key = json.dumps(value, ensure_ascii=False, separators=(",", ":"))
                counters[i][key] += 1
                values_by_key[i][key] = value
    defaults = [values_by_key[i][counter.most_common(1)[0][0]] for i, counter in enumerate(counters)]
    default_keys = [json.dumps(v, ensure_ascii=False, separators=(",", ":")) for v in defaults]
    for frame in result["frames"]:
        sparse = []
        for row in frame["nodes"]:
            cells = []
            for i in range(len(columns)):
                value = row[i] if i < len(row) else "~"
                if json.dumps(value, ensure_ascii=False, separators=(",", ":")) != default_keys[i]:
                    cells.extend((i, value))
            sparse.append(cells)
        frame["nodes"] = sparse
    prefixes, prefix_index, compact_strings = [], {}, []
    for value in strings:
        prefix = value.rsplit(":", 1)[0] + ":" if ":" in value and value.rsplit(":", 1)[1].isdigit() else value[:6] if value.isdecimal() and len(value) >= 15 else None
        if prefix and len(prefix) >= 6:
            if prefix not in prefix_index:
                prefix_index[prefix] = len(prefixes)
                prefixes.append(prefix)
            compact_strings.append([prefix_index[prefix], value[len(prefix):]])
        else:
            compact_strings.append(value)
    result["schema_version"] = "runtime-tdfg-dashboard-v2-sparse"
    result["metadata"] = dict(payload.get("metadata", {}), codec={"version": "node-sparse-v2", "node_columns": columns,
        "node_string_fields": sorted(string_fields), "node_strings": compact_strings, "node_string_prefixes": prefixes,
        "node_default_cells": defaults, "node_rows": "sparse_index_value_pairs", "missing_cell": "~", "derived_cell": "=",
        "node_derived_fields": {"duration_ms": ["end_ns", "start_ns"], "start_ms": ["start_ns", "$" + origin_key], "end_ms": ["end_ns", "$" + origin_key],
                                "deadline_ms": ["deadline_ns", "$" + origin_key], "publish_ms": ["publish_ns", "$" + origin_key], "callback_end_ms": ["callback_end_ns", "$" + origin_key],
                                "deadline_completion_ms": ["deadline_completion_ns", "$" + origin_key],
                                "id": {"kind": "local_id"}, "original_id": {"kind": "original_event_id"},
                                "label": {"kind": "copy", "field": "stage"}, "source_file": {"kind": "copy", "field": "source"},
                                **{k: {"kind": "parent", "field": k} for k in ("module", "pid", "tid", "trace_id", "proc_id")}},
        "original_id_field": "original_id"})
    return result


def unpack_payload(payload):
    """Restore the object schema and global IDs; used to verify round-trip fidelity."""
    codec = payload.get("metadata", {}).get("codec")
    if not codec:
        return payload
    result = {k: copy.deepcopy(v) for k, v in payload.items() if k not in ("frames", "metadata")}
    result["schema_version"] = "runtime-tdfg-dashboard-v1"
    extra_metadata = {k: copy.deepcopy(v) for k, v in payload.get("metadata", {}).items() if k != "codec"}
    if extra_metadata:
        result["metadata"] = extra_metadata
    string_fields = set(codec["node_string_fields"])

    def decode_string(index):
        value = codec["node_strings"][index]
        return codec["node_string_prefixes"][value[0]] + value[1] if isinstance(value, list) else value
    result["frames"] = []
    for frame in payload["frames"]:
        expanded = copy.deepcopy({k: v for k, v in frame.items() if k != "nodes"})
        expanded["nodes"] = []
        for row in frame["nodes"]:
            if codec.get("node_rows") == "sparse_index_value_pairs":
                cells = list(codec["node_default_cells"])
                for i in range(0, len(row), 2):
                    cells[row[i]] = row[i+1]
                row = cells
            node = {}
            for key, value in zip(codec["node_columns"], row):
                if value == codec["missing_cell"]:
                    continue
                node[key] = decode_string(value) if key in string_fields and isinstance(value, int) and not isinstance(value, bool) else value
            expanded["nodes"].append(node)
        for index, node in enumerate(expanded["nodes"]):
            if node.get("id") == codec.get("derived_cell"):
                node["id"] = "n" + str(index)
        local_nodes = {node["id"]: node for node in expanded["nodes"]}

        def resolve(node, key):
            value = node.get(key)
            if value != codec.get("derived_cell"):
                return value
            rule = codec["node_derived_fields"][key]
            if isinstance(rule, list):
                end, start = [frame.get(k[1:]) if k.startswith("$") else resolve(node, k) for k in rule]
                value = delta_ms(end, start)
            elif rule["kind"] == "original_event_id":
                prefix = "w:" if node.get("frame_instance_id") is not None else "s:" if node.get("stage") else "j:"
                value = prefix + str(resolve(node, "event_id_begin") or resolve(node, "event_id_end"))
            elif rule["kind"] == "copy":
                value = resolve(node, rule["field"])
            elif rule["kind"] == "parent":
                value = resolve(local_nodes[node["parent_id"]], rule["field"])
            else:
                raise ValueError("Unsupported derived field rule")
            node[key] = value
            return value

        for node in expanded["nodes"]:
            for key in list(node):
                if node[key] == codec.get("derived_cell"):
                    resolve(node, key)
        mapping = {node["id"]: node["original_id"] for node in expanded["nodes"]}
        for node in expanded["nodes"]:
            node["id"] = node.pop("original_id")
            if node.get("parent_id") in mapping:
                node["parent_id"] = mapping[node["parent_id"]]
        for edge in expanded["edges"]:
            edge["source"], edge["target"] = mapping[edge["source"]], mapping[edge["target"]]
        for use in expanded["control_uses"]:
            use["id"], use["planning_node_id"] = mapping[use["id"]], mapping[use["planning_node_id"]]
        for output in expanded["planning_outputs"]:
            output["planning_node_id"] = mapping[output["planning_node_id"]]
            if output.get("following_control_id") in mapping:
                output["following_control_id"] = mapping[output["following_control_id"]]
        result["frames"].append(expanded)
    return result


def message_key(row, edge):
    return row["channel"], row["trace_id"], row["input_seq" if edge == "in" else "output_seq"], row["data_ts_ns"]


def source_key(row):
    return row["trace_id"], row["data_ts_ns"]


def event_ref(row):
    return row.get("_file", row.get("module", "")) + ":" + row["event_id"]


def pair_stages(rows, worker=False):
    """Pair each invocation on its actual thread; retain incomplete endpoints.

    Worker identity uses the explicit activation/task/model/inference/obstacle/lane
    fields. Metric-valued Planning events are intentionally never timestamps.
    """
    stacks = collections.defaultdict(list)
    spans = []
    identities = [event_ref(r) for r in rows]
    if len(identities) != len(set(identities)):
        raise ValueError("Duplicate source event identity in stage input")
    for row in sorted(rows, key=lambda r: (int(r["event_id"]),)):
        phase = row["phase"]
        if not isinstance(phase, str) or not phase:
            raise ValueError("Missing phase in source event: " + event_ref(row))
        suffix = next((s for s in ("_enter", "_begin", "_exit", "_end", "_done", "_error") if phase.endswith(s)), None)
        if not suffix:
            continue
        name = phase[:-len(suffix)]
        if suffix == "_done" and name not in ("writer", "cmd_write"):
            continue
        identity = tuple(row.get(k, "") for k in ("pid", "tid", "trace_id", "proc_id"))
        if row.get("module") == "control" and name == "proc":
            # Proc begins before a trajectory is selected, with trace_id=0.
            identity = (row["pid"], row["tid"], row.get("proc_id", ""))
        if worker:
            identity += tuple(row.get(k, "") for k in ("frame_instance_id", "task_id", "model_call_id", "inference_id", "obstacle_id", "lane_sequence_index"))
        key = identity + (name,)
        if suffix in ("_enter", "_begin"):
            stacks[key].append(row)
        else:
            first = stacks[key].pop() if stacks[key] else None
            spans.append(make_span(first, row, name, worker))
    for key, pending in stacks.items():
        spans.extend(make_span(row, None, key[-1], worker) for row in pending)
    return spans


def make_span(first, last, name, worker):
    row = first or last
    start, end = ns(first["mono_ns"]) if first else None, ns(last["mono_ns"]) if last else None
    status = "complete" if first and last else "missing_exit" if first else "missing_enter"
    if first and last and end < start:
        raise ValueError("Negative stage duration: " + event_ref(first))
    if last and last["phase"].endswith("_error"):
        status = "error_termination"
    return {"id": ("w:" if worker else "s:") + event_ref(first or last), "stage": name,
            "start_ns": str(start) if start is not None else None, "end_ns": str(end) if end is not None else None,
            "duration_ms": delta_ms(end, start), "tid": row["tid"], "pid": row["pid"],
            "trace_id": row["trace_id"], "proc_id": row.get("proc_id", ""),
            "event_id_begin": event_ref(first) if first else None, "event_id_end": event_ref(last) if last else None,
            "source_file": row.get("_source", row.get("_file", row.get("module", ""))),
            "status": status, "frame_instance_id": row.get("frame_instance_id"),
            "task_id": row.get("task_id"), "group_id": row.get("group_id"),
            "model_call_id": row.get("model_call_id"), "inference_id": row.get("inference_id"),
            "worker": worker}


class Builder:
    def __init__(self, analysis_dir, deadline_config=None):
        self.root = Path(analysis_dir).resolve()
        manifest_path = self.root / "run_manifest.json"
        self.manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        self.run = self.manifest["run_id"]
        self.used = {manifest_path}
        clock_path = self.root / "clock_alignment.json"
        clock_declaration = self.manifest.get("application_clock_domain")
        if clock_path.is_file():
            clock_metadata = json.loads(clock_path.read_text(encoding="utf-8"))
            if clock_metadata.get("run_id") != self.run:
                raise ValueError("Cross-run clock declaration")
            clock_source = clock_metadata.get("source_clock")
            if clock_declaration and clock_source and clock_declaration != clock_source:
                raise ValueError("Conflicting application clock declarations")
            clock_declaration = clock_declaration or clock_source
            self.used.add(clock_path)
        if clock_declaration != RAW:
            raise ValueError("This e2e_trace_v3 adapter requires an explicit CLOCK_MONOTONIC_RAW application clock declaration in run_manifest.application_clock_domain or same-run clock_alignment.source_clock")
        self.audit = []
        self.contexts = collections.defaultdict(list)
        self.event_rows = collections.defaultdict(list)
        self.stages = collections.defaultdict(list)
        self.jobs = collections.defaultdict(list)
        self.producer = collections.defaultdict(list)
        self.outputs = collections.defaultdict(list)
        self.job_by_event = {}
        self.enabled = {k: True for k in POLICIES}
        self.custom = []
        if deadline_config:
            config_path = Path(deadline_config).resolve()
            config = json.loads(config_path.read_text(encoding="utf-8"))
            self.used.add(config_path)
            for key, value in config.get("policies", {}).items():
                if key not in POLICIES or not isinstance(value, bool):
                    raise ValueError("Unknown policy or non-boolean flag: " + key)
                self.enabled[key] = value
            self.custom = config.get("node_budgets", [])
            for rule in self.custom:
                if not all(k in rule for k in ("module", "stage", "budget_ms", "policy_id", "evidence")) or not rule["evidence"]:
                    raise ValueError("node_budgets need module, stage, budget_ms, policy_id and evidence")
                budget = float(rule["budget_ms"])
                if rule.get("release", "start") != "start" or not math.isfinite(budget) or budget < 0:
                    raise ValueError("Explicit node budgets support nonnegative execution budgets from start only")

    def load(self, path):
        self.used.add(path)
        rows = read_csv(path)
        usable = []
        for index, row in enumerate(rows):
            if row.get("run_id") and row["run_id"] != self.run:
                raise ValueError("Cross-run input: " + str(path))
            if row.get("schema_version") and row["schema_version"] != "e2e_trace_v3":
                raise ValueError("Unsupported application trace schema: " + row["schema_version"])
            missing = [key for key, value in row.items() if value is None]
            if None in row or missing:
                relative = path.relative_to(self.root)
                is_trace = relative.parts[:2] == ("inputs", "trace")
                if None not in row and missing and index == len(rows)-1 and is_trace:
                    self.audit.append({"kind": "truncated_trace_csv_tail", "source_file": str(relative),
                                       "csv_record": index+2, "event_id": row.get("event_id"),
                                       "missing_fields": missing, "observed_row": dict(row),
                                       "action": "Excluded incomplete final record; original file unchanged; no endpoint inferred"})
                    continue
                raise ValueError(f"Malformed CSV record in {path}, record {index+2}: missing={missing}, extra_columns={row.get(None)}")
            for clock_field in ("timestamp_domain", "clockid", "clock_id", "clock_domain"):
                if row.get(clock_field) and row[clock_field] != RAW:
                    raise ValueError("Unsupported application clock domain in " + str(path) + ": " + row[clock_field])
            row["_file"] = path.stem
            row["_source"] = str(path.relative_to(self.root))
            usable.append(row)
        return usable

    def read_inputs(self):
        trace = self.root / "inputs" / "trace"
        for path in sorted((trace / "message_context").glob("*.csv")):
            rows = self.load(path)
            if rows:
                self.contexts[rows[0]["module"]].extend(rows)
        if not self.contexts[PERCEPTION[0][0]]:
            raise ValueError("No P1 message_context input source ledger")
        for path in sorted((trace / "events").glob("*.csv")):
            rows = self.load(path)
            if rows:
                module = rows[0]["module"]
                if module == "control":
                    keep = {"proc_enter", "proc_exit", "proc_ready", "solve_enter", "solve_exit", "check_input_enter", "check_input_exit", "cmd_write_enter", "cmd_write_done", "estop_trigger"}
                    rows = [r for r in rows if r["phase"] in keep]
                self.event_rows[module].extend(rows)
                self.stages[module].extend(pair_stages(rows))
        # Additional Perception extracts are partial evidence, never assumed full-run.
        for path in sorted(self.root.glob("*/perception_events/*.csv")):
            rows = self.load(path)
            if rows:
                module = rows[0]["module"]
                known = {event_ref(r): r for r in self.event_rows[module]}
                for row in rows:
                    previous = known.get(event_ref(row))
                    if previous and any(previous[k] != row[k] for k in ("phase", "mono_ns", "tid", "trace_id", "proc_id")):
                        raise ValueError("Conflicting partial-extract source event: " + event_ref(row))
                rows = [r for r in rows if event_ref(r) not in known]
                self.event_rows[module].extend(rows)
                self.stages[module].extend(pair_stages(rows))
        for path in sorted((trace / "prediction_worker_events").glob("*.csv")):
            self.stages["prediction"].extend(pair_stages(self.load(path), worker=True))
        self.parents = []
        for path in sorted((trace / "fusion_inputs").glob("*.csv")):
            self.parents.extend(self.load(path))
        self.frame_map = {}
        frame_path = self.root / "frame_instances.csv"
        if frame_path.exists():
            self.frame_map = {r["event_id_enter"]: r for r in self.load(frame_path)}
        self.records = collections.defaultdict(list)
        record_path = self.root / "inputs" / "record_message_index.csv"
        if record_path.exists():
            for r in self.load(record_path):
                self.records[(r["channel"], r["header_sequence_num"], r["header_lidar_timestamp"])].append(r)

    def build_jobs(self):
        for module, rows in self.contexts.items():
            if module in ("guardian", "perception.radar_detection"):
                continue
            inputs = sorted([r for r in rows if r["edge"] == "in"], key=lambda r: int(r["mono_ns"]))
            outs = sorted([r for r in rows if r["edge"] == "out"], key=lambda r: int(r["mono_ns"]))
            # A Fusion output binds its actual triggering input by process/proc_id.
            # Other modules preserve trace + source tag + pid + proc_id identities.
            groups = collections.defaultdict(list)
            for r in inputs:
                k = (r["pid"], r["proc_id"]) if module.endswith("multi_sensor_fusion") else (r["pid"], r["proc_id"], r["trace_id"], r["data_ts_ns"])
                groups[k].append(r)
            assigned = collections.defaultdict(list)
            for r in outs:
                k = (r["pid"], r["proc_id"]) if module.endswith("multi_sensor_fusion") else (r["pid"], r["proc_id"], r["trace_id"], r["data_ts_ns"])
                candidates = [x for x in groups[k] if int(x["mono_ns"]) <= int(r["mono_ns"])]
                if len(candidates) == 1:
                    assigned[event_ref(candidates[0])].append(r)
                elif candidates:
                    # Event ordering disambiguates repeated callback instances only
                    # when a unique latest input exists. Ambiguity remains audited.
                    latest = max(int(x["mono_ns"]) for x in candidates)
                    latest_rows = [x for x in candidates if int(x["mono_ns"]) == latest]
                    if len(latest_rows) == 1:
                        assigned[event_ref(latest_rows[0])].append(r)
                    else:
                        self.audit.append({"kind": "ambiguous_output", "module": module, "event_id": event_ref(r)})
                else:
                    self.audit.append({"kind": "output_without_input", "module": module, "event_id": event_ref(r)})
            spans_by_identity = collections.defaultdict(list)
            callbacks_by_proc = collections.defaultdict(list)
            worker_by_activation = collections.defaultdict(list)
            activations_by_trace = collections.defaultdict(set)
            for s in self.stages[module]:
                spans_by_identity[(s["pid"], s["proc_id"], s["trace_id"])].append(s)
                if s["stage"] == "proc":
                    callbacks_by_proc[(s["pid"], s["proc_id"], s["tid"])].append(s)
                if s["worker"]:
                    worker_by_activation[s["frame_instance_id"]].append(s)
                    activations_by_trace[(s["pid"], s["trace_id"])].add(s["frame_instance_id"])
            events_by_identity = collections.defaultdict(list)
            for e in self.event_rows[module]:
                events_by_identity[(e["pid"], e["proc_id"], e["trace_id"])].append(e)
            for inp in inputs:
                ident = (inp["pid"], inp["proc_id"], inp["trace_id"])
                cb = [s for s in spans_by_identity[ident] if s["stage"] == "proc" and s["tid"] == inp["tid"] and s["start_ns"] == inp["mono_ns"]]
                if module == "control":
                    cb = [s for s in spans_by_identity[ident] if s["stage"] == "proc" and s["tid"] == inp["tid"]]
                    if not cb:
                        # Control proc_enter has trace_id=0 before local_view is ready.
                        cb = callbacks_by_proc[(inp["pid"], inp["proc_id"], inp["tid"])]
                job = {"id": "j:" + event_ref(inp), "module": module, "input": inp,
                       "outputs": assigned[event_ref(inp)], "callback": cb[0] if len(cb) == 1 else None,
                       "stages": spans_by_identity[ident], "events": events_by_identity[ident]}
                # Same trace repeats: keep only stages beginning in this invocation.
                peers = groups[(inp["pid"], inp["proc_id"])] if module.endswith("multi_sensor_fusion") else groups[ident + (inp["data_ts_ns"],)]
                later = [int(r["mono_ns"]) for r in peers if int(r["mono_ns"]) > int(inp["mono_ns"])]
                upper = min(later) if later else None
                job["stages"] = [s for s in job["stages"] if ns(s["start_ns"] or s["end_ns"]) >= int(inp["mono_ns"]) and (upper is None or ns(s["start_ns"] or s["end_ns"]) < upper)]
                if module == "prediction":
                    fm = self.frame_map.get(event_ref(inp), {})
                    job["frame_index"] = int(fm["frame_index"]) if fm.get("frame_index") else len(self.jobs[module]) + 1
                    job["frame_uid"] = fm.get("frame_uid")
                    job["frame_instance_id"] = fm.get("frame_instance_id")
                    if not job["frame_instance_id"]:
                        activations = activations_by_trace[(inp["pid"], inp["trace_id"])]
                        if len(activations) == 1:
                            job["frame_instance_id"] = next(iter(activations))
                    # Worker identity, including tasks whose tail crosses callback exit.
                    job["stages"] += worker_by_activation.get(job["frame_instance_id"], [])
                self.jobs[module].append(job)
                self.job_by_event[event_ref(inp)] = job
                for out in job["outputs"]:
                    self.outputs[module].append((out, job))
                    self.producer[message_key(out, "out")].append(job)
        self.consumers = collections.defaultdict(list)
        for module in ("prediction", "planning", "control"):
            for job in self.jobs[module]:
                self.consumers[message_key(job["input"], "in")].append(job)

    def deadline(self, node, deadline, policy, completion=UNSET):
        if not self.enabled.get(policy, True):
            return
        node["deadline_policy_id"] = policy
        node["deadline_ns"] = str(deadline) if deadline is not None else None
        completion = ns(node.get("end_ns") if completion is UNSET else completion)
        node["deadline_miss"] = completion > deadline if deadline is not None and completion is not None else None
        node["signed_slack_ms"] = (deadline - completion) / 1e6 if deadline is not None and completion is not None else None
        node["deadline_status"] = "miss" if node["deadline_miss"] else "meet" if node["deadline_miss"] is False else "unavailable"

    def node_for_job(self, job):
        inp, outs, cb = job["input"], job["outputs"], job["callback"]
        out = min(outs, key=lambda r: int(r["mono_ns"])) if outs else None
        end = cb["end_ns"] if cb else out["mono_ns"] if out else None
        return {"id": job["id"], "label": dict(PERCEPTION).get(job["module"], "P7 Fusion" if job["module"].endswith("multi_sensor_fusion") else job["module"].title()),
                "module": job["module"], "kind": "control" if job["module"] == "control" else "module", "parent_id": None,
                "start_ns": inp["mono_ns"], "end_ns": end, "input_ns": inp["mono_ns"],
                "callback_start_ns": cb["start_ns"] if cb else None, "callback_end_ns": cb["end_ns"] if cb else None,
                "publish_ns": out["mono_ns"] if out else None, "duration_ms": delta_ms(end, inp["mono_ns"]),
                "tid": inp["tid"], "pid": inp["pid"], "proc_id": inp["proc_id"], "trace_id": inp["trace_id"],
                "sequence": out["output_seq"] if out else None, "input_sequence": inp["input_seq"],
                "status": "complete_callback" if cb and cb["end_ns"] else "input_to_writer_proxy" if out else "no_output_observed",
                "source": inp["_source"], "event_id_begin": event_ref(inp), "event_id_end": cb["event_id_end"] if cb else event_ref(out) if out else None,
                "publish_event_ids": [event_ref(r) for r in outs], "output_count": len(outs),
                "record_match_count": sum(len(self.records[(r["channel"], r["output_seq"], r["data_ts_ns"])]) for r in outs),
                "deadline_ns": None, "deadline_miss": None, "deadline_policy_id": None, "deadline_status": "not_configured",
                "endpoint_semantics": "Control proc_ready local_view selection" if job["module"] == "control" else "callback entry; Writer entry retained separately from callback exit"}

    def build(self):
        self.read_inputs()
        self.build_jobs()
        input_boundaries = {}
        for module, upstream in (("prediction", "perception.multi_sensor_fusion"), ("planning", "prediction")):
            stream = sorted(self.outputs[upstream], key=lambda pair: int(pair[0]["mono_ns"]))
            by_message = collections.defaultdict(list)
            for i, (out, _) in enumerate(stream):
                by_message[message_key(out, "out")].append((out["mono_ns"], int(stream[i+1][0]["mono_ns"]) if i+1 < len(stream) else None))
            for job in self.jobs[module]:
                matches = by_message[message_key(job["input"], "in")]
                input_boundaries[job["id"]] = matches[0] if len(matches) == 1 else (None, None)
        execution_deadlines = main_flow_deadline_specs(self.jobs, input_boundaries)
        self.execution_deadlines = execution_deadlines
        source_jobs = collections.defaultdict(list)
        for job in self.jobs[PERCEPTION[0][0]]:
            source_jobs[source_key(job["input"])].append(job)
        main_parents = collections.defaultdict(list)
        for r in self.parents:
            if r["is_main_sensor"] == "1" and r["sensor_kind"] == "lidar":
                main_parents[r["fusion_trace_id"]].append(r)
                key = (r["parent_trace_id"], r["frame_time_ns"])
                source_jobs.setdefault(key, [])
        fusion_jobs = collections.defaultdict(list)
        for out, job in self.outputs["perception.multi_sensor_fusion"]:
            for parent in main_parents[out["trace_id"]]:
                fusion_jobs[(parent["parent_trace_id"], parent["frame_time_ns"])].append(job)
        fusion_stream = sorted(self.outputs["perception.multi_sensor_fusion"], key=lambda q: int(q[0]["mono_ns"]))
        next_fusion = {event_ref(row): int(fusion_stream[i+1][0]["mono_ns"]) if i+1 < len(fusion_stream) else None for i, (row, _) in enumerate(fusion_stream)}
        p1_stream = sorted([int(j["input"]["mono_ns"]) for j in self.jobs[PERCEPTION[0][0]]])
        next_p1 = {value: p1_stream[i+1] if i+1 < len(p1_stream) else None for i, value in enumerate(p1_stream)}
        by_module_source = {}
        for module, _ in PERCEPTION:
            grouped = collections.defaultdict(list)
            for job in self.jobs[module]:
                grouped[source_key(job["input"])].append(job)
            by_module_source[module] = grouped
        ready_by_job = {}
        for key in source_jobs:
            for index, (module, _) in enumerate(PERCEPTION):
                for job in by_module_source[module][key]:
                    if index == 0:
                        ready_by_job[job["id"]] = int(job["input"]["mono_ns"])
                    else:
                        predecessors = [out for prev in by_module_source[PERCEPTION[index-1][0]][key] for out in prev["outputs"] if out["channel"] == job["input"]["channel"]]
                        ready_by_job[job["id"]] = int(predecessors[0]["mono_ns"]) if len(predecessors) == 1 else None
            for job in fusion_jobs[key]:
                predecessors = [out for prev in by_module_source[PERCEPTION[-1][0]][key] for out in prev["outputs"]]
                ready_by_job[job["id"]] = int(predecessors[0]["mono_ns"]) if len(predecessors) == 1 else None
        stage_next = {}
        for module in [m for m, _ in PERCEPTION] + ["perception.multi_sensor_fusion"]:
            ready = sorted({ready_by_job[j["id"]] for j in self.jobs[module] if ready_by_job.get(j["id"]) is not None})
            for job in self.jobs[module]:
                r = ready_by_job.get(job["id"])
                pos = bisect.bisect_right(ready, r) if r is not None else len(ready)
                stage_next[job["id"]] = ready[pos] if pos < len(ready) else None
        control_stream = sorted(self.jobs["control"], key=lambda j: int(j["input"]["mono_ns"]))
        control_position = {j["id"]: i for i, j in enumerate(control_stream)}
        frames = []
        sorted_sources = sorted(source_jobs, key=lambda k: (min([int(j["input"]["mono_ns"]) for j in source_jobs[k]] or [10**30]), int(k[1]), k[0]))
        for index, key in enumerate(sorted_sources, 1):
            starts = [int(j["input"]["mono_ns"]) for j in source_jobs[key]]
            origin = min(starts) if starts else None
            frame = {"id": self.run + ":lidar:" + key[0] + ":" + key[1], "source_index": index,
                     "source_trace_id": key[0], "source_timestamp_ns": key[1], "source_clock_domain": "SENSOR_HEADER_UNVERIFIED",
                     "ingress_ns": str(origin) if origin is not None else None, "physical_e2e_ms": None,
                     "physical_e2e_unavailable_reason": SOURCE_REASON, "ingress_to_control_ms": None,
                     "nodes": [], "edges": [], "control_uses": [], "planning_outputs": [], "issues": [], "prediction_frame_indices": []}
            nodes = frame["nodes"]
            sensor_id = "sensor:" + key[0]
            nodes.append({"id": sensor_id, "label": "LiDAR source header", "module": "sensor", "kind": "source", "parent_id": None,
                          "start_ns": None, "end_ns": None, "duration_ms": None, "tid": None, "status": "physical_time_unverified",
                          "source_timestamp_ns": key[1], "deadline_ns": None, "deadline_miss": None, "deadline_policy_id": None})
            visited = {}

            def add_job(job):
                if job["id"] in visited:
                    return visited[job["id"]]
                node = self.node_for_job(job)
                nodes.append(node)
                visited[job["id"]] = node
                if job.get("frame_index") is not None:
                    frame["prediction_frame_indices"].append(job["frame_index"])
                if job["module"].startswith("perception."):
                    ready = ready_by_job.get(job["id"])
                    node["release_ns"] = str(ready) if ready is not None else None
                    self.deadline(node, stage_next.get(job["id"]), "perception_stage_next_ready_proxy_v1", node["publish_ns"])
                    node["deadline_completion_ns"] = node["publish_ns"]
                    node["deadline_completion_semantics"] = "Writer entry proxy"
                for span in job["stages"]:
                    if span["stage"] == "proc":
                        continue
                    child = {k: v for k, v in span.items() if k not in ("worker",)}
                    child.update(label=span["stage"], module=job["module"], kind="stage", parent_id=node["id"],
                                 deadline_ns=None, deadline_miss=None, deadline_policy_id=None, deadline_status="not_configured",
                                 source=span["source_file"])
                    nodes.append(child)
                # Parent is temporal containment on the same thread, not a causal edge.
                children = [n for n in nodes if n.get("parent_id") == node["id"]]
                for child in children:
                    if child["start_ns"] is None or child["end_ns"] is None:
                        continue
                    containers = [p for p in children if p is not child and p["tid"] == child["tid"] and p["start_ns"] is not None and p["end_ns"] is not None and int(p["start_ns"]) <= int(child["start_ns"]) and int(p["end_ns"]) >= int(child["end_ns"]) and int(p["end_ns"]) - int(p["start_ns"]) > int(child["end_ns"]) - int(child["start_ns"])]
                    if containers:
                        child["parent_id"] = min(containers, key=lambda p: int(p["end_ns"]) - int(p["start_ns"]))["id"]
                return node

            def link(a, b, relation, evidence, causal=True):
                frame["edges"].append({"source": a["id"], "target": b["id"], "relation": relation,
                                      "verified": True, "causal_precedence": causal, "evidence": evidence})

            for module, _ in PERCEPTION:
                for job in by_module_source[module][key]:
                    node = add_job(job)
                    if module == PERCEPTION[0][0]:
                        link(nodes[0], node, "INHERITS_HEADER", event_ref(job["input"]), False)
                    else:
                        predecessors = [p for p in visited.values() if p["module"] == PERCEPTION[[m for m, _ in PERCEPTION].index(module)-1][0]]
                        for prev in predecessors:
                            prior_job = next(j for j in self.jobs[prev["module"]] if j["id"] == prev["id"])
                            for out in prior_job["outputs"]:
                                if out["channel"] == job["input"]["channel"] and out["data_ts_ns"] == job["input"]["data_ts_ns"]:
                                    link(prev, node, "CONSUMES", "trace + source tag + exact transport channel; seq=0 is not unique")
            for fusion in dict((j["id"], j) for j in fusion_jobs[key]).values():
                fn = add_job(fusion)
                for prev in list(visited.values()):
                    if prev["module"] == PERCEPTION[-1][0]:
                        link(prev, fn, "CONSUMES", "main LiDAR parent identity + Fusion proc_id triggering input; diagnostic channel alias verified in existing source audit")
                pipeline_due = next_p1.get(origin) if origin is not None else None
                pipeline = {"id": "pipeline:" + fusion["id"], "label": "Perception pipeline", "module": "perception.pipeline", "kind": "metric", "parent_id": None,
                            "start_ns": str(origin) if origin is not None else None, "end_ns": fn["publish_ns"], "tid": None,
                            "duration_ms": delta_ms(fn["publish_ns"], origin), "status": "observed_pipeline"}
                self.deadline(pipeline, pipeline_due, "perception_next_p1_proxy_v1")
                nodes.append(pipeline)
                for f_out in fusion["outputs"]:
                    for pred in self.consumers[message_key(f_out, "out")]:
                        pn = add_job(pred)
                        link(fn, pn, "CONSUMES", "channel + trace + sequence + source tag; " + event_ref(f_out) + " -> " + event_ref(pred["input"]))
                        self.deadline(pn, next_fusion[event_ref(f_out)], "prediction_next_real_fusion_v1", pn["callback_end_ns"])
                        pn["deadline_completion_ns"] = pn["callback_end_ns"]
                        pn["deadline_completion_semantics"] = "Prediction proc_exit"
                        pn["release_ns"] = f_out["mono_ns"]
                        pn["response_ms"] = delta_ms(pn["callback_end_ns"], f_out["mono_ns"])
                        for p_out in pred["outputs"]:
                            for planning in self.consumers[message_key(p_out, "out")]:
                                pln = add_job(planning)
                                link(pn, pln, "CONSUMES", "channel + trace + sequence + source tag; actual callback argument, not proof of trigger")
                                for out in planning["outputs"]:
                                    uses = sorted(self.consumers[message_key(out, "out")], key=lambda j: int(j["input"]["mono_ns"]))
                                    positions = [control_position[j["id"]] for j in uses]
                                    following = control_stream[positions[-1]+1] if positions and positions[-1]+1 < len(control_stream) else None
                                    contiguous = bool(positions) and positions == list(range(positions[0], positions[-1]+1))
                                    proc_contiguous = bool(uses) and int(uses[-1]["input"]["proc_id"]) - int(uses[0]["input"]["proc_id"]) + 1 == len(uses)
                                    censored = not (contiguous and proc_contiguous and following is not None and message_key(following["input"], "in") != message_key(out, "out"))
                                    msgid = "message:" + event_ref(out)
                                    output = {"id": msgid, "planning_node_id": pln["id"], "sequence": out["output_seq"], "publish_ns": out["mono_ns"],
                                              "control_use_count": len(uses), "additional_reuses": max(len(uses)-1, 0), "reuse_count_status": "observed_lower_bound_or_gaps" if censored else "complete_observed_contiguous_block",
                                              "verified_solve_count": 0, "following_control_id": following["id"] if following else None}
                                    frame["planning_outputs"].append(output)
                                    for ordinal, control in enumerate(uses, 1):
                                        cn = add_job(control)
                                        solves = [s for s in control["stages"] if s["stage"] == "solve" and s["status"] == "complete" and ns(s["start_ns"]) >= int(control["input"]["mono_ns"])]
                                        verified = len(solves) == 1
                                        output["verified_solve_count"] += verified
                                        link(pln, cn, "CONSUMES", "Planning message channel + trace + sequence + source tag; Control proc_ready local_view selection and solve evidence retained")
                                        frame["control_uses"].append({"id": cn["id"], "planning_message_id": msgid, "planning_node_id": pln["id"],
                                            "sequence": out["output_seq"], "use_index": ordinal, "is_first": ordinal == 1,
                                            "start_ns": control["input"]["mono_ns"], "end_ns": cn["end_ns"], "tid": cn["tid"], "proc_id": cn["proc_id"],
                                            "verified_solve": verified, "solve_start_ns": solves[0]["start_ns"] if verified else None,
                                            "solve_end_ns": solves[0]["end_ns"] if verified else None, "input_event_id": event_ref(control["input"]), "reuse_count_status": output["reuse_count_status"],
                                            "selection_status": "verified_solve" if verified else "estop_trigger_observed" if any(e["phase"] == "estop_trigger" for e in control["events"]) else "selected_without_verified_solve"})
            for node in nodes:
                if node["id"] in execution_deadlines:
                    due, policy, release, completion, semantics = execution_deadlines[node["id"]]
                    self.deadline(node, due, policy, completion)
                    if self.enabled.get(policy, True):
                        node.update(release_ns=release, deadline_completion_ns=completion,
                                    deadline_completion_semantics=semantics)
                        if policy == "control_callback_10ms_v1":
                            node["execution_ms"] = delta_ms(completion, release)
                for rule in self.custom:
                    if node["module"] == rule["module"] and node.get("stage", "proc") == rule["stage"]:
                        start = ns(node.get("start_ns"))
                        due = start + round(float(rule["budget_ms"]) * 1e6) if start is not None else None
                        self.deadline(node, due, rule["policy_id"], node.get("end_ns"))
                        node["release_ns"] = node.get("start_ns")
                        node["deadline_completion_ns"] = node.get("end_ns")
                        node["deadline_completion_semantics"] = "node end_ns endpoint"
                        node["deadline_evidence"] = rule["evidence"]
                        node["deadline_release_semantics"] = "configured execution budget from node start"
                if node.get("deadline_ns") is not None and "deadline_completion_ns" not in node:
                    node["deadline_completion_ns"] = node.get("end_ns")
                    node["deadline_completion_semantics"] = "node end_ns endpoint"
                for field, relative in (("start_ns", "start_ms"), ("end_ns", "end_ms"), ("deadline_ns", "deadline_ms"), ("publish_ns", "publish_ms"), ("callback_end_ns", "callback_end_ms"), ("deadline_completion_ns", "deadline_completion_ms")):
                    node[relative] = delta_ms(node.get(field), origin)
            for use in frame["control_uses"]:
                use["start_ms"] = delta_ms(use["start_ns"], origin)
                use["end_ms"] = delta_ms(use["end_ns"], origin)
            actual = [u for u in frame["control_uses"] if u["verified_solve"]]
            frame["control_use_count"] = len(frame["control_uses"])
            frame["verified_control_solve_count"] = len(actual)
            frame["additional_reuses"] = sum(p["additional_reuses"] for p in frame["planning_outputs"])
            frame["planning_output_count"] = len(frame["planning_outputs"])
            frame["prediction_frame_indices"] = sorted(set(frame["prediction_frame_indices"]))
            frame["first_control_ns"] = min((u["start_ns"] for u in frame["control_uses"]), key=int, default=None)
            frame["first_verified_solve_control_ns"] = min((u["start_ns"] for u in actual), key=int, default=None)
            frame["ingress_to_verified_solve_control_ms"] = delta_ms(frame["first_verified_solve_control_ns"], origin)
            frame["ingress_to_control_ms"] = delta_ms(frame["first_control_ns"], origin)
            frame["miss_count"] = sum(n.get("deadline_miss") is True for n in nodes)
            frame["unknown_deadline_count"] = sum(n.get("deadline_miss") is None for n in nodes)
            frame["status"] = "verified_control_consumption" if actual else "control_selected_without_verified_solve" if frame["control_uses"] else "no_control_consumption_observed"
            if not starts:
                frame["issues"].append("P1 ingress unavailable at collection boundary; source retained from Fusion main-parent ledger")
            if not any(n["module"] == "prediction" and n["kind"] == "module" for n in nodes):
                frame["issues"].append("No matching Prediction callback observed; not evidence of a confirmed skip")
            if not frame["control_uses"]:
                frame["issues"].append("No matching actual Control selection observed in capture")
            if any(p["reuse_count_status"] != "complete_observed_contiguous_block" for p in frame["planning_outputs"]):
                frame["issues"].append("Control reuse count is observed-only; capture tail or gaps may censor totals")
            frames.append(frame)
        return self.finish(frames)

    def finish(self, frames):
        matched_controls = {u["id"] for f in frames for u in f["control_uses"]}
        unmatched_controls = []
        all_solve_count = 0
        control_executions = []
        planning_times = [int(j["input"]["mono_ns"]) for j in self.jobs["planning"]] + [int(r["mono_ns"]) for r, _ in self.outputs["planning"]]
        for job in self.jobs["control"]:
            due, policy, release, completion, semantics = self.execution_deadlines[job["id"]]
            enabled = self.enabled[policy]
            control_executions.append({"id": job["id"], "pid": job["input"]["pid"], "tid": job["input"]["tid"],
                "callback_start_ns": release, "callback_end_ns": completion, "execution_ms": delta_ms(completion, release),
                "deadline_ns": str(due) if due is not None and enabled else None, "deadline_policy_id": policy if enabled else None,
                "deadline_miss": ns(completion) > due if due is not None and completion is not None and enabled else None,
                "signed_slack_ms": delta_ms(due, completion) if enabled else None, "source_linked": job["id"] in matched_controls})
            solves = [s for s in job["stages"] if s["stage"] == "solve" and s["status"] == "complete" and ns(s["start_ns"]) >= int(job["input"]["mono_ns"])]
            verified = len(solves) == 1
            all_solve_count += verified
            if job["id"] not in matched_controls:
                row = job["input"]
                producers = self.producer.get(message_key(row, "in"), [])
                coverage = "before_observed_planning_coverage" if planning_times and int(row["mono_ns"]) < min(planning_times) else "after_observed_planning_coverage" if planning_times and int(row["mono_ns"]) > max(planning_times) else "within_observed_planning_time_span"
                unmatched_controls.append({"kind": "unmatched_control_selection", "control_id": job["id"], "input_event_id": event_ref(row),
                    "input_raw_ns": row["mono_ns"], "planning_trace_id": row["trace_id"], "planning_sequence": row["input_seq"], "source_timestamp_ns": row["data_ts_ns"],
                    "channel": row["channel"], "pid": row["pid"], "tid": row["tid"], "proc_id": row["proc_id"], "verified_solve": verified,
                    "solve_start_ns": solves[0]["start_ns"] if verified else None, "solve_end_ns": solves[0]["end_ns"] if verified else None,
                    "planning_context_coverage": coverage, "planning_context_start_ns": str(min(planning_times)) if planning_times else None,
                    "planning_context_end_ns": str(max(planning_times)) if planning_times else None,
                    "reason": "exact Planning message producer not observed in captured context (capture boundary or missing producer)" if not producers else "Planning producer observed but no complete main-LiDAR source lineage was recovered"})
        self.audit.extend(unmatched_controls)
        deadlines = collections.defaultdict(dict)
        nodes = []
        for frame in frames:
            for node in frame["nodes"]:
                nodes.append(node)
                if node.get("deadline_policy_id"):
                    deadlines[node["deadline_policy_id"]][node["id"]] = node
        deadline_summary = []
        for policy, values in deadlines.items():
            values = list(values.values())
            known = [n for n in values if n.get("deadline_miss") is not None]
            misses = sum(n["deadline_miss"] for n in known)
            deadline_summary.append({"policy_id": policy, "instance_count": len(values), "evaluable_count": len(known),
                                     "miss_count": misses, "unknown_count": len(values)-len(known), "miss_rate": misses/len(known) if known else None})
        summary = {"frame_count": len(frames), "consumed_frame_count": sum(f["control_use_count"] > 0 for f in frames),
                   "observed_p1_source_count": sum(f["ingress_ns"] is not None for f in frames),
                   "boundary_only_source_count": sum(f["ingress_ns"] is None for f in frames),
                   "control_selection_count": sum(f["control_use_count"] for f in frames), "verified_control_solve_count": sum(f["verified_control_solve_count"] for f in frames),
                   "node_count": len(nodes), "metrics": {"physical_e2e_ms": distribution([]),
                       "ingress_to_control_ms": distribution([f["ingress_to_control_ms"] for f in frames])}, "deadline_by_policy": deadline_summary,
                   "incomplete_stage_count": sum(n.get("kind") == "stage" and n.get("status") != "complete" for n in nodes)}
        summary["control_context_audit"] = {"all_selection_count": len(self.jobs["control"]), "matched_selection_count": len(matched_controls),
            "unmatched_selection_count": len(unmatched_controls), "all_verified_solve_count": all_solve_count,
            "unmatched_verified_solve_count": sum(r["verified_solve"] for r in unmatched_controls)}
        summary["control_execution_10ms"] = {"instance_count": len(control_executions),
            "evaluable_count": sum(r["deadline_miss"] is not None for r in control_executions),
            "miss_count": sum(r["deadline_miss"] is True for r in control_executions)}
        application_coverage = []
        for module, rows in self.contexts.items():
            times = [int(r["mono_ns"]) for r in rows]
            if times:
                application_coverage.append({"module": module, "clock_domain": RAW, "start_ns": str(min(times)), "end_ns": str(max(times)),
                    "context_event_count": len(rows), "input_count": sum(r["edge"] == "in" for r in rows), "output_count": sum(r["edge"] == "out" for r in rows),
                    "coverage_semantics": "observed full cached application stream; independent of the historical selected system-attribution window"})
        sources = []
        for path in sorted(self.used):
            with path.open("rb") as handle:
                digest = hashlib.file_digest(handle, "sha256").hexdigest()
            sources.append({"path": str(path), "relative_path": str(path.relative_to(self.root)) if path.is_relative_to(self.root) else None,
                            "size_bytes": path.stat().st_size, "sha256": digest})
        return {"schema_version": "runtime-tdfg-dashboard-v1", "run": {"run_id": self.run, "analysis_dir": str(self.root),
                    "clock_domain": RAW, "collection_status": self.manifest.get("collection_status"), "physical_source_time_calibrated": False},
                "definitions": {"physical_e2e_ms": "physical LiDAR generation to first actual Control proc_ready selection of the linked Planning trajectory; unavailable: " + SOURCE_REASON,
                    "ingress_to_control_ms": "Orin P1 input context to first Control proc_ready selecting a matching Planning message; verified solve count reported separately",
                    "control_use_count": "Actual proc_ready selection count; verify solve count separately",
                    "additional_reuses": "Per Planning message max(observed Control selections - 1, 0), summed over outputs; first use of a new Planning trajectory is not reuse",
                    "percentiles": "linear interpolation at (N-1)*q; excludes unavailable values; P95/P99 are statistical markers, not deadlines",
                    "time_units": "raw absolute ns serialized as strings; relative start_ms/end_ms/deadline_ms computed with integer ns subtraction before division",
                    "deadline_policies": POLICIES, "internal_stage_deadlines": "Direct Prediction/Planning stages use next-ready update proxies; Control callbacks use 10ms from proc_enter; nested stages unconfigured unless explicitly budgeted. Parent deadline never inherited.",
                    "record_semantics": "record receipt/header identity cross-check only; receiver realtime is never used as actual Control consumption or compared with RAW",
                    "stage_semantics": "inclusive real wall spans on actual software TIDs; asynchronous stages may extend outside callback; sums are not CPU or critical-path time",
                    "limits": [SOURCE_REASON, "Perception full stream contains message input/Writer-entry; proc_exit only where original events available", "Fusion other cached sensor parents are not proven algorithm inputs", "Application-only dashboard: no scheduler/GPU causal attribution", "Missing outputs or consumption are observed absence in capture, not confirmed drop"]},
                "summary": summary, "frames": frames, "audit": {"sources": sources, "issues": self.audit, "application_coverage": application_coverage, "control_executions": control_executions,
                    "policy_config": {"policies": self.enabled, "node_budgets": self.custom}, "original_inputs_modified": False}}


def build_dashboard(analysis_dir, output_dir, deadline_config=None, source_sync_evidence=None, source_is_generation_time=False):
    if source_is_generation_time and not source_sync_evidence:
        raise ValueError("Source generation time requires source_sync_evidence in the Python API")
    payload = Builder(analysis_dir, deadline_config).build()
    out = Path(output_dir).resolve()
    out.mkdir(parents=True, exist_ok=True)
    if source_sync_evidence:
        from source_clock import apply_source_clock
        report = apply_source_clock(payload, analysis_dir, out, source_sync_evidence, source_is_generation_time)
        payload["definitions"]["source_header_alignment"] = report
        payload["audit"]["sources"].append({"path": report["source"], "relative_path": "clock_snapshots.csv", "size_bytes": Path(report["source"]).stat().st_size, "sha256": report["sha256"]})
        if report.get("preparation_source"):
            payload["audit"]["sources"].append(report["preparation_source"])
        if source_is_generation_time:
            payload["summary"]["metrics"]["physical_e2e_ms"] = distribution([frame["physical_e2e_ms"] for frame in payload["frames"]])
            payload["run"]["generation_time_basis"] = "user_defined_source_header"
            payload["definitions"]["physical_e2e_ms"] = "User-defined physical sensor generation at source header, mapped REALTIME to RAW, to first actual Control proc_ready selection. Cross-host synchronization is user-reported; physical generation semantics and cross-host error were not independently measured."
            payload["definitions"]["timeline_origin_ns"] = "Mapped source generation time in application RAW ns; relative coordinates use this origin. Null mapping keeps relative coordinates unavailable; ingress_ns remains the original P1 input timestamp."
    from record_business import build_record_business, load_lane_map
    payload["record_business"] = build_record_business(payload, analysis_dir)
    payload["lane_map"] = load_lane_map(analysis_dir, payload["run"]["run_id"])
    if payload["lane_map"].get("audit", {}).get("geometry_source"):
        payload["audit"]["sources"].append(payload["lane_map"]["audit"]["geometry_source"])
    payload["audit"]["sources"].extend(payload["record_business"]["audit"]["sources"])
    (out / "record_business_audit.json").write_text(json.dumps(payload["record_business"]["audit"], ensure_ascii=False, indent=2), encoding="utf-8")
    write_csv(out / "record_overlap_audit.csv", [{"frame_id": frame["id"], "source_index": frame["source_index"],
        "source_timestamp_ns": frame["source_timestamp_ns"], "record_status": business["status"],
        "matched_perception_messages": sum(m["matched"] for m in business["perception"]["messages"]),
        "matched_prediction_messages": sum(m["matched"] for m in business["prediction"]["messages"]),
        "matched_planning_messages": sum(p["record_matched"] for p in business["planning"]),
        "matched_control_messages": sum(c["record_matched"] for c in business["controls"]),
        "spatial_geometry_available": business["spatial_alignment_verified"]}
        for frame in payload["frames"] for business in [payload["record_business"]["frames"][frame["id"]]]])
    packed = pack_payload(payload)
    if unpack_payload(packed) != payload:
        raise ValueError("Packed payload round-trip differs from source statistics")
    payload_path = out / "dashboard_data.json"
    payload_path.write_text(json.dumps(packed, ensure_ascii=False, separators=(",", ":"), allow_nan=False), encoding="utf-8")
    packing_audit = {"passed": True, "method": "field-for-field complete object payload equality after unpack", "node_count": payload["summary"]["node_count"],
                     "frame_count": len(payload["frames"]), "packed_bytes": payload_path.stat().st_size, "string_dictionary_entries": len(packed["metadata"]["codec"]["node_strings"])}
    (out / "packing_validation.json").write_text(json.dumps(packing_audit, ensure_ascii=False, indent=2), encoding="utf-8")
    frames = payload["frames"]
    write_csv(out / "source_frame_ledger.csv", [{k: v for k, v in f.items() if k not in ("nodes", "edges", "control_uses", "planning_outputs")} for f in frames])
    write_csv(out / "node_instances.csv", [dict(frame_id=f["id"], source_index=f["source_index"], **n) for f in frames for n in f["nodes"]])
    write_csv(out / "message_edges.csv", [dict(frame_id=f["id"], **e) for f in frames for e in f["edges"]])
    write_csv(out / "control_consumption.csv", [dict(frame_id=f["id"], **u) for f in frames for u in f["control_uses"]])
    write_csv(out / "planning_output_reuse.csv", [dict(frame_id=f["id"], **p) for f in frames for p in f["planning_outputs"]])
    write_csv(out / "deadline_audit.csv", [dict(frame_id=f["id"], **{k: n.get(k) for k in ("id", "module", "stage", "release_ns", "deadline_ns", "deadline_completion_ns", "deadline_policy_id", "deadline_miss", "signed_slack_ms", "deadline_status")}) for f in frames for n in f["nodes"] if n.get("deadline_policy_id")])
    write_csv(out / "input_manifest.csv", payload["audit"]["sources"])
    write_csv(out / "application_coverage.csv", payload["audit"]["application_coverage"])
    write_csv(out / "control_execution_deadlines.csv", payload["audit"]["control_executions"])
    write_csv(out / "unmatched_control.csv", [r for r in payload["audit"]["issues"] if r["kind"] == "unmatched_control_selection"])
    write_csv(out / "trace_input_issues.csv", [r for r in payload["audit"]["issues"] if r["kind"] == "truncated_trace_csv_tail"])
    (out / "audit.json").write_text(json.dumps({"summary": payload["summary"], **payload["audit"]}, ensure_ascii=False, indent=2), encoding="utf-8")
    return payload


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--analysis-dir", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--deadline-config", type=Path)
    parser.add_argument("--data-only", action="store_true", help="Export JSON/CSV without building the HTML dashboard")
    parser.add_argument("--source-is-generation-time", action="store_true", help="Use source header as physical generation time and timeline origin; pre-run clock synchronization is user-confirmed")
    parser.add_argument("--node", help="Node executable override for the Data app HTML renderer")
    parser.add_argument("--data-plugin-root", help="Data plugin root override for HTML rendering")
    args = parser.parse_args()
    sync_evidence = DEFAULT_SOURCE_SYNC_EVIDENCE if args.source_is_generation_time else None
    payload = build_dashboard(args.analysis_dir, args.output_dir, args.deadline_config, sync_evidence, args.source_is_generation_time)
    if not args.data_only:
        from render_dashboard import render
        packed = json.loads((args.output_dir / "dashboard_data.json").read_text(encoding="utf-8"))
        render(packed, args.output_dir, node=args.node, data_plugin_root=args.data_plugin_root)
    print(json.dumps(payload["summary"], ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
