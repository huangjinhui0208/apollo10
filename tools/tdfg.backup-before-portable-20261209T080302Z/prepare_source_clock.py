"""Prepare run-local clock candidates from trace anchors and check independent logs.

The resulting CSV is not a collection of independent clock snapshots.  Its
REALTIME coordinate is reconstructed from the sensor time plus ingress age;
the separate P1 log check is required before the candidates may be used.
"""
from __future__ import annotations

import bisect
import collections
import csv
import hashlib
import json
import re
from decimal import Decimal
from pathlib import Path

from source_clock import interpolate


P1 = "perception.pointcloud_preprocess"
LOG_P1 = re.compile(
    r" (\d+) pointcloud_preprocess_component\.cc:\d+\] "
    r"Enter pointcloud preprocess component, message timestamp: ([0-9.]+) "
    r"current timestamp: ([0-9.]+)"
)
LOG_P1_START = re.compile(
    r" (\d+) pointcloud_preprocess_component\.cc:\d+\] "
    r"FRAME:Preprocess:Start:msg_time\[([0-9.]+)\]:sensor\[([^\]]+)\]"
    r":cur_time\[([0-9.]+)\]"
)


def _ns(value, multiplier):
    number = Decimal(value)
    if not number.is_finite():
        raise ValueError("Non-finite trace-anchor or log time")
    return round(number * multiplier)


def _source(path):
    with path.open("rb") as handle:
        digest = hashlib.file_digest(handle, "sha256").hexdigest()
    return {"path": str(path.resolve()), "sha256": digest, "size_bytes": path.stat().st_size}


def _rows(path, run_id):
    with path.open(encoding="utf-8-sig", newline="") as handle:
        for line, row in enumerate(csv.DictReader(handle), 2):
            if row.get("run_id") != run_id or row.get("schema_version") != "e2e_trace_v3":
                raise ValueError("Clock preparation requires same-run e2e_trace_v3 rows: " + str(path))
            for clock_field in ("timestamp_domain", "clockid", "clock_id", "clock_domain"):
                if row.get(clock_field) and row[clock_field] != "CLOCK_MONOTONIC_RAW":
                    raise ValueError("Clock preparation requires CLOCK_MONOTONIC_RAW: " + str(path))
            yield line, row


def _independent_logs(raw, run_id, anchors, pairs, sources):
    by_identity = collections.defaultdict(list)
    for anchor in anchors:
        if anchor["sensor_kind"] == "lidar":
            by_identity[(anchor["pid"], anchor["trace_id"])].append(anchor)
    by_thread = collections.defaultdict(list)
    for path in sorted((raw / "trace/message_context").glob("perception.pointcloud_preprocess.*.csv")):
        sources.append(_source(path))
        for line, row in _rows(path, run_id):
            if row["edge"] != "in" or row["module"] != P1:
                continue
            candidates = by_identity[(row["pid"], row["trace_id"])]
            if len(candidates) != 1:
                continue
            anchor = candidates[0]
            sensor_ns = _ns(anchor["sensor_time_sec"], 10**9)
            item = {"sensor_ns": sensor_ns, "raw_ns": int(row["mono_ns"]),
                    "sensor_id": anchor["sensor_id"],
                    "pid": row["pid"], "tid": row["tid"], "trace_id": row["trace_id"],
                    "context_path": str(path.resolve()), "context_row": line,
                    "anchor_path": anchor["source_path"], "anchor_row": anchor["source_row"]}
            by_thread[(row["pid"], row["tid"])].append(item)
    for rows in by_thread.values():
        rows.sort(key=lambda row: row["sensor_ns"])
    sensor_keys = {key: [r["sensor_ns"] for r in rows] for key, rows in by_thread.items()}
    checks, unmatched = [], []
    logs = sorted((raw / "log").glob("perception.log.INFO.*"))
    for path in logs:
        sources.append(_source(path))
        pid_match = re.search(r"\.(\d+)$", path.name)
        pid = pid_match.group(1) if pid_match else None
        enters, starts = [], collections.defaultdict(list)
        enter_lines = collections.defaultdict(list)
        with path.open(encoding="utf-8", errors="replace") as handle:
            for line_no, text in enumerate(handle, 1):
                match = LOG_P1.search(text)
                if match:
                    enters.append((line_no, match.groups()))
                    enter_lines[match.group(1)].append(line_no)
                start = LOG_P1_START.search(text)
                if start:
                    tid, sensor, sensor_id, wall = start.groups()
                    starts[tid].append({"line": line_no, "sensor_ns": _ns(sensor, 10**9),
                                        "sensor_id": sensor_id, "wall_ns": _ns(wall, 10**9), "wall": wall})
        for line_no, (tid, sensor, wall) in enters:
            sensor_ns, wall_ns = _ns(sensor, 10**9), _ns(wall, 10**9)
            candidates = []
            # Printed sensor timestamps have six fractional digits.  Match
            # their precision interval and TID, never nearest wall time.
            for key in ([(pid, tid)] if pid is not None else [k for k in by_thread if k[1] == tid]):
                keys = sensor_keys.get(key, [])
                left, right = bisect.bisect_left(keys, sensor_ns - 600), bisect.bisect_right(keys, sensor_ns + 600)
                candidates.extend(by_thread.get(key, [])[left:right])
            identity = {"log_path": str(path.resolve()), "log_line": line_no, "pid": pid, "tid": tid,
                        "sensor_time_sec_printed": sensor, "current_time_sec_printed": wall,
                        "log_realtime_ns": str(wall_ns)}
            if len(candidates) != 1:
                unmatched.append({**identity, "reason": "no_unique_sensor_identity_and_tid", "candidate_count": len(candidates)})
                continue
            event = candidates[0]
            mapped = interpolate(wall_ns, pairs)
            if mapped is None:
                unmatched.append({**identity, "reason": "log_outside_anchor_clock_coverage"})
                continue
            thread_enters = enter_lines[tid]
            next_index = bisect.bisect_right(thread_enters, line_no)
            next_enter = thread_enters[next_index] if next_index < len(thread_enters) else float("inf")
            interval_ends = [s for s in starts[tid] if line_no < s["line"] < next_enter
                             and s["sensor_id"] == event["sensor_id"]
                             and abs(s["sensor_ns"] - sensor_ns) <= 600]
            if len(interval_ends) > 1:
                unmatched.append({**identity, "reason": "ambiguous_preprocess_start_interval", "candidate_count": len(interval_ends)})
                continue
            end = interval_ends[0] if interval_ends else None
            upper = interpolate(end["wall_ns"], pairs) if end else mapped
            if upper is None or upper < mapped:
                unmatched.append({**identity, "reason": "invalid_or_uncovered_preprocess_start_interval"})
                continue
            # Enter samples CLOCK_REALTIME before APOLLO_TRACE_INPUT; the
            # InternalProc Start sample follows it.  The input should lie in
            # that interval.  Enter-to-input time includes real application
            # work and logging, so it is not a same-instant clock residual.
            observed = event["raw_ns"]
            residual = observed - mapped if observed < mapped else observed - upper if observed > upper else 0
            checks.append({**identity, **{k: v for k, v in event.items() if k != "sensor_ns"},
                           "raw_ns": str(observed), "mapped_log_raw_ns": str(mapped),
                           "event_minus_log_ns": observed - mapped,
                           "validation_method": "enter_to_preprocess_start_interval" if end else "near_enter_fallback",
                           "interval_lower_raw_ns": str(mapped), "interval_upper_raw_ns": str(upper),
                           "interval_lower_realtime_ns": str(wall_ns),
                           "interval_upper_realtime_ns": str(end["wall_ns"] if end else wall_ns),
                           "start_log_line": end["line"] if end else None,
                           "start_current_time_sec_printed": end["wall"] if end else None,
                           "interval_residual_ns": residual, "interval_excess_ns": abs(residual)})
    failures = [c for c in checks if c["interval_excess_ns"] > 250000]
    return {"passed": len(checks) >= 10 and not failures, "required_count": 10,
            "validation_count": len(checks), "tolerance_ns": 250000,
            "sensor_identity_tolerance_ns": 600,
            "method": "same PID/TID and unique sensor identity; input context inside mapped Enter-to-Preprocess-Start interval; near-Enter fallback only when Start is absent",
            "max_abs_delta_ns": max((abs(c["event_minus_log_ns"]) for c in checks), default=None),
            "max_interval_excess_ns": max((c["interval_excess_ns"] for c in checks), default=None),
            "interval_validation_count": sum(c["validation_method"] == "enter_to_preprocess_start_interval" for c in checks),
            "near_enter_fallback_count": sum(c["validation_method"] == "near_enter_fallback" for c in checks),
            "support": (len(checks) - len(failures)) / len(checks) if checks else None,
            "log_file_count": len(logs), "checks": checks, "failures": failures, "unmatched": unmatched,
            "scope": "Enter-to-input delta and max_abs_delta_ns include intervening application and logging time, not clock error. The interval is bounded by ordered same-thread clock samples. Interval excess is checked against tolerance; support is not a clock-error bound."}


def prepare_anchor_clock(raw: Path, stage: Path, run_id: str):
    """Write candidate clocks and validation; failed checks never become passes."""
    raw, stage = Path(raw).resolve(), Path(stage)
    stage.mkdir(parents=True, exist_ok=True)
    report = {"run_id": run_id, "status": "unavailable", "basis": "inferred_from_trace_anchor",
              "method": "REALTIME = Decimal(sensor_time_sec)*1e9 + Decimal(ingress_ms)*1e6; RAW = preproc_enter_ns",
              "application_clock_domain": "CLOCK_MONOTONIC_RAW",
              "application_clock_evidence": {
                  "schema_version": "e2e_trace_v3",
                  "basis": "Version-specific e2e_trace_v3 adapter contract: application mono_ns and anchor preproc_enter_ns use MonoNowNs/CLOCK_MONOTONIC_RAW.",
                  "capture_binary_source_equivalence_verified": False,
                  "limitation": "No capture-time binary or source hash was provided; schema and run-local timing checks support the contract, not binary equivalence."},
              "sources": [], "snapshots_file": "clock_snapshots.csv", "snapshots_sha256": None,
              "validation": {}, "limits": [
                  "These rows are reconstructed trace-anchor candidates, not independently collected clock snapshots.",
                  "The local-host checks do not establish server-to-Orin synchronization or a cross-host error bound.",
                  "Source generation semantics and cross-host sync evidence remain explicit caller inputs."]}
    anchors = []
    for path in sorted((raw / "trace/trace_anchor").glob("*.csv")):
        report["sources"].append(_source(path))
        pid = re.search(r"\.(\d+)$", path.stem)
        if pid is None:
            raise ValueError("Trace-anchor file must identify its process PID: " + str(path))
        for line, row in _rows(path, run_id):
            sensor_time, ingress = Decimal(row["sensor_time_sec"]), Decimal(row["ingress_ms"])
            if not sensor_time.is_finite() or not ingress.is_finite():
                raise ValueError("Non-finite trace anchor")
            # Round only once, after adding both Decimal terms.
            wall_ns = round(sensor_time * 10**9 + ingress * 10**6)
            anchors.append({"run_id": run_id, "realtime_ns": str(wall_ns), "raw_ns": str(int(row["preproc_enter_ns"])),
                            "source_kind": "inferred_from_trace_anchor", "source_path": str(path.resolve()),
                            "source_row": line, "pid": pid.group(1), "trace_id": row["trace_id"],
                            "sensor_kind": row["sensor_kind"], "sensor_id": row["sensor_id"],
                            "source_timestamp_ns": row["data_ts_ns"], "sensor_time_sec": row["sensor_time_sec"],
                            "ingress_ms": row["ingress_ms"]})
    if not anchors:
        report["reason"] = "No same-run trace_anchor rows are available"
    else:
        anchors.sort(key=lambda row: (int(row["realtime_ns"]), int(row["raw_ns"])))
        snapshot = stage / "clock_snapshots.csv"
        with snapshot.open("w", encoding="utf-8", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(anchors[0]))
            writer.writeheader()
            writer.writerows(anchors)
        report["snapshots_sha256"] = _source(snapshot)["sha256"]
        report["candidate_count"] = len(anchors)
        pairs = [(int(row["realtime_ns"]), int(row["raw_ns"])) for row in anchors]
        ordered = all(x1 > x0 and y1 > y0 for (x0, y0), (x1, y1) in zip(pairs, pairs[1:]))
        checks = []
        if ordered:
            for wall, observed in pairs[1::2]:
                estimated = interpolate(wall, pairs[::2])
                checks.append({"realtime_ns": str(wall), "observed_raw_ns": str(observed),
                               "estimated_raw_ns": str(estimated) if estimated is not None else None,
                               "residual_ns": estimated - observed if estimated is not None else None})
        residuals = [r["residual_ns"] for r in checks if r["residual_ns"] is not None]
        holdout = {"passed": ordered and len(residuals) >= 10 and max(map(abs, residuals), default=0) <= 100000,
                   "fit_indices": "even rows after REALTIME sort", "validation_indices": "odd rows after REALTIME sort",
                   "strictly_increasing_clocks": ordered, "validation_count": len(residuals), "required_count": 10,
                   "tolerance_ns": 100000, "max_abs_residual_ns": max(map(abs, residuals), default=None), "checks": checks}
        report["validation"]["holdout"] = holdout
        independent = _independent_logs(raw, run_id, anchors, pairs, report["sources"]) if ordered else {
            "passed": False, "validation_count": 0, "reason": "Clock candidates are not strictly increasing"}
        report["validation"]["independent_p1_log"] = independent
        if holdout["passed"] and independent["passed"]:
            report.update(status="passed", reason="Trace-anchor holdout and independent P1 log checks passed")
        elif not ordered:
            report.update(status="failed", reason="Clock candidates are not strictly increasing")
        elif len(residuals) < 10 or independent["validation_count"] < 10:
            report["reason"] = "Insufficient holdout or independent P1 log evidence"
        else:
            report.update(status="failed", reason="Trace-anchor holdout or independent P1 log check failed")
    (stage / "clock_preparation_validation.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    return report
