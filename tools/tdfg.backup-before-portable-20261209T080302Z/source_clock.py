"""Run-local REALTIME -> RAW mapping; cross-host synchronization is explicit evidence."""
import bisect
import csv
import hashlib
import json
from fractions import Fraction
from pathlib import Path


def interpolate(value, pairs):
    """Interpolate integer clock offsets without converting epoch ns to float."""
    pairs = sorted(pairs)
    if len(pairs) < 2 or not pairs[0][0] <= value <= pairs[-1][0]:
        return None
    i = min(max(1, bisect.bisect_right([p[0] for p in pairs], value)), len(pairs)-1)
    x0, y0 = pairs[i-1]
    x1, y1 = pairs[i]
    return value + round(Fraction(y0-x0) + Fraction(value-x0, x1-x0)*((y1-x1)-(y0-x0)))


def apply_source_clock(payload, analysis_dir, output_dir, sync_evidence, source_is_generation_time=False):
    if source_is_generation_time and not sync_evidence:
        raise ValueError("Source generation time requires source_sync_evidence in the Python API")
    path = Path(analysis_dir)/"clock_snapshots.csv"
    with path.open(encoding="utf-8-sig") as handle:
        rows = list(csv.DictReader(handle))
    run = payload["run"]["run_id"]
    if any(r["run_id"] != run for r in rows):
        raise ValueError("Clock snapshot run mismatch")
    preparation = None
    preparation_path = Path(analysis_dir) / "clock_preparation_validation.json"
    inferred = any(r.get("source_kind") == "inferred_from_trace_anchor" for r in rows)
    if inferred or preparation_path.is_file():
        if not preparation_path.is_file():
            raise ValueError("Derived trace-anchor clocks require independent preparation validation")
        preparation = json.loads(preparation_path.read_text(encoding="utf-8"))
        if (preparation.get("run_id") != run or preparation.get("status") != "passed"
                or preparation.get("snapshots_sha256") != hashlib.sha256(path.read_bytes()).hexdigest()):
            raise ValueError("Trace-anchor clock preparation failed, is stale, or belongs to another run")
    if len(rows) < 2:
        raise ValueError("At least two current-run clock observations are required")
    pairs = sorted((int(r["realtime_ns"]), int(r["raw_ns"])) for r in rows)
    if any(x1 <= x0 or y1 <= y0 for (x0, y0), (x1, y1) in zip(pairs, pairs[1:])):
        raise ValueError("Clock observations must increase strictly in both domains")
    train = pairs[::2]
    checks = []
    for realtime, raw in pairs[1::2]:
        estimated = interpolate(realtime, train)
        checks.append({"realtime_ns": str(realtime), "observed_raw_ns": str(raw),
                       "estimated_raw_ns": str(estimated) if estimated is not None else None,
                       "residual_ns": estimated-raw if estimated is not None else None})
    residuals = [c["residual_ns"] for c in checks if c["residual_ns"] is not None]
    passed = len(residuals) >= 10 and max(map(abs, residuals)) <= 100000
    report = {"run_id": run, "source": str(path.resolve()), "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
              "direction": "Orin CLOCK_REALTIME -> application CLOCK_MONOTONIC_RAW",
              "method": "piecewise linear integer offset interpolation; no extrapolation",
              "fit_snapshot_indices": "even rows", "validation_snapshot_indices": "odd rows",
              "validation_count": len(residuals), "max_abs_residual_ns": max(map(abs, residuals), default=None),
              "tolerance_ns": 100000, "host_mapping_pass": passed,
              "realtime_range_ns": [str(pairs[0][0]), str(pairs[-1][0])],
              "knots_realtime_raw_ns": [[str(a), str(b)] for a,b in pairs],
              "cross_host_sync_evidence": sync_evidence or None,
              "cross_host_status": "user_reported_success_no_saved_measurement" if sync_evidence else "unverified",
              "cross_host_error_bound_ns": None, "physical_generation_semantics_verified": False,
              "generation_time_basis": "user_defined_source_header" if source_is_generation_time else None,
              "source_alignment_status": ("user_defined_generation_time" if source_is_generation_time else "provisional") if passed and sync_evidence else "unavailable",
              "scope": "Header position assumes bridge REALTIME equals Orin REALTIME; host holdout error does not bound cross-host error. Physical generation semantics are user-defined when explicitly enabled, not independently verified."}
    report["observation_basis"] = "inferred_from_trace_anchor" if inferred else "clock_snapshots"
    if preparation is not None:
        report["preparation"] = preparation
        report["preparation_source"] = {"path": str(preparation_path.resolve()),
                                        "relative_path": preparation_path.name,
                                        "size_bytes": preparation_path.stat().st_size,
                                        "sha256": hashlib.sha256(preparation_path.read_bytes()).hexdigest()}
    audit = []
    for frame in payload["frames"]:
        header = int(frame["source_timestamp_ns"])
        mapped = interpolate(header, pairs) if passed and sync_evidence else None
        node = next(n for n in frame["nodes"] if n["kind"] == "source")
        node.update(source_timestamp_ns=str(header), source_clock_domain="BRIDGE_REALTIME_ASSUMED",
                    clock_alignment_status="provisional_user_reported_sync" if mapped is not None else "unavailable",
                    clock_alignment_evidence=sync_evidence or None,
                    clock_alignment_reason=report["scope"], cross_host_error_bound_ns=None)
        frame["source_header_aligned_raw_ns"] = str(mapped) if mapped is not None else None
        frame["source_header_to_ingress_ms"] = (int(frame["ingress_ns"])-mapped)/1e6 if mapped is not None and frame["ingress_ns"] else None
        frame["source_header_to_control_ms"] = (int(frame["first_control_ns"])-mapped)/1e6 if mapped is not None and frame.get("first_control_ns") else None
        if mapped is not None:
            node.update(start_ns=str(mapped), end_ns=str(mapped), duration_ms=0,
                        start_ms=(mapped-int(frame["ingress_ns"]))/1e6 if frame["ingress_ns"] else None,
                        end_ms=(mapped-int(frame["ingress_ns"]))/1e6 if frame["ingress_ns"] else None,
                        status="header_point_provisional")
        if source_is_generation_time:
            frame.update(timeline_origin_ns=str(mapped) if mapped is not None else None,
                         timeline_origin_basis="source_generation_time",
                         source_clock_domain="BRIDGE_REALTIME",
                         generation_time_basis="user_defined_source_header",
                         generation_time_ns=str(header), generation_time_raw_ns=str(mapped) if mapped is not None else None,
                         physical_e2e_ms=frame["source_header_to_control_ms"],
                         physical_e2e_endpoint_basis="user_defined_source_header_to_actual_control_selection",
                         physical_e2e_unavailable_reason="source clock mapping unavailable or outside snapshot coverage" if mapped is None else "no actual Control selection observed" if frame.get("first_control_ns") is None else None)
            node.update(generation_time_basis="user_defined_source_header", generation_time_ns=str(header),
                        generation_time_raw_ns=str(mapped) if mapped is not None else None,
                        generation_time_clock_domain="BRIDGE_REALTIME",
                        clock_alignment_status="user_reported_sync" if mapped is not None else "unavailable",
                        status="generation_time_point" if mapped is not None else "generation_time_mapping_unavailable")
            # Move only origin-relative coordinates. Absolute endpoints, durations,
            # signed slack, response measures and deadline decisions remain intact.
            for item in [*frame["nodes"], *frame.get("control_uses", [])]:
                for relative, absolute in (("start_ms", "start_ns"), ("end_ms", "end_ns"),
                                           ("deadline_ms", "deadline_ns"), ("publish_ms", "publish_ns"),
                                           ("callback_start_ms", "callback_start_ns"), ("callback_end_ms", "callback_end_ns"),
                                           ("release_ms", "release_ns"), ("deadline_completion_ms", "deadline_completion_ns")):
                    if relative in item or absolute in item:
                        value = item.get(absolute)
                        item[relative] = (int(value)-mapped)/1e6 if value is not None and mapped is not None else None
        audit.append({k:frame.get(k) for k in ("source_index", "source_timestamp_ns", "source_header_aligned_raw_ns", "ingress_ns", "source_header_to_ingress_ms", "source_header_to_control_ms", "timeline_origin_ns", "generation_time_basis", "generation_time_ns", "generation_time_raw_ns", "physical_e2e_ms")})
    report["mapped_sources"] = sum(r["source_header_aligned_raw_ns"] is not None for r in audit)
    report["ingress_before_header_count"] = sum(r["source_header_to_ingress_ms"] is not None and r["source_header_to_ingress_ms"] < 0 for r in audit)
    report["holdout_checks"] = checks
    out = Path(output_dir)
    (out/"source_clock_validation.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    with (out/"source_clock_alignment.csv").open("w", newline="", encoding="utf-8-sig") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(audit[0]))
        writer.writeheader()
        writer.writerows(audit)
    payload["source_clock_validation"] = report
    return report
