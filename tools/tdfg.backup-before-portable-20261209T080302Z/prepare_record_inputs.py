"""Prepare the decoded Record tables used by the existing TDFG builder.

Files called ``*_raw.jsonl`` in the current extractor are CSVs with a multiline
raw_json column. Real JSON Lines exports are supported as well. Source files are
read only; no nearest-time association or zero-message inference is performed.
"""
from __future__ import annotations

import collections
import csv
import hashlib
import json
import math
from pathlib import Path
import shutil


csv.field_size_limit(2**30)
CHANNELS = {"perception": "/apollo/perception/obstacles", "prediction": "/apollo/prediction",
            "planning": "/apollo/planning", "control": "/apollo/control"}
TABLES = {
    "04_prediction_perception/perception_obstacles.csv": "perception",
    "04_prediction_perception/prediction_obstacles.csv": "prediction",
    "04_prediction_perception/prediction_trajectories.csv": "prediction",
    "02_planning/planning_header.csv": "planning",
    "02_planning/planning_trajectory_summary.csv": "planning",
    "02_planning/planning_trajectory_points.csv": "planning",
    "02_planning/planning_decision.csv": "planning",
    "02_planning/planning_obstacle_decision.csv": "planning",
    "03_control/control_header.csv": "control",
    "03_control/control_command.csv": "control",
    "03_control/control_lon_debug.csv": "control",
    "03_control/control_lat_debug.csv": "control",
    "03_control/control_current_target_point.csv": "control",
    "03_control/control_chassis_feedback.csv": "control",
}


def provenance(path):
    with path.open("rb") as handle:
        digest = hashlib.file_digest(handle, "sha256").hexdigest()
    return {"path": str(path.resolve()), "size_bytes": path.stat().st_size, "sha256": digest}


def _identity_check(row, path, run_id, record_files, channel=None):
    if row.get("run_id") and row["run_id"] != run_id:
        raise ValueError(f"Cross-run Record row: {path}")
    if record_files is not None and row.get("record_file") not in record_files:
        raise ValueError(f"Record row outside extraction record_files: {path}: {row.get('record_file')}")
    if channel and row.get("channel") != channel:
        raise ValueError(f"Unexpected channel in {path}: {row.get('channel')}")


def _raw_rows(path):
    with path.open(encoding="utf-8-sig", newline="") as handle:
        first = handle.read(1)
        handle.seek(0)
        if first == "{":
            for rowno, line in enumerate(handle, 1):
                if line.strip():
                    yield rowno, json.loads(line)
        else:
            reader = csv.DictReader(handle)
            if "raw_json" not in (reader.fieldnames or []):
                raise ValueError(f"Expected raw_json CSV or JSON Lines: {path}")
            for rowno, row in enumerate(reader, 2):
                yield rowno, row


def _write_headers(source, destination, module, run_id, record_files):
    channel, count = CHANNELS[module], 0
    obstacle_field = "perception_obstacle" if module == "perception" else "prediction_obstacle"
    destination.parent.mkdir(parents=True, exist_ok=True)
    with destination.open("w", encoding="utf-8", newline="\n") as handle:
        for rowno, original in _raw_rows(source):
            row = dict(original)
            raw = row.pop("raw_json", None)
            data = json.loads(raw) if isinstance(raw, str) else raw if raw is not None else row
            header = data.get("header", {})
            # Protobuf omits default scalar values. Preserve integer strings;
            # epoch nanoseconds must never pass through float conversion.
            seq, tag = str(header.get("sequence_num", 0)), str(header.get("lidar_timestamp", 0))
            for key, value in (("header_sequence_num", seq), ("header_lidar_timestamp", tag)):
                if row.get(key) not in (None, "") and str(row[key]) != value:
                    raise ValueError(f"Raw header identity conflicts with extracted columns: {source}:{rowno}:{key}")
                row[key] = value
            row.setdefault("channel", channel)
            _identity_check(row, source, run_id, record_files, channel)
            obstacles = data.get(obstacle_field, [])
            if not isinstance(obstacles, list):
                raise ValueError(f"Expected obstacle array: {source}:{rowno}")
            kept = {k: v for k, v in row.items() if k != obstacle_field}
            kept.update(run_id=run_id, source_file=str(source.resolve()), source_csv_row=rowno,
                        header=header, obstacle_count=len(obstacles))
            handle.write(json.dumps(kept, ensure_ascii=False, separators=(",", ":")) + "\n")
            count += 1
    return count


def _stats(values):
    values = sorted(value for value in values if math.isfinite(value))
    if not values:
        return {"n": 0, "min": None, "median": None, "p95": None, "max": None}
    def quantile(q):
        position = (len(values)-1)*q
        lo = int(position)
        return values[lo] + (values[min(lo+1, len(values)-1)]-values[lo])*(position-lo)
    return {"n": len(values), "min": values[0], "median": quantile(.5), "p95": quantile(.95), "max": values[-1]}


def validate_record_coordinates(record_dir, run_id, analysis_dir=None):
    """Check observed geometry by message; one sparse layer cannot veto another.

    The message coordinate contract is Apollo map/world XY. Checks establish
    consistency of the observed rows only, with their sample counts retained;
    they are not temporal alignment or capture-time binary equivalence.
    """
    record_dir = Path(record_dir)
    report = {"schema_version": "record-coordinate-validation-v2", "run_id": run_id,
              "coordinate_frame": "map", "status": "unavailable", "sources": [],
              "messages": {"planning": [], "prediction": []}, "missing_tables": [],
              "basis": "Apollo map/world XY message contract; current-run same-message Prediction geometry and Planning heading consistency",
              "limits": ["Geometric consistency does not independently prove capture-time binary/source equivalence.",
                         "No axis flip, rotation, spatial or temporal nearest-neighbor join is used.",
                         "Trajectory points and obstacles are messages, not simultaneous physical ground truth.",
                         "Sparse checks apply to the observed messages; they do not certify unseen messages."],
              "thresholds": {"minimum_prediction_checks": 1, "prediction_first_point_limit_m": 2,
                             "minimum_planning_checks": 1, "planning_heading_limit_rad": .1}}

    def read(path, *, json_lines=False):
        if not path.is_file():
            report["missing_tables"].append(str(path.relative_to(record_dir.parent)))
            return []
        source = provenance(path)
        if analysis_dir is not None:
            source["path"] = str(path.relative_to(analysis_dir))
        report["sources"].append(source)
        with path.open(encoding="utf-8-sig", newline="") as handle:
            return [json.loads(line) for line in handle if line.strip()] if json_lines else list(csv.DictReader(handle))

    def key(row, module):
        return (str(row.get("record_file") or ""), str(row.get("channel") or CHANNELS[module]),
                str(row.get("header_sequence_num") or ""), str(row.get("header_lidar_timestamp") or ""))

    def grouped(rows, module):
        result = collections.defaultdict(list)
        for row in rows:
            result[key(row, module)].append(row)
        return result

    def message(identity, rows):
        return {"identity": list(identity[1:]), "record_file": identity[0], "status": "unavailable",
                "point_count": len(rows), "invalid_numeric_rows": 0, "reason": None,
                "evidence_basis": "Apollo map/world message coordinate contract; observed geometry only"}

    def numeric(row, required, optional=()):
        try:
            values = {field: float(row[field]) for field in required}
            values.update({field: float(row[field]) for field in optional if row.get(field) not in (None, "")})
            return values if all(math.isfinite(value) for value in values.values()) else None
        except (KeyError, TypeError, ValueError):
            return None

    planning_points_path = record_dir / "02_planning/planning_trajectory_points.csv"
    plans = grouped(read(planning_points_path), "planning")
    plan_headers = grouped(read(record_dir / "02_planning/planning_header.csv"), "planning")
    plan_summaries = grouped(read(record_dir / "02_planning/planning_trajectory_summary.csv"), "planning")
    headings = []
    for identity in sorted(set(plans) | set(plan_headers) | set(plan_summaries)):
        rows, summaries = plans[identity], plan_summaries[identity]
        item = message(identity, rows)
        report["messages"]["planning"].append(item)
        if len(summaries) > 1 or len(plan_headers[identity]) > 1:
            item["reason"] = "Ambiguous planning message identity"
            continue
        expected = None
        if summaries:
            try:
                expected = int(summaries[0]["trajectory_point_size"])
            except (KeyError, TypeError, ValueError):
                item.update(status="failed", reason="Invalid declared trajectory point count")
                continue
        item["declared_point_count"] = expected
        parsed = []
        for row in rows:
            point = numeric(row, ("traj_x", "traj_y", "traj_theta", "traj_relative_time"))
            try:
                index = int(row["point_index"])
            except (KeyError, TypeError, ValueError):
                point = None
            if point is None:
                item["invalid_numeric_rows"] += 1
            else:
                parsed.append((index, point))
        if item["invalid_numeric_rows"]:
            item.update(status="failed", reason="Nonfinite or invalid planning point values")
            continue
        indices = sorted(index for index, _ in parsed)
        if len(indices) != len(set(indices)) or any(index < 0 for index in indices):
            item.update(status="failed", reason="Duplicate or negative planning point index")
            continue
        if expected is not None and expected != len(rows):
            item["reason"] = "Observed planning point count differs from declared count"
            continue
        if not rows:
            item.update(status="empty" if expected == 0 else "unavailable",
                        reason="Declared empty planning trajectory" if expected == 0 else "No observed planning geometry")
            continue
        if indices != list(range(len(indices))):
            item["reason"] = "Planning point indices are incomplete"
            continue
        future = [point for _, point in sorted(parsed) if point["traj_relative_time"] >= 0]
        error = None
        if future:
            anchor = future[0]
            for point in future[1:]:
                dx, dy = point["traj_x"]-anchor["traj_x"], point["traj_y"]-anchor["traj_y"]
                if math.hypot(dx, dy) >= .01:
                    error = abs(math.remainder(math.atan2(dy, dx)-anchor["traj_theta"], 2*math.pi))
                    headings.append(error)
                    break
        item.update(heading_check_count=int(error is not None), heading_error_rad=error)
        if error is not None and error > .1:
            item.update(status="failed", reason="Planning heading is inconsistent with its future path")
        else:
            item.update(status="usable", reason="Observed heading check passed" if error is not None else "Finite map-coordinate geometry; no nondegenerate future segment",
                        evidence_basis="Apollo map/world contract + own future-path heading" if error is not None else "Apollo map/world contract + finite stationary or historical geometry")

    objects = grouped(read(record_dir / "04_prediction_perception/prediction_obstacles.csv"), "prediction")
    prediction_points_path = record_dir / "04_prediction_perception/prediction_trajectories.csv"
    forecasts = grouped(read(prediction_points_path), "prediction")
    prediction_headers = grouped(read(record_dir.parent / "record_prediction_headers.jsonl", json_lines=True), "prediction")
    distances, ambiguous_count = [], 0
    for identity in sorted(set(objects) | set(forecasts) | set(prediction_headers)):
        rows = forecasts[identity]
        item = message(identity, rows)
        item["trajectory_checks"] = []
        report["messages"]["prediction"].append(item)
        by_object = collections.defaultdict(list)
        for row in objects[identity]:
            by_object[str(row["obstacle_id"])].append(row)
        ambiguous_count += sum(len(group) > 1 for group in by_object.values())
        by_trajectory = collections.defaultdict(list)
        for row in rows:
            index = row.get("trajectory_index")
            by_trajectory[(str(row["obstacle_id"]), str(index) if index is not None else "")].append(row)
        for (obstacle_id, trajectory_index), points in sorted(by_trajectory.items()):
            check = {"obstacle_id": obstacle_id, "trajectory_index": trajectory_index, "point_count": len(points),
                     "status": "unavailable", "reason": None, "invalid_numeric_rows": 0, "first_point_distance_m": None,
                     "evidence_basis": "Apollo map/world contract + same-message obstacle and trajectory first point"}
            item["trajectory_checks"].append(check)
            try:
                if int(trajectory_index) < 0:
                    raise ValueError("negative trajectory index")
            except (TypeError, ValueError, OverflowError):
                check.update(status="failed", reason="Invalid or negative prediction trajectory index", invalid_numeric_rows=len(points))
                item["invalid_numeric_rows"] += len(points)
                continue
            parsed = []
            for row in points:
                point = numeric(row, ("pred_x", "pred_y"), ("pred_theta", "pred_relative_time"))
                try:
                    index = int(row["point_index"])
                except (KeyError, TypeError, ValueError):
                    point = None
                if point is None:
                    check["invalid_numeric_rows"] += 1
                else:
                    parsed.append((index, point))
            item["invalid_numeric_rows"] += check["invalid_numeric_rows"]
            if check["invalid_numeric_rows"]:
                check.update(status="failed", reason="Nonfinite or invalid prediction point values")
                continue
            indices = sorted(index for index, _ in parsed)
            if len(indices) != len(set(indices)) or any(index < 0 for index in indices):
                check.update(status="failed", reason="Duplicate or negative prediction point index")
                continue
            if indices != list(range(len(indices))):
                check["reason"] = "Prediction point indices are incomplete"
                continue
            candidates = by_object.get(obstacle_id, [])
            if len(candidates) != 1:
                check["reason"] = "Missing or ambiguous same-message obstacle center"
                continue
            center = numeric(candidates[0], ("x", "y"))
            if center is None:
                check.update(status="failed", reason="Nonfinite or invalid same-message obstacle center", invalid_obstacle_centers=1)
                continue
            first = min(parsed, key=lambda point: point[0])[1]
            distance = math.hypot(first["pred_x"]-center["x"], first["pred_y"]-center["y"])
            if not math.isfinite(distance):
                check.update(status="failed", reason="Nonfinite first-point distance", nonfinite_distance_check=True)
                continue
            distances.append(distance)
            check.update(first_point_distance_m=distance, status="usable" if distance <= 2 else "failed",
                         reason="Observed first-point check passed" if distance <= 2 else "Prediction first point differs from its same-message obstacle center")
        statuses = [check["status"] for check in item["trajectory_checks"]]
        if statuses:
            item.update(status="usable" if all(status == "usable" for status in statuses) else "partial" if "usable" in statuses else "failed" if "failed" in statuses else "unavailable",
                        reason="Per-trajectory coordinate checks; only usable trajectories may be plotted")
        else:
            headers = prediction_headers[identity]
            zero_objects = len(headers) == 1 and headers[0].get("obstacle_count") == 0
            known_no_trajectories = bool(objects[identity]) and all(str(row.get("trajectory_count")) == "0" for row in objects[identity])
            item.update(status="empty" if zero_objects or known_no_trajectories else "unavailable",
                        reason="Message contains no predicted trajectories" if zero_objects or known_no_trajectories else "No observed prediction geometry or declared empty message")
    report.update(prediction_first_point_to_same_message_obstacle_m=_stats(distances),
                  planning_future_heading_error_rad=_stats(headings), ambiguous_object_keys=ambiguous_count)
    statuses = [item["status"] for group in report["messages"].values() for item in group]
    usable = any(status in ("usable", "partial") for status in statuses)
    failed = any(status == "failed" for status in statuses)
    if usable:
        report["status"] = "passed" if all(status in ("usable", "empty") for status in statuses) else "partial"
    elif failed:
        report["status"] = "failed"
    report["reason"] = "Message-scoped observed geometry; unrelated or missing layers do not veto usable messages" if usable else "No usable observed spatial message geometry"
    return report


def prepare_record_inputs(run_dir: Path, analysis_dir: Path, run_id: str):
    """Copy only consumed Record inputs and export compact exact-message headers."""
    run_dir, analysis_dir = Path(run_dir).resolve(), Path(analysis_dir).resolve()
    record, inputs = run_dir / "record", analysis_dir / "inputs"
    if analysis_dir == run_dir or run_dir.is_relative_to(analysis_dir):
        raise ValueError("Analysis output must not contain or replace the raw run directory")
    sources, outputs, missing = [], [], []
    audit = {"run_id": run_id, "sources": sources, "outputs": outputs, "missing": missing}
    record_files = None

    def output_info(path):
        return {**provenance(path), "path": str(path.relative_to(analysis_dir))}

    def copied(source, target, rows=None):
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, target)
        sources.append(provenance(source))
        outputs.append({"rows": rows, "transformation": "byte-for-byte copy", **output_info(target)})

    summary_candidates = [p for p in (record / "extraction_summary.json", record / "00_meta/record_summary.json") if p.is_file()]
    for summary_path in summary_candidates:
        summary = json.loads(summary_path.read_text(encoding="utf-8-sig"))
        if summary.get("run_id") and summary["run_id"] != run_id:
            raise ValueError("Cross-run Record summary: " + str(summary_path))
        candidate_files = set(summary["record_files"])
        if not candidate_files or record_files is not None and record_files != candidate_files:
            raise ValueError("Empty or conflicting Record extraction record_files")
        record_files = candidate_files
    if summary_candidates:
        copied(summary_candidates[0], inputs / "record/extraction_summary.json")
    else:
        missing.append("record/extraction_summary.json or record/00_meta/record_summary.json")

    index_path = record / "00_meta/record_message_index.csv"
    if not index_path.is_file():
        index_path = record / "record_message_index.csv"
    items = [(index_path, inputs / "record_message_index.csv", None)]
    items += [(record / rel, inputs / "record" / rel, CHANNELS[module]) for rel, module in TABLES.items()]
    for source, target, channel in items:
        if not source.is_file():
            missing.append(str(source.relative_to(run_dir)))
            continue
        observed_files, count = set(), 0
        feedback_table = source == record / "03_control/control_chassis_feedback.csv"
        command_identities = set()
        header_sequences, feedback_sequences = set(), set()
        if feedback_table:
            commands = inputs / "record/03_control/control_command.csv"
            headers = inputs / "record/03_control/control_header.csv"
            if not commands.is_file() or not headers.is_file():
                missing.append(str(source.relative_to(run_dir)) + " (cannot validate without control_command.csv and control_header.csv)")
                continue
            with commands.open(encoding="utf-8-sig", newline="") as handle:
                command_identities = {(r["header_sequence_num"], r["record_time_sec"]) for r in csv.DictReader(handle)}
            with headers.open(encoding="utf-8-sig", newline="") as handle:
                header_sequences = {r["header_sequence_num"] for r in csv.DictReader(handle)}
        with source.open(encoding="utf-8-sig", newline="") as handle:
            reader = csv.DictReader(handle)
            if not feedback_table and "record_file" not in (reader.fieldnames or []):
                raise ValueError("Missing Record identity column record_file: " + str(source))
            for row in reader:
                if feedback_table:
                    # This derived table has no channel/record_file columns.
                    # Bind it to the verified command table by exact sequence
                    # and record timestamp, never by nearest-time proximity.
                    _identity_check(row, source, run_id, None)
                    if row["control_seq"] in feedback_sequences:
                        raise ValueError("Duplicate control_seq in feedback: " + str(source))
                    if row["control_seq"] not in header_sequences or (row["control_seq"], row["control_record_time_sec"]) not in command_identities:
                        raise ValueError("Control feedback outside current command identities: " + str(source))
                    feedback_sequences.add(row["control_seq"])
                else:
                    _identity_check(row, source, run_id, record_files, channel)
                    observed_files.add(row["record_file"])
                count += 1
        if source == index_path and record_files is None and observed_files:
            record_files = observed_files
            summary_target = inputs / "record/extraction_summary.json"
            summary_target.parent.mkdir(parents=True, exist_ok=True)
            summary_target.write_text(json.dumps({"record_files": sorted(record_files), "run_id": run_id,
                                                 "basis": "record_files observed in current-run message index"}, indent=2), encoding="utf-8")
            outputs.append({**output_info(summary_target), "transformation": "record_file membership from message index"})
        copied(source, target, count)

    for module in ("perception", "prediction"):
        source = record / "04_prediction_perception" / f"{module}_raw.jsonl"
        target = inputs / f"record_{module}_headers.jsonl"
        if not source.is_file():
            missing.append(str(source.relative_to(run_dir)))
            continue
        count = _write_headers(source, target, module, run_id, record_files)
        sources.append(provenance(source))
        outputs.append({**output_info(target), "rows": count,
                        "transformation": "Decode raw_json; keep original header and exact obstacle count, including zero"})

    geometry = record / "05_routing_map/lane_map_geometry.json"
    if geometry.is_file():
        data = json.loads(geometry.read_text(encoding="utf-8-sig"))
        if data.get("run_id") != run_id or data.get("coordinate_frame") != "map":
            raise ValueError("Lane map must belong to current run and Apollo map coordinates")
        copied(geometry, inputs / "record/05_routing_map/lane_map_geometry.json")
    else:
        missing.append("record/05_routing_map/lane_map_geometry.json (optional)")
    coordinate = validate_record_coordinates(inputs / "record", run_id, analysis_dir)
    coordinate_path = analysis_dir / "record_coordinate_validation.json"
    coordinate_path.parent.mkdir(parents=True, exist_ok=True)
    coordinate_path.write_text(json.dumps(coordinate, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
    audit["coordinate_validation"] = {"path": str(coordinate_path.relative_to(analysis_dir)), "status": coordinate["status"]}
    return audit
