"""Attach record business values by exact message identity, never nearest time.

Application selections and callback timings remain the timeline authority.  The
optional record cache supplies message content only; absent tables stay explicit.
"""
from __future__ import annotations

import collections
import csv
import hashlib
import json
import math
from pathlib import Path


CHANNELS = {"perception": "/apollo/perception/obstacles", "prediction": "/apollo/prediction",
            "planning": "/apollo/planning", "control": "/apollo/control"}


def number(value):
    if value in (None, ""):
        return None
    try:
        result = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return result if math.isfinite(result) else None


def nonnegative_integer(value):
    try:
        result = int(str(value))
    except (TypeError, ValueError, OverflowError):
        return None
    return result if result >= 0 else None


def identity(row):
    return (row.get("channel"), str(row.get("header_sequence_num")), str(row.get("header_lidar_timestamp")))


def point(row, prefix):
    return {k: number(row.get(prefix + source)) for k, source in
            (("x", "x"), ("y", "y"), ("v", "v"), ("a", "a"), ("t", "relative_time"),
             ("theta", "theta"), ("kappa", "kappa"))}


def parsed(value):
    return json.loads(value) if value else {}


def obstacle(row):
    raw = parsed(row.get("obstacle_json"))
    obj = raw.get("perception_obstacle", raw)
    result = {"id": row["obstacle_id"], "type": row.get("obstacle_type"),
              **{k: number(row.get(k, obj.get(k))) for k in ("x", "y", "vx", "vy", "theta", "length", "width")},
              "priority": raw.get("priority", {}).get("priority"),
              "polygon": [[number(p.get("x")), number(p.get("y"))] for p in obj.get("polygon_point", [])]}
    return result


class RecordTables:
    def __init__(self, analysis_dir):
        self.root = Path(analysis_dir)
        self.record = self.root / "inputs" / "record"
        self.sources, self.missing, self.row_counts, self.issues = [], [], {}, []
        self.available = set()
        summary_path = self.record / "extraction_summary.json"
        self.record_files = None
        if summary_path.is_file():
            self.record_files = set(json.loads(summary_path.read_text(encoding="utf-8"))["record_files"])
            self.provenance(summary_path)

    def provenance(self, path):
        with path.open("rb") as handle:
            digest = hashlib.file_digest(handle, "sha256").hexdigest()
        self.sources.append({"path": str(path.resolve()), "relative_path": str(path.relative_to(self.root)),
                             "size_bytes": path.stat().st_size, "sha256": digest})

    def rows(self, relative, mapper=lambda row: row):
        path = self.record / relative
        result = collections.defaultdict(list)
        if not path.is_file():
            self.missing.append(relative)
            return result
        self.available.add(relative)
        self.provenance(path)
        count = 0
        with path.open(encoding="utf-8-sig", newline="") as handle:
            for row in csv.DictReader(handle):
                count += 1
                if self.record_files is not None and row.get("record_file") and row["record_file"] not in self.record_files:
                    raise ValueError("Record business row is outside current extraction manifest: " + str(path))
                result[identity(row)].append(mapper(row))
        self.row_counts[relative] = count
        return result

    def headers(self, filename):
        path = self.root / "inputs" / filename
        result = collections.defaultdict(list)
        if not path.is_file():
            self.missing.append("../" + filename)
            return result
        self.provenance(path)
        with path.open(encoding="utf-8-sig") as handle:
            for line in handle:
                row = json.loads(line)
                result[identity(row)].append({"obstacle_count": row.get("obstacle_count")})
        return result

    def unique(self, table, key, label):
        rows = table.get(key, [])
        if len(rows) > 1:
            self.issues.append({"kind": "ambiguous_message_identity", "table": label, "key": list(key), "count": len(rows)})
        return rows[0] if len(rows) == 1 else None


def build_record_business(payload, analysis_dir):
    tables = RecordTables(analysis_dir)
    coordinate_messages = collections.defaultdict(lambda: collections.defaultdict(list))
    coordinate_v2 = False
    coordinate_contract_available = False
    coordinate_audit = Path(analysis_dir).resolve().parent / "output" / "record_tdfg_coordinate_audit.json"
    coordinate_verified = coordinate_audit.is_file() and json.loads(coordinate_audit.read_text(encoding="utf-8")).get("run_id") == payload["run"]["run_id"]
    prepared_audit = Path(analysis_dir) / "record_coordinate_validation.json"
    if prepared_audit.is_file():
        coordinate_audit = prepared_audit
        evidence = json.loads(prepared_audit.read_text(encoding="utf-8"))
        coordinate_verified = (evidence.get("run_id") == payload["run"]["run_id"]
                               and evidence.get("coordinate_frame") == "map" and evidence.get("status") == "passed")
        for source in evidence.get("sources", []):
            path = Path(analysis_dir) / source["path"]
            if not path.resolve().is_relative_to(Path(analysis_dir).resolve()):
                raise ValueError("Coordinate validation source is outside this analysis directory")
            if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != source["sha256"]:
                raise ValueError("Coordinate validation input changed: " + str(path))
        coordinate_verified = coordinate_verified and bool(evidence.get("sources"))
        coordinate_v2 = evidence.get("schema_version") == "record-coordinate-validation-v2"
        coordinate_contract_available = (evidence.get("run_id") == payload["run"]["run_id"]
                                         and evidence.get("coordinate_frame") == "map" and bool(evidence.get("sources")))
        if coordinate_v2 and coordinate_contract_available:
            for group, messages in evidence.get("messages", {}).items():
                for message in messages:
                    coordinate_messages[group][tuple(message["identity"])].append(message)
        tables.provenance(prepared_audit)

    def coordinate_message(group, key):
        messages = coordinate_messages[group].get(key, [])
        return messages[0] if len(messages) == 1 else None

    def finite_xy(item, x="x", y="y"):
        return number(item.get(x)) is not None and number(item.get(y)) is not None
    perc_path, pred_path = "04_prediction_perception/perception_obstacles.csv", "04_prediction_perception/prediction_obstacles.csv"
    perc = tables.rows(perc_path, obstacle)
    pred = tables.rows(pred_path, obstacle)
    perc_headers = tables.headers("record_perception_headers.jsonl")
    pred_headers = tables.headers("record_prediction_headers.jsonl")
    pred_points = tables.rows("04_prediction_perception/prediction_trajectories.csv",
        lambda row: {"id": row["obstacle_id"], "trajectory_index": nonnegative_integer(row.get("trajectory_index")),
                     "probability": number(row.get("probability")), "index": nonnegative_integer(row.get("point_index")), **point(row, "pred_")})
    planning_headers = tables.rows("02_planning/planning_header.csv", lambda row: {"sequence": row["planning_seq"]})
    planning_summary = tables.rows("02_planning/planning_trajectory_summary.csv", lambda row: {
        "point_count": nonnegative_integer(row.get("trajectory_point_size")), "path_length_m": number(row["total_path_length"]),
        "horizon_s": number(row["total_path_time"]), "trajectory_type": row["trajectory_type"],
        "is_replan": row["is_replan"] == "1", "replan_reason": row.get("replan_reason") or None,
        "first_v": number(row.get("first_traj_v")), "first_a": number(row.get("first_traj_a")),
        "first_t": number(row.get("first_traj_relative_time")), "min_v": number(row.get("min_v")), "max_v": number(row.get("max_v")),
        "reference_lane_ids": parsed(row.get("lane_ids_json")) or [], "target_lane_ids": parsed(row.get("target_lane_ids_json")) or []})
    planning_points = tables.rows("02_planning/planning_trajectory_points.csv",
        lambda row: {"index": nonnegative_integer(row.get("point_index")), **point(row, "traj_")})
    decisions = tables.rows("02_planning/planning_decision.csv", lambda row: parsed(row.get("decision_json")))
    obstacle_decisions = tables.rows("02_planning/planning_obstacle_decision.csv", lambda row: {
        "id": row["obstacle_id"], "types": sorted({k for d in parsed(row.get("decision_json")).get("object_decision", []) for k in d}),
        "details": parsed(row.get("decision_json"))})
    control_headers = tables.rows("03_control/control_header.csv", lambda row: {
        "planning_sequence": row.get("input_trajectory_header_sequence_num"),
        "planning_lidar_tag": row.get("input_trajectory_header_lidar_timestamp")})
    commands = tables.rows("03_control/control_command.csv", lambda row: {
        "throttle": number(row.get("throttle")), "brake": number(row.get("brake")), "steering": number(row.get("steering_target"))})
    lon = tables.rows("03_control/control_lon_debug.csv", lambda row: {k: number(row.get(v)) for k, v in {
        "speed_reference": "lon_speed_reference", "current_speed": "lon_current_speed", "speed_error": "lon_speed_error",
        "acceleration_reference": "lon_acceleration_reference", "current_acceleration": "lon_current_acceleration",
        "acceleration_command": "lon_acceleration_cmd"}.items()})
    lat = tables.rows("03_control/control_lat_debug.csv", lambda row: {
        "lateral_error": number(row.get("lat_lateral_error")), "heading_error": number(row.get("lat_heading_error"))})
    targets = tables.rows("03_control/control_current_target_point.csv", lambda row: {
        "point_kind": row["point_kind"], "target_x": number(row.get("point_x")), "target_y": number(row.get("point_y"))})
    feedback_path = "03_control/control_chassis_feedback.csv"
    feedback_file = tables.record / feedback_path
    feedback = collections.defaultdict(list)
    if feedback_file.is_file():
        tables.provenance(feedback_file)
        with feedback_file.open(encoding="utf-8-sig", newline="") as handle:
            for row in csv.DictReader(handle):
                feedback[str(row["control_seq"])].append({k: number(row.get(v)) for k, v in {
                    "ego_x": "localization_x", "ego_y": "localization_y", "feedback_delta_ms": "localization_time_delta_ms"}.items()})
        tables.row_counts[feedback_path] = sum(map(len, feedback.values()))
    else:
        tables.missing.append(feedback_path)

    frames, counts = {}, collections.Counter()
    for frame in payload["frames"]:
        nodes = {n["id"]: n for n in frame["nodes"]}
        tag = frame["source_timestamp_ns"]
        result = {"status": "unavailable", "coordinate_frame": "map", "spatial_alignment_verified": coordinate_verified,
                  "perception": {"matched": False, "obstacles": [], "messages": []},
                  "prediction": {"matched": False, "obstacles": [], "trajectories": [], "messages": []},
                  "planning": [], "controls": [], "issues": []}
        for node in frame["nodes"]:
            module = node.get("module")
            if node.get("kind") != "module":
                continue
            group = "perception" if module == "perception.multi_sensor_fusion" else module
            if group not in ("perception", "prediction", "planning"):
                continue
            key = (CHANNELS[group], str(node.get("sequence")), tag)
            if group in ("perception", "prediction"):
                objtable, heads, objpath = (perc, perc_headers, perc_path) if group == "perception" else (pred, pred_headers, pred_path)
                header = tables.unique(heads, key, group + "_header")
                objects = objtable.get(key, [])
                count = header.get("obstacle_count") if header else None
                matched = header is not None and objpath in tables.available and count is not None and count == len(objects)
                message = {"node_id": node["id"], "sequence": node.get("sequence"), "matched": matched,
                           "obstacle_count": count if matched else None, "status": "matched" if matched else "record_unavailable_or_incomplete"}
                result[group]["messages"].append(message)
                if matched:
                    counts[group + "_messages_matched"] += 1
                    result[group]["matched"] = True
                    result[group]["obstacles"].extend(dict(o, node_id=node["id"], sequence=node.get("sequence"),
                        **({"spatial_usable": coordinate_contract_available and finite_xy(o)} if coordinate_v2 else {})) for o in objects)
                    if group == "prediction":
                        checked = coordinate_message("prediction", key)
                        checks = collections.defaultdict(list)
                        for check in (checked or {}).get("trajectory_checks", []):
                            index = nonnegative_integer(check.get("trajectory_index"))
                            if index is not None:
                                checks[(str(check["obstacle_id"]), index)].append(check)
                        trajectories = collections.defaultdict(list)
                        for p in pred_points.get(key, []):
                            if p["trajectory_index"] is None or p["index"] is None:
                                # Original rows and their rejection reasons remain
                                # in the source CSV and coordinate audit.
                                continue
                            trajectories[(p["id"], p["trajectory_index"], p["probability"])].append(p)
                        for (oid, index, probability), points in trajectories.items():
                            candidates = checks.get((str(oid), index), [])
                            spatial = len(candidates) == 1 and candidates[0]["status"] == "usable"
                            result[group]["trajectories"].append({"id": oid, "trajectory_index": index, "probability": probability,
                                "node_id": node["id"], "sequence": node.get("sequence"),
                                **({"spatial_usable": spatial, "spatial_status": candidates[0]["status"] if len(candidates) == 1 else "unavailable"} if coordinate_v2 else {}),
                                "points": [{k: v for k, v in p.items() if k not in ("id", "trajectory_index", "probability", "index")} for p in sorted(points, key=lambda p: p["index"])]})
                else:
                    counts[group + "_messages_unmatched"] += 1
                continue
            header = tables.unique(planning_headers, key, "planning_header")
            summary = tables.unique(planning_summary, key, "planning_summary")
            matched = header is not None and summary is not None
            observed_points = planning_points.get(key, [])
            pts = sorted((p for p in observed_points if p["index"] is not None), key=lambda p: p["index"])
            point_complete = (matched and summary["point_count"] is not None and summary["point_count"] == len(observed_points)
                              and len(pts) == len(observed_points) and "02_planning/planning_trajectory_points.csv" in tables.available)
            checked = coordinate_message("planning", key)
            result["planning"].append({"node_id": node["id"], "sequence": node.get("sequence"), "record_matched": matched,
                **({"spatial_usable": point_complete and bool(checked) and checked["status"] == "usable",
                    "spatial_status": checked["status"] if checked else "unavailable"} if coordinate_v2 else {}),
                "points_available": point_complete, "summary": summary, "decision": {"types": sorted({k for d in decisions.get(key, []) for k in d}), "details": decisions.get(key, [])},
                "obstacle_decisions": obstacle_decisions.get(key, []), "points": [{k: v for k, v in p.items() if k != "index"} for p in pts] if point_complete else []})
            counts["planning_messages_matched" if matched else "planning_messages_unmatched"] += 1

        for use in frame["control_uses"]:
            node = nodes[use["id"]]
            key = (CHANNELS["control"], str(node.get("sequence")), tag)
            header = tables.unique(control_headers, key, "control_header")
            command = tables.unique(commands, key, "control_command")
            matched = header is not None and command is not None
            trajectory_verified = (str(header["planning_sequence"]) == str(use["sequence"]) and str(header["planning_lidar_tag"]) == tag) if matched else None
            if trajectory_verified is False:
                counts["control_record_trajectory_conflict"] += 1
                result["issues"].append("Control record trajectory identity conflicts with application selection: " + use["id"])
            elif trajectory_verified is True:
                counts["control_trajectory_identity_verified"] += 1
            values = {k: None for k in ("speed_reference", "current_speed", "speed_error", "acceleration_reference", "current_acceleration", "acceleration_command",
                       "throttle", "brake", "steering", "lateral_error", "heading_error", "target_x", "target_y", "ego_x", "ego_y", "feedback_delta_ms")}
            if matched:
                values.update(command)
                values.update(tables.unique(lon, key, "control_lon_debug") or {})
                values.update(tables.unique(lat, key, "control_lat_debug") or {})
                target = [t for t in targets.get(key, []) if t["point_kind"] == "lat_current_target_point"]
                if len(target) == 1:
                    values.update({k: v for k, v in target[0].items() if k != "point_kind"})
                # This is a record-sampled localization reference, not actuation.
                fb = feedback.get(str(node.get("sequence")), [])
                if len(fb) == 1:
                    values.update(fb[0])
            result["controls"].append({"node_id": use["id"], "planning_node_id": use["planning_node_id"],
                **({"spatial_usable": coordinate_contract_available and matched} if coordinate_v2 else {}),
                "planning_sequence": use["sequence"], "use_index": use["use_index"], "selection_ms": use.get("start_ms"),
                "callback_ms": node.get("execution_ms"), "callback_start_ms": relative(node.get("callback_start_ns"), frame),
                "callback_end_ms": node.get("callback_end_ms"), "miss": node.get("deadline_miss"),
                "record_matched": matched, "trajectory_identity_verified": trajectory_verified,
                "verified_solve": use["verified_solve"],
                "debug_values_valid": matched and use["verified_solve"] and str(header["planning_sequence"]) not in ("", "0", "None") and str(header["planning_lidar_tag"]) not in ("", "0", "None"),
                "record_planning_sequence": header["planning_sequence"] if matched else None,
                "record_planning_lidar_tag": header["planning_lidar_tag"] if matched else None,
                "control_sequence": node.get("sequence"), **values})
            counts["control_messages_matched" if matched else "control_messages_unmatched"] += 1
            counts["control_debug_values_valid"] += result["controls"][-1]["debug_values_valid"]
        for group in ("perception", "prediction"):
            messages = result[group]["messages"]
            result[group]["obstacle_count"] = sum(m["obstacle_count"] for m in messages) if messages and all(m["matched"] for m in messages) else None
        has_any = result["perception"]["matched"] or result["prediction"]["matched"] or any(p["record_matched"] for p in result["planning"]) or any(c["record_matched"] for c in result["controls"])
        if coordinate_v2:
            result["spatial_alignment_verified"] = (
                any(p["spatial_usable"] for p in result["planning"])
                or any(o["spatial_usable"] for group in ("perception", "prediction") for o in result[group]["obstacles"])
                or any(t["spatial_usable"] for t in result["prediction"]["trajectories"])
                or any(c["spatial_usable"] and c["debug_values_valid"] and
                       (finite_xy(c, "ego_x", "ego_y") or (c["trajectory_identity_verified"] is not False and finite_xy(c, "target_x", "target_y"))) for c in result["controls"]))
        result["status"] = "available" if has_any else "unavailable"
        frames[frame["id"]] = result
    audit = {"run_id": payload["run"]["run_id"], "frame_count": len(frames), "counts": dict(counts),
        "record_overlap": {"scope": "Per-message exact identity intersection of captured application trace and parsed Record; time overlap alone does not imply a match",
            "source_frames_with_record": sum(f["status"] == "available" for f in frames.values()),
            "source_frames_without_record": sum(f["status"] == "unavailable" for f in frames.values()),
            "source_frames_with_complete_planning": sum(any(p["record_matched"] and p["points_available"] for p in f["planning"]) for f in frames.values()),
            "source_frames_with_spatial_geometry": sum(f["spatial_alignment_verified"] for f in frames.values())},
        "sources": tables.sources, "row_counts": tables.row_counts, "missing_tables": tables.missing, "issues": tables.issues,
        "identity_join": "Exact channel + output header sequence + source LiDAR timestamp; ambiguous keys rejected. Control record_matched refers to output identity; embedded Planning identity checked separately in trajectory_identity_verified. No nearest-time match.",
        "time_semantics": "Control selection_ms and callback duration are application-derived. Planning and Prediction t is trajectory-relative seconds, not application wall time.",
        "limits": ["Control commands are output requests, not confirmed physical actuation.",
                   "debug_values_valid requires exact output match, an application-verified solve and nonzero embedded Planning identity; raw default debug zeros remain source values but should not be plotted as vehicle measurements.",
                   "Sampled ego_x/y comes from record nearest localization with feedback_delta_ms; it is not an exact per-callback pose.",
                   "Control speed_target and target-point v/a/t are all zero in this run and deliberately not used.",
                   "Negative Planning trajectory t denotes stitched history; first point is not necessarily the current target.",
                   "Missing record capture boundaries remain unavailable; zero obstacles requires matched message header and count agreement."]}
    if coordinate_verified or (coordinate_v2 and coordinate_contract_available):
        audit["coordinate_audit"] = {"path": str(coordinate_audit), "sha256": hashlib.sha256(coordinate_audit.read_bytes()).hexdigest(),
            "basis": "Apollo map XY message contract; current-run message and trajectory checks retained separately. Capture-time binary/source equivalence unproven."}
    if coordinate_v2:
        audit["spatial_policy"] = "Each matched Planning message and Prediction trajectory uses its own finite-geometry and consistency check. Perception objects and Control XY use the Apollo map-field contract plus exact Record match and finite coordinates. Empty or sparse layers never disable other valid layers. Unmatched records are not attached to the scene."
    return {"schema_version": "runtime-tdfg-record-business-v1", "frames": frames, "audit": audit}


def relative(value, frame):
    origin = frame.get("timeline_origin_ns", frame.get("ingress_ns"))
    return (int(value) - int(origin)) / 1e6 if value is not None and origin is not None else None


def load_lane_map(analysis_dir, run_id):
    path = Path(analysis_dir) / "inputs/record/05_routing_map/lane_map_geometry.json"
    if not path.is_file():
        return {"lanes": [], "audit": {"status": "unavailable", "reason": "Current-run HD map geometry not extracted"}}
    data = json.loads(path.read_text(encoding="utf-8"))
    if data.get("run_id") != run_id or data.get("coordinate_frame") != "map":
        raise ValueError("Lane map must use the current run and Apollo map coordinates")
    data.setdefault("audit", {})["geometry_source"] = {"path": str(path.resolve()),
        "relative_path": str(path.relative_to(Path(analysis_dir))), "size_bytes": path.stat().st_size,
        "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}
    return data
