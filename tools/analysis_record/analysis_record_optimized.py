#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
analysis_record.py - Apollo 10.0.0 record 一次性全量解析脚本

核心目标：一次遍历 record，输出完整 record_analysis 目录：
  00_meta/                 record 元信息、channel 列表、消息索引、topic rate
  01_localization_chassis/ localization/chassis/tf/gnss/imu/ins
  02_planning/             planning 轨迹、状态、latency、decision、debug 展开
  03_control/              control 命令、lat/lon debug、当前目标点、复用、反馈对齐
  04_prediction_perception/prediction/perception/traffic light
  05_routing_map/          routing、vehicle/map lane relation
  06_sensor_raw/           camera/lidar/radar 索引与轻量摘要
  07_diagnostics/          module timeline、reaction/age、异常帧摘要

重要说明：record 只能解析已经写入 record 的 channel message；planning 内部未发布、未写入
ADCTrajectory.debug 的 reference line/path boundary/optimizer cost 无法凭空还原。

推荐运行：
  cd /apollo_workspace
  source cyber/setup.bash 2>/dev/null || true
  export PYTHONPATH=/apollo_workspace:/apollo_workspace/bazel-bin:/apollo_workspace/cyber/python:$PYTHONPATH
  python3 tools/analysis_record/analysis_record_optimized.py \
    --record /apollo_workspace/records/202612141719_MkzExample_Loop.00000.20261214171410.record \
    --out /apollo_workspace/data/scb_data/20261214171404_21662/record \
    --map /apollo_workspace/modules/carla_apollo10.0_bridge/carla_bridge/map/Loop/base_map.bin \
    --first-n-points 80 \
    --json-max-chars 0 
"""
from __future__ import annotations

import argparse
import bisect
import csv
import importlib
import json
import math
import os
import re
import statistics
import sys
from collections import defaultdict
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

try:
    from google.protobuf.json_format import MessageToJson, MessageToDict
except Exception:
    MessageToJson = None
    MessageToDict = None

# ----------------------------- imports -----------------------------

def _bootstrap() -> None:
    for root in [os.environ.get("APOLLO_ROOT", ""), os.environ.get("APOLLO_HOME", ""), "/apollo_workspace", "/apollo", "/opt/apollo/neo"]:
        if not root:
            continue
        for p in [root, os.path.join(root, "bazel-bin"), os.path.join(root, "cyber/python")]:
            if os.path.exists(p) and p not in sys.path:
                sys.path.insert(0, p)


def import_first(names: Sequence[str], required: bool = False):
    last = None
    for name in names:
        try:
            return importlib.import_module(name)
        except Exception as e:
            last = e
    if required:
        raise ImportError(f"cannot import any of {names}; last={last}")
    return None


def get_cls(mod: Any, *names: str) -> Optional[Any]:
    if mod is None:
        return None
    for n in names:
        if hasattr(mod, n):
            return getattr(mod, n)
    return None


_bootstrap()
record_mod = import_first(["cyber.python.cyber_py3.record", "cyber_py3.record", "cyber.python.cyber_py.record", "cyber_py.record"], True)
RecordReader = record_mod.RecordReader
record_header_pb2 = import_first(["cyber.proto.record_pb2"])

planning_pb2 = import_first(["modules.common_msgs.planning_msgs.planning_pb2", "modules.planning.proto.planning_pb2"])
control_pb2 = import_first(["modules.common_msgs.control_msgs.control_cmd_pb2", "modules.control.proto.control_cmd_pb2"])
chassis_pb2 = import_first(["modules.common_msgs.chassis_msgs.chassis_pb2", "modules.canbus.proto.chassis_pb2"])
localization_pb2 = import_first(["modules.common_msgs.localization_msgs.localization_pb2", "modules.localization.proto.localization_pb2"])
routing_pb2 = import_first(["modules.common_msgs.routing_msgs.routing_pb2", "modules.routing.proto.routing_pb2"])
prediction_pb2 = import_first(["modules.common_msgs.prediction_msgs.prediction_obstacle_pb2", "modules.prediction.proto.prediction_obstacle_pb2"])
perception_pb2 = import_first(["modules.common_msgs.perception_msgs.perception_obstacle_pb2", "modules.perception.proto.perception_obstacle_pb2"])
traffic_light_pb2 = import_first(["modules.common_msgs.perception_msgs.traffic_light_detection_pb2", "modules.perception.proto.traffic_light_detection_pb2"])
transform_pb2 = import_first(["modules.common_msgs.transform_msgs.transform_pb2", "modules.transform.proto.transform_pb2"])
map_pb2 = import_first(["modules.common_msgs.map_msgs.map_pb2", "modules.map.proto.map_pb2"])
image_pb2 = import_first(["modules.common_msgs.sensor_msgs.sensor_image_pb2", "modules.drivers.proto.sensor_image_pb2"])
pointcloud_pb2 = import_first(["modules.common_msgs.sensor_msgs.pointcloud_pb2", "modules.drivers.proto.pointcloud_pb2"])
gnss_best_pb2 = import_first(["modules.common_msgs.sensor_msgs.gnss_best_pose_pb2", "modules.drivers.gnss.proto.gnss_best_pose_pb2"])
gnss_pb2 = import_first(["modules.common_msgs.sensor_msgs.gnss_pb2", "modules.drivers.gnss.proto.gnss_pb2"])
imu_pb2 = import_first(["modules.common_msgs.sensor_msgs.imu_pb2", "modules.drivers.gnss.proto.imu_pb2"])
ins_pb2 = import_first(["modules.common_msgs.sensor_msgs.ins_pb2", "modules.drivers.gnss.proto.ins_pb2"])
conti_pb2 = import_first(["modules.common_msgs.sensor_msgs.conti_radar_pb2", "modules.drivers.radar.conti_radar.proto.conti_radar_pb2"])
delphi_pb2 = import_first(["modules.common_msgs.sensor_msgs.delphi_esr_pb2", "modules.drivers.radar.delphi_esr.proto.delphi_esr_pb2"])
monitor_pb2 = import_first(["modules.common_msgs.monitor_msgs.monitor_pb2", "modules.monitor.proto.monitor_pb2"])
guardian_pb2 = import_first(["modules.common_msgs.guardian_msgs.guardian_pb2", "modules.guardian.proto.guardian_pb2"])
drive_event_pb2 = import_first(["modules.common_msgs.basic_msgs.drive_event_pb2", "modules.common.proto.drive_event_pb2"])

# ----------------------------- generic helpers -----------------------------

def sf(x: Any, default: float = math.nan) -> float:
    try:
        if x is None:
            return default
        return float(x)
    except Exception:
        return default


def si(x: Any, default: int = 0) -> int:
    try:
        if x is None:
            return default
        return int(x)
    except Exception:
        return default


def isn(x: Any) -> bool:
    return isinstance(x, float) and math.isnan(x)


def rtime_sec(t: Any) -> float:
    v = sf(t)
    if isn(v):
        return math.nan
    return v / 1e9 if abs(v) > 1e12 else v


def raw_len(raw: Any) -> int:
    try:
        return len(raw) if raw is not None else 0
    except Exception:
        return 0


def clean(v: Any) -> Any:
    if isinstance(v, float) and math.isnan(v):
        return ""
    if isinstance(v, bool):
        return int(v)
    if isinstance(v, (list, dict)):
        return json.dumps(v, ensure_ascii=False)
    return v


def jd(obj: Any, max_chars: int = 0) -> str:
    try:
        s = json.dumps(obj, ensure_ascii=False, sort_keys=True)
    except Exception:
        s = str(obj)
    return s if not max_chars or len(s) <= max_chars else s[:max_chars] + "...<TRUNCATED>"


def proto_json(msg: Any, max_chars: int = 0) -> str:
    if msg is None:
        return ""
    if MessageToJson:
        try:
            s = MessageToJson(msg, preserving_proto_field_name=True)
        except TypeError:
            s = MessageToJson(msg)
        except Exception:
            s = str(msg)
    else:
        s = str(msg)
    return s if not max_chars or len(s) <= max_chars else s[:max_chars] + "...<TRUNCATED>"


def proto_dict(msg: Any) -> Any:
    if msg is None:
        return {}
    if not MessageToDict:
        return {"_text": str(msg)}
    try:
        return MessageToDict(msg, preserving_proto_field_name=True)
    except Exception:
        try:
            return MessageToDict(msg)
        except Exception:
            return {"_text": str(msg)}


def enum_name(msg: Any, field_name: str) -> str:
    if msg is None or not hasattr(msg, field_name) or not hasattr(msg, "DESCRIPTOR"):
        return ""
    try:
        f = msg.DESCRIPTOR.fields_by_name[field_name]
        v = getattr(msg, field_name)
        if f.enum_type is not None:
            ev = f.enum_type.values_by_number.get(int(v))
            return ev.name if ev else str(v)
        return str(v)
    except Exception:
        return str(getattr(msg, field_name, ""))


def header(prefix: str, h: Any) -> Dict[str, Any]:
    return {
        f"{prefix}_timestamp_sec": sf(getattr(h, "timestamp_sec", math.nan)) if h is not None else math.nan,
        f"{prefix}_sequence_num": si(getattr(h, "sequence_num", 0)) if h is not None else 0,
        f"{prefix}_module_name": str(getattr(h, "module_name", "")) if h is not None else "",
        f"{prefix}_lidar_timestamp": si(getattr(h, "lidar_timestamp", 0)) if h is not None else 0,
        f"{prefix}_camera_timestamp": si(getattr(h, "camera_timestamp", 0)) if h is not None else 0,
        f"{prefix}_radar_timestamp": si(getattr(h, "radar_timestamp", 0)) if h is not None else 0,
    }


def common(record_file: str, channel: str, data_type: Any, ts: Any, msg: Any) -> Dict[str, Any]:
    row = {"record_file": record_file, "record_time_ns": si(ts), "record_time_sec": rtime_sec(ts), "channel": channel, "data_type": str(data_type or "")}
    row.update(header("header", getattr(msg, "header", None)))
    return row


def unpack(item: Any) -> Tuple[str, Any, Any, Any]:
    """Normalize Apollo RecordReader outputs across Apollo/Cyber versions.

    Known shapes:
      * Apollo example: (channel_name, raw_msg, data_type, timestamp)
      * Some wrappers:   (channel_name, raw_msg, timestamp)
      * BagMessage obj:  .channel_name/.data/.data_type/.timestamp
      * Legacy tuple:    (BagMessage, data_type, timestamp)
    The previous version treated every 3-tuple as (BagMessage, data_type, timestamp).
    If the actual value was (channel, raw, timestamp), channel became empty and all
    planning/control branches were skipped.
    """
    if isinstance(item, tuple):
        if len(item) == 4:
            ch, raw, typ, ts = item
            return str(ch).strip(), raw, typ, ts
        if len(item) == 3:
            a, b, c = item
            # Common 3-tuple wrapper: (channel_name, raw_msg, timestamp).
            if isinstance(a, str):
                return a.strip(), b, "", c
            # Legacy/object wrapper: (BagMessage, data_type, timestamp).
            ch = getattr(a, "topic", getattr(a, "channel_name", getattr(a, "channel", "")))
            raw = getattr(a, "message", getattr(a, "content", getattr(a, "data", a if isinstance(a, (bytes, bytearray)) else None)))
            return str(ch).strip(), raw, b, c
    ch = getattr(item, "topic", getattr(item, "channel_name", getattr(item, "channel", "")))
    raw = getattr(item, "message", getattr(item, "content", getattr(item, "data", None)))
    typ = getattr(item, "data_type", getattr(item, "datatype", getattr(item, "type_name", "")))
    ts = getattr(item, "timestamp", getattr(item, "time", getattr(item, "record_time", 0)))
    return str(ch).strip(), raw, typ, ts


def parse(cls: Any, raw: Any) -> Any:
    if cls is None or raw is None:
        return None
    if isinstance(raw, cls):
        return raw
    # Python2 cyber wrappers can expose raw bytes as str. Preserve byte values.
    if isinstance(raw, str):
        raw = raw.encode("latin1")
    m = cls()
    m.ParseFromString(raw)
    return m


def collect_files(paths: Sequence[str]) -> List[str]:
    out: List[str] = []
    for p in paths:
        p = os.path.abspath(p)
        if os.path.isfile(p):
            out.append(p)
        elif os.path.isdir(p):
            for root, _dirs, names in os.walk(p):
                for n in sorted(names):
                    full = os.path.join(root, n)
                    if os.path.isfile(full) and (n.endswith(".record") or ".record." in n or "record" in n):
                        out.append(full)
        else:
            raise FileNotFoundError(p)
    return sorted(set(out))


UINT64_MAX = 18446744073709551615


def record_time_bounds(record_file: str) -> Tuple[int, int, str]:
    """Return record begin/end timestamps in nanoseconds.

    Apollo's RecordReader exposes the serialized cyber.proto.Header.  Normal
    records contain begin_time/end_time there, so a tail window can seek via
    read_messages(start_time, end_time) without parsing earlier protobufs.
    If the header is unavailable/incomplete, fall back to a timestamp-only
    pass.  The fallback still avoids all protobuf decoding and derived work.
    """
    reader = RecordReader(record_file)
    header_cls = get_cls(record_header_pb2, "Header")
    if header_cls is not None:
        try:
            raw = reader.get_headerstring()
            if isinstance(raw, str):
                raw = raw.encode("latin1")
            h = header_cls()
            h.ParseFromString(raw)
            begin_ns = si(getattr(h, "begin_time", 0))
            end_ns = si(getattr(h, "end_time", 0))
            if begin_ns > 0 and end_ns >= begin_ns:
                return begin_ns, end_ns, "record_header"
        except Exception:
            pass

    begin_ns = 0
    end_ns = 0
    for item in reader.read_messages():
        _ch, _raw, _typ, ts = unpack(item)
        t = si(ts)
        if t <= 0:
            continue
        if begin_ns == 0:
            begin_ns = t
        end_ns = t
    if begin_ns > 0 and end_ns >= begin_ns:
        return begin_ns, end_ns, "timestamp_scan"
    raise RuntimeError(f"cannot determine record time range: {record_file}")


def iter_msg(msg: Any, prefix: str = "", depth: int = 0, max_depth: int = 9) -> Iterable[Tuple[str, Any]]:
    if msg is None or not hasattr(msg, "ListFields") or depth > max_depth:
        return
    try:
        fields = msg.ListFields()
    except Exception:
        return
    for f, v in fields:
        name = f"{prefix}.{f.name}" if prefix else f.name
        is_rep = f.label == f.LABEL_REPEATED
        is_msg = f.type == f.TYPE_MESSAGE
        if is_msg:
            if is_rep:
                for i, sub in enumerate(v):
                    p = f"{name}[{i}]"
                    yield p, sub
                    yield from iter_msg(sub, p, depth + 1, max_depth)
            else:
                yield name, v
                yield from iter_msg(v, name, depth + 1, max_depth)


def iter_scalar(msg: Any, prefix: str = "", depth: int = 0, max_depth: int = 9) -> Iterable[Tuple[str, Any]]:
    if msg is None or not hasattr(msg, "ListFields") or depth > max_depth:
        return
    try:
        fields = msg.ListFields()
    except Exception:
        return
    for f, v in fields:
        name = f"{prefix}.{f.name}" if prefix else f.name
        is_rep = f.label == f.LABEL_REPEATED
        is_msg = f.type == f.TYPE_MESSAGE
        if is_msg:
            if is_rep:
                for i, sub in enumerate(v):
                    yield from iter_scalar(sub, f"{name}[{i}]", depth + 1, max_depth)
            else:
                yield from iter_scalar(v, name, depth + 1, max_depth)
        else:
            if is_rep:
                try:
                    yield name, list(v)
                except Exception:
                    yield name, str(v)
            elif getattr(f, "enum_type", None) is not None:
                ev = f.enum_type.values_by_number.get(int(v))
                yield name, ev.name if ev else int(v)
            else:
                yield name, v


def selected_scalars(msg: Any, keys: Sequence[str], max_items: int = 200) -> Dict[str, Any]:
    keys = [k.lower() for k in keys]
    out: Dict[str, Any] = {}
    for p, v in iter_scalar(msg, max_depth=10):
        if len(out) >= max_items:
            break
        if any(k in p.lower() for k in keys):
            out[p.replace(".", "_").replace("[", "_").replace("]", "")] = v if isinstance(v, (str, int, float, bool)) else jd(v)
    return out


def path_point(prefix: str, tp: Any) -> Dict[str, Any]:
    pp = getattr(tp, "path_point", None) if tp is not None else None
    return {
        f"{prefix}_relative_time": sf(getattr(tp, "relative_time", math.nan)) if tp is not None else math.nan,
        f"{prefix}_s": sf(getattr(pp, "s", math.nan)) if pp is not None else math.nan,
        f"{prefix}_x": sf(getattr(pp, "x", math.nan)) if pp is not None else math.nan,
        f"{prefix}_y": sf(getattr(pp, "y", math.nan)) if pp is not None else math.nan,
        f"{prefix}_z": sf(getattr(pp, "z", math.nan)) if pp is not None else math.nan,
        f"{prefix}_theta": sf(getattr(pp, "theta", math.nan)) if pp is not None else math.nan,
        f"{prefix}_kappa": sf(getattr(pp, "kappa", math.nan)) if pp is not None else math.nan,
        f"{prefix}_dkappa": sf(getattr(pp, "dkappa", math.nan)) if pp is not None else math.nan,
        f"{prefix}_ddkappa": sf(getattr(pp, "ddkappa", math.nan)) if pp is not None else math.nan,
        f"{prefix}_v": sf(getattr(tp, "v", math.nan)) if tp is not None else math.nan,
        f"{prefix}_a": sf(getattr(tp, "a", math.nan)) if tp is not None else math.nan,
        f"{prefix}_da": sf(getattr(tp, "da", math.nan)) if tp is not None else math.nan,
        f"{prefix}_steer": sf(getattr(tp, "steer", math.nan)) if tp is not None else math.nan,
    }


def point_xyz(prefix: str, p: Any) -> Dict[str, Any]:
    return {f"{prefix}_x": sf(getattr(p, "x", math.nan)), f"{prefix}_y": sf(getattr(p, "y", math.nan)), f"{prefix}_z": sf(getattr(p, "z", math.nan))}


def id_str(x: Any) -> str:
    return str(getattr(x, "id", x if x is not None else ""))


def rep_ids(msg: Any, field: str) -> List[str]:
    return [id_str(x) for x in getattr(msg, field, []) if id_str(x)]


def normalize(a: float) -> float:
    if isn(a):
        return math.nan
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a

# ----------------------------- table store -----------------------------

class Store:
    def __init__(self):
        self.rows: Dict[str, List[Dict[str, Any]]] = defaultdict(list)
    def add(self, table: str, row: Dict[str, Any]) -> None:
        self.rows[table].append(row)
    def extend(self, table: str, rows: Iterable[Dict[str, Any]]) -> None:
        self.rows[table].extend(rows)
    def write_all(self, out: str) -> None:
        for table, rows in self.rows.items():
            path = os.path.join(out, table)
            os.makedirs(os.path.dirname(path), exist_ok=True)
            fields: List[str] = []
            seen = set()
            preferred = ["record_file", "record_time_ns", "record_time_sec", "channel", "data_type", "header_timestamp_sec", "header_sequence_num", "planning_seq", "control_seq", "point_index", "point_kind"]
            for f in preferred:
                if any(f in r for r in rows) and f not in seen:
                    fields.append(f); seen.add(f)
            for r in rows:
                for k in r.keys():
                    if k not in seen:
                        fields.append(k); seen.add(k)
            with open(path, "w", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fields, extrasaction="ignore")
                w.writeheader()
                for r in rows:
                    w.writerow({k: clean(r.get(k, "")) for k in fields})

# ----------------------------- class resolver -----------------------------

def cls_map() -> Dict[str, Any]:
    return {
        "/apollo/planning": get_cls(planning_pb2, "ADCTrajectory"),
        "/apollo/control": get_cls(control_pb2, "ControlCommand"),
        "/apollo/canbus/chassis": get_cls(chassis_pb2, "Chassis"),
        "/apollo/localization/pose": get_cls(localization_pb2, "LocalizationEstimate"),
        "/apollo/routing_request": get_cls(routing_pb2, "RoutingRequest"),
        "/apollo/routing_response": get_cls(routing_pb2, "RoutingResponse"),
        "/apollo/prediction": get_cls(prediction_pb2, "PredictionObstacles"),
        "/apollo/perception/obstacles": get_cls(perception_pb2, "PerceptionObstacles"),
        "/apollo/perception/traffic_light": get_cls(traffic_light_pb2, "TrafficLightDetection"),
        "/tf": get_cls(transform_pb2, "TransformStampeds", "TransformStamped"),
        "/tf_static": get_cls(transform_pb2, "TransformStampeds", "TransformStamped"),
        "/apollo/sensor/gnss/best_pose": get_cls(gnss_best_pb2, "GnssBestPose"),
        "/apollo/sensor/gnss/odometry": get_cls(gnss_pb2, "Gnss"),
        "/apollo/sensor/gnss/imu": get_cls(imu_pb2, "Imu"),
        "/apollo/sensor/gnss/ins_stat": get_cls(ins_pb2, "InsStat"),
        "/apollo/monitor": get_cls(monitor_pb2, "MonitorMessage"),
        "/apollo/monitor/static_info": get_cls(monitor_pb2, "StaticInfo"),
        "/apollo/guardian": get_cls(guardian_pb2, "GuardianCommand"),
        "/apollo/drive_event": get_cls(drive_event_pb2, "DriveEvent"),
    }


def class_for(ch: str, typ: Any, cmap: Dict[str, Any]) -> Optional[Any]:
    ch = (ch or "").strip()
    if ch in cmap and cmap[ch] is not None:
        return cmap[ch]
    c, t = ch.lower(), str(typ or "").lower()

    # Fallback by protobuf type. This is important when a record uses a nonstandard
    # channel name or when the channel argument does not match exactly.
    if "adctrajectory" in t or "apollo.planning" in t:
        return get_cls(planning_pb2, "ADCTrajectory")
    if "controlcommand" in t or "apollo.control" in t:
        return get_cls(control_pb2, "ControlCommand")
    if t.endswith(".chassis") or "apollo.canbus.chassis" in t:
        return get_cls(chassis_pb2, "Chassis")
    if "localizationestimate" in t or "apollo.localization" in t:
        return get_cls(localization_pb2, "LocalizationEstimate")
    if "routingrequest" in t:
        return get_cls(routing_pb2, "RoutingRequest")
    if "routingresponse" in t:
        return get_cls(routing_pb2, "RoutingResponse")
    if "predictionobstacles" in t:
        return get_cls(prediction_pb2, "PredictionObstacles")
    if "perceptionobstacles" in t:
        return get_cls(perception_pb2, "PerceptionObstacles")
    if "trafficlight" in t:
        return get_cls(traffic_light_pb2, "TrafficLightDetection")

    if "image" in c or "image" in t:
        return get_cls(image_pb2, "Image")
    if "pointcloud" in c or "velodyne" in c or "lidar" in c or "pointcloud" in t:
        return get_cls(pointcloud_pb2, "PointCloud")
    if "conti" in c or "conti" in t or "radar" in c:
        return get_cls(conti_pb2, "ContiRadar") or get_cls(delphi_pb2, "DelphiESR")
    if "delphi" in c or "esr" in c:
        return get_cls(delphi_pb2, "DelphiESR")
    return None


def logical_channel(ch: str, typ: Any, args: Any) -> str:
    """Map exact/nonstandard record channels to the extractor branch."""
    ch = (ch or "").strip()
    c, t = ch.lower(), str(typ or "").lower()
    if ch == args.planning_channel or "adctrajectory" in t or "apollo.planning.adctrajectory" in t:
        return "planning"
    if ch == args.control_channel or "controlcommand" in t or "apollo.control.controlcommand" in t:
        return "control"
    if ch == args.localization_channel or "localizationestimate" in t:
        return "localization"
    if ch == args.chassis_channel or t.endswith(".chassis") or "apollo.canbus.chassis" in t:
        return "chassis"
    if ch == "/tf":
        return "tf"
    if ch == "/tf_static":
        return "tf_static"
    if ch == "/apollo/routing_request" or "routingrequest" in t:
        return "routing_request"
    if ch == "/apollo/routing_response" or "routingresponse" in t:
        return "routing_response"
    if ch == "/apollo/prediction" or "predictionobstacles" in t:
        return "prediction"
    if ch == "/apollo/perception/obstacles" or "perceptionobstacles" in t:
        return "perception_obstacles"
    if ch == "/apollo/perception/traffic_light" or "trafficlight" in t:
        return "traffic_light"
    if ch == "/apollo/sensor/gnss/best_pose":
        return "gnss_best_pose"
    if ch in ["/apollo/sensor/gnss/odometry", "/apollo/sensor/gnss/imu", "/apollo/sensor/gnss/ins_stat"]:
        return ch.rsplit("/", 1)[-1]
    if "image" in c:
        return "image"
    if "pointcloud" in c or "velodyne" in c or "lidar" in c:
        return "lidar"
    if "radar" in c or "conti" in c or "delphi" in c or "esr" in c:
        return "radar"
    if any(k in c for k in ["monitor", "guardian", "drive_event"]):
        return "system_event"
    return ""

# ----------------------------- HDMap -----------------------------

class LaneIndex:
    """HDMap lane-segment spatial index.

    The original implementation scanned every lane segment for every
    localization/planning point.  This grid keeps the exact segment projection
    calculation while limiting each query to nearby segments.
    """

    def __init__(self, lanes: List[Dict[str, Any]], cell_size: float = 20.0):
        self.lanes = lanes
        self.cell_size = max(1.0, float(cell_size))
        self.segments: List[Dict[str, Any]] = []
        self.grid: Dict[Tuple[int, int], List[int]] = defaultdict(list)
        self._build_spatial_index()

    def _cell(self, value: float) -> int:
        return int(math.floor(value / self.cell_size))

    def _build_spatial_index(self) -> None:
        for lane in self.lanes:
            pts = lane["points"]
            s_acc = 0.0
            for i in range(len(pts) - 1):
                x1, y1 = pts[i]
                x2, y2 = pts[i + 1]
                vx, vy = x2 - x1, y2 - y1
                seg2 = vx * vx + vy * vy
                if seg2 <= 1e-12:
                    continue
                seg_len = math.sqrt(seg2)
                seg_idx = len(self.segments)
                self.segments.append({
                    "lane_id": lane["lane_id"],
                    "road_id": lane["road_id"],
                    "x1": x1,
                    "y1": y1,
                    "x2": x2,
                    "y2": y2,
                    "vx": vx,
                    "vy": vy,
                    "seg2": seg2,
                    "seg_len": seg_len,
                    "s_acc": s_acc,
                })
                ix0, ix1 = self._cell(min(x1, x2)), self._cell(max(x1, x2))
                iy0, iy1 = self._cell(min(y1, y2)), self._cell(max(y1, y2))
                for ix in range(ix0, ix1 + 1):
                    for iy in range(iy0, iy1 + 1):
                        self.grid[(ix, iy)].append(seg_idx)
                s_acc += seg_len

    @staticmethod
    def load(path: str) -> "LaneIndex":
        if map_pb2 is None or not hasattr(map_pb2, "Map"):
            raise RuntimeError("map_pb2.Map import failed")
        mp = map_pb2.Map()
        with open(path, "rb") as f:
            mp.ParseFromString(f.read())
        lane2road = {}
        for road in getattr(mp, "road", []):
            rid = id_str(getattr(road, "id", None))
            for sec in getattr(road, "section", []):
                for lid in getattr(sec, "lane_id", []):
                    lane2road[id_str(lid)] = rid
        lanes = []
        for lane in getattr(mp, "lane", []):
            lid = id_str(getattr(lane, "id", None))
            pts = []
            for seg in getattr(getattr(lane, "central_curve", None), "segment", []):
                for p in getattr(getattr(seg, "line_segment", None), "point", []):
                    x, y = sf(getattr(p, "x", math.nan)), sf(getattr(p, "y", math.nan))
                    if not isn(x) and not isn(y) and (not pts or abs(pts[-1][0] - x) > 1e-9 or abs(pts[-1][1] - y) > 1e-9):
                        pts.append((x, y))
            if lid and pts:
                lanes.append({"lane_id": lid, "road_id": lane2road.get(lid, ""), "points": pts, "length": sf(getattr(lane, "length", math.nan))})
        return LaneIndex(lanes)

    def nearest(self, x: float, y: float, heading: float, radius: float = 10.0) -> Dict[str, Any]:
        best = {"nearest_lane_id": "", "road_id": "", "lane_s": math.nan, "signed_l": math.nan, "distance_m": math.nan, "heading_diff": math.nan}
        if any(isn(v) for v in [x, y]) or radius < 0:
            return best

        ix0, ix1 = self._cell(x - radius), self._cell(x + radius)
        iy0, iy1 = self._cell(y - radius), self._cell(y + radius)
        candidate_ids = set()
        for ix in range(ix0, ix1 + 1):
            for iy in range(iy0, iy1 + 1):
                candidate_ids.update(self.grid.get((ix, iy), ()))

        bd = math.inf
        # Segment ids preserve original lane/segment traversal order, including
        # deterministic tie handling from the previous implementation.
        for seg_idx in sorted(candidate_ids):
            seg = self.segments[seg_idx]
            x1, y1 = seg["x1"], seg["y1"]
            vx, vy, seg2 = seg["vx"], seg["vy"], seg["seg2"]
            t = max(0.0, min(1.0, ((x - x1) * vx + (y - y1) * vy) / seg2))
            cx, cy = x1 + t * vx, y1 + t * vy
            d = math.hypot(x - cx, y - cy)
            if d < bd and d <= radius:
                seg_len = seg["seg_len"]
                lane_heading = math.atan2(vy, vx)
                signed_l = (vx * (y - y1) - vy * (x - x1)) / seg_len
                best = {
                    "nearest_lane_id": seg["lane_id"],
                    "road_id": seg["road_id"],
                    "lane_s": seg["s_acc"] + t * seg_len,
                    "signed_l": signed_l,
                    "distance_m": d,
                    "heading_diff": abs(normalize(heading - lane_heading)),
                }
                bd = d
        return best

# ----------------------------- extractors -----------------------------

def planning_extract(st: Store, base: Dict[str, Any], msg: Any, args: Any) -> None:
    seq = si(base.get("header_sequence_num"))
    pts = list(getattr(msg, "trajectory_point", []))
    kappas = [sf(getattr(getattr(tp, "path_point", None), "kappa", math.nan)) for tp in pts]
    kappas = [k for k in kappas if not isn(k)]
    speeds = [sf(getattr(tp, "v", math.nan)) for tp in pts if not isn(sf(getattr(tp, "v", math.nan)))]
    lane_ids, target_lane_ids = rep_ids(msg, "lane_id"), rep_ids(msg, "target_lane_id")
    head = dict(base, planning_seq=seq, trajectory_point_size=len(pts), total_path_length=sf(getattr(msg, "total_path_length", math.nan)), total_path_time=sf(getattr(msg, "total_path_time", math.nan)), is_replan=int(bool(getattr(msg, "is_replan", False))), replan_reason=str(getattr(msg, "replan_reason", "")), trajectory_type=enum_name(msg, "trajectory_type"), gear=enum_name(msg, "gear"), lane_id_count=len(lane_ids), target_lane_id_count=len(target_lane_ids))
    st.add("02_planning/planning_header.csv", head)
    summ = dict(head, max_abs_kappa=max([abs(k) for k in kappas]) if kappas else math.nan, min_kappa=min(kappas) if kappas else math.nan, max_kappa=max(kappas) if kappas else math.nan, max_v=max(speeds) if speeds else math.nan, min_v=min(speeds) if speeds else math.nan, lane_ids_json=jd(lane_ids), target_lane_ids_json=jd(target_lane_ids))
    if pts:
        summ.update({f"first_{k}": v for k, v in path_point("traj", pts[0]).items()})
        summ.update({f"last_{k}": v for k, v in path_point("traj", pts[-1]).items()})
    st.add("02_planning/planning_trajectory_summary.csv", summ)
    estop, advice = getattr(msg, "estop", None), getattr(msg, "engage_advice", None)
    st.add("02_planning/planning_status.csv", dict(head, estop_is_estop=int(bool(getattr(estop, "is_estop", False))) if estop else 0, estop_reason=str(getattr(estop, "reason", "")) if estop else "", engage_advice=enum_name(advice, "advice") if advice else "", engage_advice_reason=str(getattr(advice, "reason", "")) if advice else "", decision_json=proto_json(getattr(msg, "decision", None), args.json_max_chars)))
    rh = getattr(msg, "routing_header", None)
    st.add("02_planning/planning_routing_header.csv", dict(base, planning_seq=seq, **header("routing_header", rh)))
    st.add("02_planning/planning_debug_raw.jsonl", dict(base, planning_seq=seq, debug_json=proto_json(getattr(msg, "debug", None), args.json_max_chars)))
    lat = getattr(msg, "latency_stats", None)
    if lat:
        tasks = list(getattr(lat, "task_stats", [])) or [None]
        for i, task in enumerate(tasks):
            st.add("02_planning/planning_latency_stats.csv", dict(base, planning_seq=seq, total_time_ms=sf(getattr(lat, "total_time_ms", math.nan)), task_index=i if task else -1, task_name=str(getattr(task, "name", "")) if task else "", task_time_ms=sf(getattr(task, "time_ms", math.nan)) if task else math.nan))
    dec = getattr(msg, "decision", None)
    if dec:
        st.add("02_planning/planning_decision.csv", dict(base, planning_seq=seq, decision_scope="main", decision_json=proto_json(getattr(dec, "main_decision", None), args.json_max_chars)))
        obj_dec = getattr(dec, "object_decision", None)
        for od in getattr(obj_dec, "decision", []):
            st.add("02_planning/planning_obstacle_decision.csv", dict(base, planning_seq=seq, obstacle_id=str(getattr(od, "id", "")), decision_json=proto_json(od, args.json_max_chars)))
    keep = (args.seq_start is None or seq >= args.seq_start) and (args.seq_end is None or seq <= args.seq_end)
    if keep:
        for i, tp in enumerate(pts):
            row = dict(base, planning_seq=seq, point_index=i, trajectory_point_size=len(pts), trajectory_type=head["trajectory_type"], gear=head["gear"], lane_ids_json=jd(lane_ids), target_lane_ids_json=jd(target_lane_ids))
            row.update(path_point("traj", tp)); st.add("02_planning/planning_trajectory_points.csv", row)
            if i < args.first_n_points: st.add("02_planning/planning_trajectory_first_points.csv", row)
        # Debug reflection: stage/reference/stitch/path boundary/cost.
        dbg = getattr(msg, "debug", None)
        for p, sub in iter_msg(dbg, "debug", max_depth=12):
            pl = p.lower()
            if hasattr(sub, "path_point") or (hasattr(sub, "x") and hasattr(sub, "y")):
                row = dict(base, planning_seq=seq, debug_path=p)
                if hasattr(sub, "path_point"): row.update(path_point("point", sub))
                else: row.update(point_xyz("point", sub)); row.update({"point_s": sf(getattr(sub, "s", math.nan)), "point_theta": sf(getattr(sub, "theta", math.nan)), "point_kappa": sf(getattr(sub, "kappa", math.nan))})
                if any(k in pl for k in ["stage", "path", "trajectory", "candidate", "reference", "stitch"]): st.add("02_planning/planning_debug_stage_points.csv", row)
                if "stitch" in pl: st.add("02_planning/planning_stitching_trajectory.csv", row)
                if "reference" in pl or "ref_line" in pl or "referenceline" in pl: st.add("02_planning/planning_reference_line.csv", row)
        for p, v in iter_scalar(dbg, "debug", max_depth=12):
            pl = p.lower()
            if "cost" in pl or "score" in pl:
                st.add("02_planning/planning_optimizer_costs.csv", dict(base, planning_seq=seq, cost_path=p, cost_value=sf(v, math.nan), cost_raw=jd(v, args.json_max_chars)))
            if "boundary" in pl or "bound" in pl:
                st.add("02_planning/planning_path_boundary.csv", dict(base, planning_seq=seq, boundary_path=p, boundary_value=jd(v, args.json_max_chars)))


def control_extract(st: Store, base: Dict[str, Any], msg: Any, args: Any) -> None:
    seq = si(base.get("header_sequence_num"))
    debug = getattr(msg, "debug", None); lat = getattr(debug, "simple_lat_debug", None) if debug else None; lon = getattr(debug, "simple_lon_debug", None) if debug else None; inp = getattr(debug, "input_debug", None) if debug else None
    cmd = dict(base, control_seq=seq, throttle=sf(getattr(msg, "throttle", math.nan)), brake=sf(getattr(msg, "brake", math.nan)), steering_target=sf(getattr(msg, "steering_target", math.nan)), steering_rate=sf(getattr(msg, "steering_rate", math.nan)), speed_target=sf(getattr(msg, "speed", math.nan)), acceleration_target=sf(getattr(msg, "acceleration", math.nan)), gear_location=enum_name(msg, "gear_location"))
    st.add("03_control/control_command.csv", cmd)
    hdr = dict(base, control_seq=seq)
    for name, h in {"input_trajectory_header": getattr(inp, "trajectory_header", None) if inp else None, "latest_replan_trajectory_header": getattr(inp, "latest_replan_trajectory_header", None) if inp else None, "input_localization_header": getattr(inp, "localization_header", None) if inp else None, "input_canbus_header": getattr(inp, "canbus_header", None) if inp else None}.items(): hdr.update(header(name, h))
    st.add("03_control/control_header.csv", hdr)
    lat_fields = ["lateral_error", "lateral_error_rate", "lateral_error_feedback", "heading_error", "heading_error_rate", "heading_error_feedback", "ref_heading", "heading", "curvature", "ref_speed", "steer_angle", "steer_angle_limited", "steer_angle_feedforward", "steer_angle_feedback", "steer_angle_feedback_augment", "steer_angle_lateral_contribution", "steer_angle_lateral_rate_contribution", "steer_angle_heading_contribution", "steer_angle_heading_rate_contribution", "lateral_acceleration", "lateral_centripetal_acceleration", "lateral_jerk", "steering_position"]
    latrow = dict(base, control_seq=seq)
    for f in lat_fields: latrow[f"lat_{f}"] = sf(getattr(lat, f, math.nan)) if lat else math.nan
    st.add("03_control/control_lat_debug.csv", latrow)
    st.add("03_control/control_steering_breakdown.csv", dict(cmd, **{k: v for k, v in latrow.items() if k.startswith("lat_")}))
    lon_fields = ["station_reference", "station_error", "preview_station_error", "speed_reference", "speed_error", "preview_speed_reference", "preview_speed_error", "acceleration_reference", "acceleration_cmd", "current_speed", "current_acceleration", "current_station", "path_remain", "throttle_cmd", "brake_cmd", "slope_offset"]
    lonrow = dict(base, control_seq=seq)
    for f in lon_fields: lonrow[f"lon_{f}"] = sf(getattr(lon, f, math.nan)) if lon else math.nan
    st.add("03_control/control_lon_debug.csv", lonrow)
    for kind, tp in {"lon_current_matched_point": getattr(lon, "current_matched_point", None) if lon else None, "lon_current_reference_point": getattr(lon, "current_reference_point", None) if lon else None, "lon_preview_reference_point": getattr(lon, "preview_reference_point", None) if lon else None, "lat_current_target_point": getattr(lat, "current_target_point", None) if lat else None, "lat_current_matched_point": getattr(lat, "current_matched_point", None) if lat else None, "lat_preview_reference_point": getattr(lat, "preview_reference_point", None) if lat else None}.items():
        if tp is not None:
            row = dict(base, control_seq=seq, point_kind=kind); row.update(hdr); row.update(path_point("point", tp)); st.add("03_control/control_current_target_point.csv", row)
    st.add("03_control/control_vehicle_state.csv", dict(hdr, input_debug_vehicle_state_json=proto_json(inp, args.json_max_chars), **selected_scalars(inp, ["vehicle", "localization", "pose", "x", "y", "heading", "speed", "timestamp"], 120)))
    st.add("03_control/control_debug_raw.jsonl", dict(base, control_seq=seq, debug_json=proto_json(debug, args.json_max_chars)))
    latstats = getattr(msg, "latency_stats", None) or (getattr(debug, "latency_stats", None) if debug else None)
    if latstats:
        for i, task in enumerate(list(getattr(latstats, "task_stats", [])) or [None]):
            st.add("03_control/control_latency.csv", dict(base, control_seq=seq, total_time_ms=sf(getattr(latstats, "total_time_ms", math.nan)), task_index=i if task else -1, task_name=str(getattr(task, "name", "")) if task else "", task_time_ms=sf(getattr(task, "time_ms", math.nan)) if task else math.nan))


def localization_extract(st: Store, base: Dict[str, Any], msg: Any, args: Any) -> None:
    pose = getattr(msg, "pose", None); pos = getattr(pose, "position", None) if pose else None; ori = getattr(pose, "orientation", None) if pose else None
    pose_row = dict(base, measurement_time=sf(getattr(msg, "measurement_time", math.nan)), x=sf(getattr(pos, "x", math.nan)), y=sf(getattr(pos, "y", math.nan)), z=sf(getattr(pos, "z", math.nan)), heading=sf(getattr(pose, "heading", math.nan)) if pose else math.nan, qx=sf(getattr(ori, "qx", getattr(ori, "x", math.nan))), qy=sf(getattr(ori, "qy", getattr(ori, "y", math.nan))), qz=sf(getattr(ori, "qz", getattr(ori, "z", math.nan))), qw=sf(getattr(ori, "qw", getattr(ori, "w", math.nan))))
    st.add("01_localization_chassis/localization_pose.csv", pose_row)
    vel = getattr(pose, "linear_velocity", None) if pose else None; acc = getattr(pose, "linear_acceleration", None) if pose else None; av = getattr(pose, "angular_velocity", None) if pose else None
    vx, vy, vz = sf(getattr(vel, "x", math.nan)), sf(getattr(vel, "y", math.nan)), sf(getattr(vel, "z", math.nan))
    st.add("01_localization_chassis/localization_velocity_acc.csv", dict(base, measurement_time=sf(getattr(msg, "measurement_time", math.nan)), vx=vx, vy=vy, vz=vz, speed=math.sqrt(vx*vx+vy*vy+vz*vz) if not any(isn(v) for v in [vx,vy,vz]) else math.nan, ax=sf(getattr(acc, "x", math.nan)), ay=sf(getattr(acc, "y", math.nan)), az=sf(getattr(acc, "z", math.nan)), angular_x=sf(getattr(av, "x", math.nan)), angular_y=sf(getattr(av, "y", math.nan)), angular_z=sf(getattr(av, "z", math.nan))))
    st.add("01_localization_chassis/localization_status.csv", dict(base, measurement_time=sf(getattr(msg, "measurement_time", math.nan)), status_json=proto_json(getattr(msg, "localization_status", None), args.json_max_chars), pose_status_json=proto_json(getattr(pose, "pose_status", None) if pose else None, args.json_max_chars), **selected_scalars(msg, ["status", "quality", "uncertainty"], 100)))


def chassis_extract(st: Store, base: Dict[str, Any], msg: Any) -> None:
    row = dict(base, speed_mps=sf(getattr(msg, "speed_mps", math.nan)), throttle_percentage=sf(getattr(msg, "throttle_percentage", math.nan)), brake_percentage=sf(getattr(msg, "brake_percentage", math.nan)), steering_percentage=sf(getattr(msg, "steering_percentage", math.nan)), throttle_percentage_cmd=sf(getattr(msg, "throttle_percentage_cmd", math.nan)), brake_percentage_cmd=sf(getattr(msg, "brake_percentage_cmd", math.nan)), steering_percentage_cmd=sf(getattr(msg, "steering_percentage_cmd", math.nan)), steering_timestamp=sf(getattr(msg, "steering_timestamp", math.nan)), gear_location=enum_name(msg, "gear_location"), driving_mode=enum_name(msg, "driving_mode"), yaw_rate=sf(getattr(msg, "yaw_rate", math.nan)), angular_velocity_z=sf(getattr(msg, "angular_velocity_z", math.nan)))
    st.add("01_localization_chassis/chassis.csv", row)
    sig = getattr(msg, "signal", None)
    st.add("01_localization_chassis/chassis_signal.csv", dict(base, gear_location=row["gear_location"], driving_mode=row["driving_mode"], turn_signal=enum_name(sig, "turn_signal"), horn=int(bool(getattr(sig, "horn", False))) if sig else 0, high_beam=int(bool(getattr(sig, "high_beam", False))) if sig else 0, low_beam=int(bool(getattr(sig, "low_beam", False))) if sig else 0, emergency_light=int(bool(getattr(sig, "emergency_light", False))) if sig else 0, chassis_error_mask=si(getattr(msg, "chassis_error_mask", 0))))


def tf_extract(st: Store, base: Dict[str, Any], msg: Any, table: str) -> None:
    transforms = list(getattr(msg, "transforms", [])) or ([msg] if hasattr(msg, "transform") else [])
    for i, tmsg in enumerate(transforms):
        h = getattr(tmsg, "header", None); tr = getattr(tmsg, "transform", None); trans = getattr(tr, "translation", None) if tr else None; rot = getattr(tr, "rotation", None) if tr else None
        st.add(table, dict(base, tf_index=i, parent_frame_id=str(getattr(h, "frame_id", "")) if h else "", child_frame_id=str(getattr(tmsg, "child_frame_id", "")), tf_timestamp_sec=sf(getattr(h, "timestamp_sec", math.nan)) if h else math.nan, tx=sf(getattr(trans, "x", math.nan)), ty=sf(getattr(trans, "y", math.nan)), tz=sf(getattr(trans, "z", math.nan)), qx=sf(getattr(rot, "qx", getattr(rot, "x", math.nan))), qy=sf(getattr(rot, "qy", getattr(rot, "y", math.nan))), qz=sf(getattr(rot, "qz", getattr(rot, "z", math.nan))), qw=sf(getattr(rot, "qw", getattr(rot, "w", math.nan)))))


def prediction_extract(st: Store, base: Dict[str, Any], msg: Any, args: Any) -> None:
    st.add("04_prediction_perception/prediction_raw.jsonl", dict(base, raw_json=proto_json(msg, args.json_max_chars)))
    for obs in getattr(msg, "prediction_obstacle", []):
        po = getattr(obs, "perception_obstacle", None); pos = getattr(po, "position", None) if po else None; vel = getattr(po, "velocity", None) if po else None; oid = si(getattr(po, "id", getattr(obs, "id", 0)))
        st.add("04_prediction_perception/prediction_obstacles.csv", dict(base, obstacle_id=oid, obstacle_type=enum_name(po, "type") if po else "", priority=enum_name(obs, "priority"), x=sf(getattr(pos, "x", math.nan)), y=sf(getattr(pos, "y", math.nan)), z=sf(getattr(pos, "z", math.nan)), theta=sf(getattr(po, "theta", math.nan)) if po else math.nan, vx=sf(getattr(vel, "x", math.nan)), vy=sf(getattr(vel, "y", math.nan)), vz=sf(getattr(vel, "z", math.nan)), trajectory_count=len(list(getattr(obs, "trajectory", []))), obstacle_json=proto_json(obs, args.json_max_chars)))
        for ti, tr in enumerate(getattr(obs, "trajectory", [])):
            for pi, tp in enumerate(getattr(tr, "trajectory_point", [])):
                row = dict(base, obstacle_id=oid, trajectory_index=ti, point_index=pi, probability=sf(getattr(tr, "probability", math.nan))); row.update(path_point("pred", tp)); st.add("04_prediction_perception/prediction_trajectories.csv", row)


def perception_extract(st: Store, base: Dict[str, Any], msg: Any, args: Any) -> None:
    st.add("04_prediction_perception/perception_raw.jsonl", dict(base, raw_json=proto_json(msg, args.json_max_chars)))
    for obs in getattr(msg, "perception_obstacle", []):
        pos, vel, acc = getattr(obs, "position", None), getattr(obs, "velocity", None), getattr(obs, "acceleration", None); oid = si(getattr(obs, "id", 0))
        st.add("04_prediction_perception/perception_obstacles.csv", dict(base, obstacle_id=oid, obstacle_type=enum_name(obs, "type"), timestamp=sf(getattr(obs, "timestamp", math.nan)), x=sf(getattr(pos, "x", math.nan)), y=sf(getattr(pos, "y", math.nan)), z=sf(getattr(pos, "z", math.nan)), theta=sf(getattr(obs, "theta", math.nan)), vx=sf(getattr(vel, "x", math.nan)), vy=sf(getattr(vel, "y", math.nan)), vz=sf(getattr(vel, "z", math.nan)), ax=sf(getattr(acc, "x", math.nan)), ay=sf(getattr(acc, "y", math.nan)), az=sf(getattr(acc, "z", math.nan)), length=sf(getattr(obs, "length", math.nan)), width=sf(getattr(obs, "width", math.nan)), height=sf(getattr(obs, "height", math.nan)), confidence=sf(getattr(obs, "confidence", math.nan)), tracking_time=sf(getattr(obs, "tracking_time", math.nan)), polygon_point_count=len(list(getattr(obs, "polygon_point", []))), obstacle_json=proto_json(obs, args.json_max_chars)))
        for pi, p in enumerate(getattr(obs, "polygon_point", [])):
            st.add("04_prediction_perception/perception_obstacle_points.csv", dict(base, obstacle_id=oid, point_index=pi, **point_xyz("polygon", p)))

# ----------------------------- derived tables -----------------------------

def nearest(rows: List[Dict[str, Any]], t: float, times: Optional[List[float]] = None) -> Optional[Dict[str, Any]]:
    if not rows or isn(t):
        return None
    if times is None:
        times = [sf(r.get("record_time_sec")) for r in rows]
    i = bisect.bisect_left(times, t)
    cand = []
    if i < len(rows):
        cand.append(rows[i])
    if i > 0:
        cand.append(rows[i - 1])
    return min(cand, key=lambda r: abs(sf(r.get("record_time_sec")) - t)) if cand else None


def build_derived(st: Store, args: Any, map_index: Optional[LaneIndex]) -> None:
    idx = st.rows.get("00_meta/record_message_index.csv", [])
    by_ch: Dict[str, List[float]] = defaultdict(list)
    for r in idx: by_ch[r["channel"]].append(sf(r["record_time_sec"]))
    for ch, ts in sorted(by_ch.items()):
        ts = sorted([t for t in ts if not isn(t)]); periods = [(ts[i]-ts[i-1])*1000 for i in range(1,len(ts))]; dur = ts[-1]-ts[0] if len(ts)>1 else 0
        med = statistics.median(periods) if periods else math.nan
        st.add("00_meta/record_topic_rate.csv", dict(channel=ch, message_count=len(ts), duration_sec=dur, rate_hz=(len(ts)-1)/dur if dur>0 and len(ts)>1 else math.nan, period_mean_ms=statistics.mean(periods) if periods else math.nan, period_median_ms=med, period_std_ms=statistics.pstdev(periods) if len(periods)>1 else 0 if periods else math.nan, period_min_ms=min(periods) if periods else math.nan, period_max_ms=max(periods) if periods else math.nan, gap_gt_1_5x_median_count=len([p for p in periods if not isn(med) and p>1.5*med])))
    # control-planning reuse
    planning = sorted(st.rows.get("02_planning/planning_trajectory_summary.csv", []), key=lambda r: sf(r.get("record_time_sec")))
    p_by_seq = {si(r.get("planning_seq")): r for r in planning}
    p_times = [sf(r.get("record_time_sec")) for r in planning]
    controls = sorted(st.rows.get("03_control/control_header.csv", []), key=lambda r: sf(r.get("record_time_sec")))
    reuse_rows = []
    for c in controls:
        pseq = si(c.get("input_trajectory_header_sequence_num")); t = sf(c.get("record_time_sec")); p = p_by_seq.get(pseq)
        if p is None and planning:
            j = bisect.bisect_right(p_times, t)-1; p = planning[j] if j>=0 else None
        pt = sf(p.get("record_time_sec")) if p else math.nan
        row = dict(control_seq=c.get("control_seq"), control_record_time_sec=t, control_header_timestamp_sec=c.get("header_timestamp_sec"), planning_header_sequence_num=pseq, planning_header_timestamp_sec=c.get("input_trajectory_header_timestamp_sec"), planning_publish_record_time_sec=pt, matched_planning_seq_from_record=p.get("planning_seq") if p else "", planning_age_ms=(t-pt)*1000 if p and not isn(t) and not isn(pt) else math.nan, planning_trajectory_point_size=p.get("trajectory_point_size") if p else "", planning_trajectory_type=p.get("trajectory_type") if p else "")
        reuse_rows.append(row)
    start = 0
    while start < len(reuse_rows):
        seq = reuse_rows[start]["planning_header_sequence_num"]
        end = start + 1
        while end < len(reuse_rows) and reuse_rows[end]["planning_header_sequence_num"] == seq:
            end += 1
        run = reuse_rows[start:end]
        for offset, row in enumerate(run, 1):
            row["reuse_count"] = len(run)
            row["reuse_index_in_run"] = offset
        valid_ages = [sf(x.get("planning_age_ms")) for x in run]
        valid_ages = [x for x in valid_ages if not isn(x)]
        st.add("07_diagnostics/control_reuse_summary.csv", dict(
            planning_seq=seq,
            reuse_count=len(run),
            first_control_seq=run[0].get("control_seq") if run else "",
            last_control_seq=run[-1].get("control_seq") if run else "",
            max_planning_age_ms=max(valid_ages) if valid_ages else math.nan,
        ))
        start = end
    st.extend("03_control/control_planning_reuse.csv", reuse_rows)
    st.extend("07_diagnostics/planning_control_alignment.csv", reuse_rows)
    # target point compare
    pp_by_seq = defaultdict(list)
    for p in st.rows.get("02_planning/planning_trajectory_points.csv", []): pp_by_seq[si(p.get("planning_seq"))].append(p)
    for tr in st.rows.get("03_control/control_current_target_point.csv", []):
        pseq = si(tr.get("input_trajectory_header_sequence_num")); x, y = sf(tr.get("point_x")), sf(tr.get("point_y")); best, bd = None, math.inf
        for p in pp_by_seq.get(pseq, []):
            px, py = sf(p.get("traj_x")), sf(p.get("traj_y"))
            if not any(isn(v) for v in [x,y,px,py]):
                d = math.hypot(x-px, y-py)
                if d < bd: best, bd = p, d
        row = dict(tr, planning_seq_used=pseq, nearest_planning_point_index=best.get("point_index") if best else "", nearest_distance_m=bd if best else math.nan, nearest_planning_kappa=best.get("traj_kappa") if best else math.nan)
        st.add("03_control/control_target_point_compare.csv", row)
    # feedback alignment
    chassis = sorted(st.rows.get("01_localization_chassis/chassis.csv", []), key=lambda r: sf(r.get("record_time_sec")))
    loc = sorted(st.rows.get("01_localization_chassis/localization_pose.csv", []), key=lambda r: sf(r.get("record_time_sec")))
    chassis_times = [sf(r.get("record_time_sec")) for r in chassis]
    loc_times = [sf(r.get("record_time_sec")) for r in loc]
    for c in sorted(st.rows.get("03_control/control_command.csv", []), key=lambda r: sf(r.get("record_time_sec"))):
        t = sf(c.get("record_time_sec")); ch = nearest(chassis, t, chassis_times); lo = nearest(loc, t, loc_times)
        row = dict(control_record_time_sec=t, control_seq=c.get("control_seq"), control_steering_target=c.get("steering_target"), control_throttle=c.get("throttle"), control_brake=c.get("brake"))
        if ch: row.update(chassis_record_time_sec=ch.get("record_time_sec"), chassis_time_delta_ms=(sf(ch.get("record_time_sec"))-t)*1000, chassis_speed_mps=ch.get("speed_mps"), chassis_steering_percentage=ch.get("steering_percentage"), chassis_steering_percentage_cmd=ch.get("steering_percentage_cmd"), chassis_brake_percentage=ch.get("brake_percentage"), chassis_throttle_percentage=ch.get("throttle_percentage"))
        if lo: row.update(localization_record_time_sec=lo.get("record_time_sec"), localization_time_delta_ms=(sf(lo.get("record_time_sec"))-t)*1000, localization_x=lo.get("x"), localization_y=lo.get("y"), localization_heading=lo.get("heading"))
        st.add("03_control/control_chassis_feedback.csv", row)
    # sensor reaction/age
    sensor_rows = sorted(st.rows.get("06_sensor_raw/sensor_timeline.csv", []), key=lambda r: sf(r.get("record_time_sec")))
    ctrl_cmd = sorted(st.rows.get("03_control/control_command.csv", []), key=lambda r: sf(r.get("record_time_sec")))
    ctrl_times = [sf(r.get("record_time_sec")) for r in ctrl_cmd]
    by_sensor_ch = defaultdict(list)
    for s in sensor_rows: by_sensor_ch[s.get("channel","")].append(s)
    for ch, rows in by_sensor_ch.items():
        rows = sorted(rows, key=lambda r: sf(r.get("record_time_sec")))
        for i, s in enumerate(rows):
            t = sf(s.get("record_time_sec")); next_t = sf(rows[i+1].get("record_time_sec")) if i+1<len(rows) else math.inf; j = bisect.bisect_left(ctrl_times, t); win=[]
            while j < len(ctrl_cmd) and ctrl_times[j] < next_t: win.append(ctrl_cmd[j]); j += 1
            fc, lc = (win[0] if win else None), (win[-1] if win else None)
            st.add("07_diagnostics/sensor_to_control_reaction_age.csv", dict(sensor_channel=ch, sensor_record_time_sec=t, sensor_header_timestamp_sec=s.get("header_timestamp_sec"), sensor_sequence_num=s.get("header_sequence_num"), control_count_until_next_sensor=len(win), first_control_seq=fc.get("control_seq") if fc else "", reaction_time_ms=(sf(fc.get("record_time_sec"))-t)*1000 if fc else math.nan, last_control_seq=lc.get("control_seq") if lc else "", data_age_ms=(sf(lc.get("record_time_sec"))-t)*1000 if lc else math.nan))
    # map projection
    if map_index:
        for lo in loc:
            m = map_index.nearest(sf(lo.get("x")), sf(lo.get("y")), sf(lo.get("heading")), args.lane_search_radius); st.add("05_routing_map/vehicle_lane_relation.csv", dict(lo, **{f"vehicle_{k}": v for k,v in m.items()}))
        for p in st.rows.get("02_planning/planning_trajectory_points.csv", []):
            m = map_index.nearest(sf(p.get("traj_x")), sf(p.get("traj_y")), sf(p.get("traj_theta")), args.lane_search_radius); st.add("05_routing_map/planning_trajectory_lane_projection.csv", dict(p, **{f"traj_{k}": v for k,v in m.items()}))
    # abnormal summary
    for ps in st.rows.get("02_planning/planning_status.csv", []):
        reasons=[]
        if si(ps.get("trajectory_point_size")) == 0: reasons.append("empty_trajectory")
        if si(ps.get("estop_is_estop")): reasons.append("estop")
        if str(ps.get("trajectory_type","")).upper() == "UNKNOWN": reasons.append("trajectory_type_unknown")
        if reasons: st.add("07_diagnostics/abnormal_frames_summary.csv", dict(module="planning", sequence_num=ps.get("planning_seq"), record_time_sec=ps.get("record_time_sec"), abnormal_reason="|".join(reasons), trajectory_point_size=ps.get("trajectory_point_size"), trajectory_type=ps.get("trajectory_type"), estop_reason=ps.get("estop_reason"), engage_advice=ps.get("engage_advice")))
    for cc in st.rows.get("03_control/control_command.csv", []):
        reasons=[]
        if sf(cc.get("brake",0)) > 10: reasons.append("brake_gt_10")
        if abs(sf(cc.get("steering_target",0))) > 90: reasons.append("large_steering_target")
        if reasons: st.add("07_diagnostics/abnormal_frames_summary.csv", dict(module="control", sequence_num=cc.get("control_seq"), record_time_sec=cc.get("record_time_sec"), abnormal_reason="|".join(reasons)))
    st.extend("07_diagnostics/module_timeline.csv", idx)

# ----------------------------- main -----------------------------

def run(args: Any) -> None:
    files = collect_files(args.record)
    if not files: raise FileNotFoundError("no record files found")
    if args.last_seconds is not None and args.last_seconds <= 0:
        raise ValueError("--last-seconds must be greater than 0")
    os.makedirs(args.out, exist_ok=True)
    st = Store(); cmap = cls_map(); parse_errors = defaultdict(int)

    file_bounds: Dict[str, Tuple[int, int, str]] = {}
    effective_start_ns = 0
    effective_end_ns = UINT64_MAX
    if args.last_seconds is not None:
        for rf in files:
            begin_ns, end_ns, source = record_time_bounds(rf)
            file_bounds[rf] = (begin_ns, end_ns, source)
        effective_end_ns = max(v[1] for v in file_bounds.values())
        effective_start_ns = max(0, effective_end_ns - int(round(args.last_seconds * 1e9)))
        print(
            f"[INFO] Tail window: last {args.last_seconds:g}s, "
            f"start={effective_start_ns} ns, end={effective_end_ns} ns"
        )
    map_index = None; map_error = ""
    if args.map:
        try:
            map_index = LaneIndex.load(args.map)
        except Exception as e:
            map_error = str(e); print(f"[WARN] HDMap skipped: {map_error}")
    else:
        map_error = "--map not provided"
    channel_stat: Dict[str, Dict[str, Any]] = {}
    processed_files: List[str] = []
    skipped_files: List[str] = []
    for rf in files:
        read_start_ns, read_end_ns = 0, UINT64_MAX
        if args.last_seconds is not None:
            file_begin_ns, file_end_ns, bounds_source = file_bounds[rf]
            if file_end_ns < effective_start_ns or file_begin_ns > effective_end_ns:
                skipped_files.append(rf)
                print(f"[INFO] Skipping {rf}: outside requested tail window")
                continue
            read_start_ns = max(effective_start_ns, file_begin_ns)
            read_end_ns = min(effective_end_ns, file_end_ns)
            print(
                f"[INFO] Reading {rf} in [{read_start_ns}, {read_end_ns}] ns "
                f"(bounds={bounds_source})"
            )
        else:
            print(f"[INFO] Reading {rf}")
        processed_files.append(rf)
        reader = RecordReader(rf)
        type_cache: Dict[str, str] = {}
        for item in reader.read_messages(read_start_ns, read_end_ns):
            ch, raw, typ, ts = unpack(item)
            if not ch:
                continue
            # Some RecordReader variants return (channel, raw, timestamp), without
            # data_type in the tuple. Query the reader metadata when available.
            if not typ:
                typ = type_cache.get(ch, "")
                if not typ:
                    try:
                        typ = reader.get_messagetype(ch)
                    except Exception:
                        try:
                            typ = reader.get_message_type(ch)
                        except Exception:
                            typ = ""
                    type_cache[ch] = str(typ or "")
            cls = class_for(ch, typ, cmap); msg = None; err = ""
            if cls:
                try: msg = parse(cls, raw)
                except Exception as e: err = str(e); parse_errors[ch] += 1
            base = common(rf, ch, typ, ts, msg) if msg is not None else dict(record_file=rf, record_time_ns=si(ts), record_time_sec=rtime_sec(ts), channel=ch, data_type=str(typ or ""), **header("header", None))
            idx = dict(base, raw_size_bytes=raw_len(raw), parsed_class=getattr(cls, "__name__", "") if cls else "", parse_error=err if err else "" if msg is not None else "unparsed_or_import_missing")
            st.add("00_meta/record_message_index.csv", idx)
            cs = channel_stat.setdefault(ch, dict(channel=ch, data_type=str(typ or ""), message_count=0, parsed_class=idx["parsed_class"], first_record_time_sec=base["record_time_sec"], last_record_time_sec=base["record_time_sec"], total_raw_size_bytes=0))
            cs["message_count"] += 1; cs["last_record_time_sec"] = base["record_time_sec"]; cs["total_raw_size_bytes"] += raw_len(raw); cs["duration_sec"] = sf(cs["last_record_time_sec"]) - sf(cs["first_record_time_sec"])
            c = ch.lower()
            if any(k in c for k in ["/sensor/", "camera", "lidar", "velodyne", "pointcloud", "radar"]): st.add("06_sensor_raw/sensor_timeline.csv", idx)
            if msg is None: continue
            logical = logical_channel(ch, typ, args)
            if logical == "planning": planning_extract(st, base, msg, args)
            elif logical == "control": control_extract(st, base, msg, args)
            elif logical == "localization": localization_extract(st, base, msg, args)
            elif logical == "chassis": chassis_extract(st, base, msg)
            elif logical == "tf": tf_extract(st, base, msg, "01_localization_chassis/tf.csv")
            elif logical == "tf_static": tf_extract(st, base, msg, "01_localization_chassis/tf_static.csv")
            elif logical == "routing_request":
                for i, wp in enumerate(getattr(msg, "waypoint", [])):
                    pose = getattr(wp, "pose", None); st.add("05_routing_map/routing_request.csv", dict(base, waypoint_index=i, lane_id=id_str(getattr(wp, "id", None)), s=sf(getattr(wp, "s", math.nan)), pose_x=sf(getattr(pose, "x", math.nan)), pose_y=sf(getattr(pose, "y", math.nan))))
            elif logical == "routing_response":
                st.add("05_routing_map/routing_response.csv", dict(base, road_count=len(list(getattr(msg, "road", []))), raw_json=proto_json(msg, args.json_max_chars)))
                for ri, road in enumerate(getattr(msg, "road", [])):
                    for pi, passage in enumerate(getattr(road, "passage", [])):
                        for si0, seg in enumerate(getattr(passage, "segment", [])):
                            st.add("05_routing_map/routing_lane_segments.csv", dict(base, road_index=ri, passage_index=pi, segment_index=si0, road_id=id_str(getattr(road,"id",None)), lane_id=id_str(getattr(seg,"id",None)), start_s=sf(getattr(seg,"start_s",math.nan)), end_s=sf(getattr(seg,"end_s",math.nan))))
            elif logical == "prediction": prediction_extract(st, base, msg, args)
            elif logical == "perception_obstacles": perception_extract(st, base, msg, args)
            elif logical == "traffic_light":
                for i, tl in enumerate(getattr(msg, "traffic_light", [])): st.add("04_prediction_perception/traffic_light.csv", dict(base, traffic_light_index=i, id=str(getattr(tl,"id","")), color=enum_name(tl,"color"), confidence=sf(getattr(tl,"confidence",math.nan)), tracking_time=sf(getattr(tl,"tracking_time",math.nan)), raw_json=proto_json(tl,args.json_max_chars)))
            elif logical == "gnss_best_pose": st.add("01_localization_chassis/gnss_best_pose.csv", dict(base, **selected_scalars(msg, ["latitude","longitude","height","status","type","time"], 100), raw_json=proto_json(msg,args.json_max_chars)))
            elif logical in ["odometry", "imu", "ins_stat"]:
                table = {"odometry":"gnss_odometry", "imu":"imu", "ins_stat":"ins_status"}[logical]
                st.add(f"01_localization_chassis/{table}.csv", dict(base, **selected_scalars(msg, ["time","status","position","velocity","acceleration","angular","linear","heading"], 160), raw_json=proto_json(msg,args.json_max_chars)))
            elif logical == "image":
                data = getattr(msg, "data", b""); st.add("06_sensor_raw/camera_image_index.csv", dict(base, camera_channel=ch, measurement_time=sf(getattr(msg,"measurement_time",math.nan)), frame_id=str(getattr(msg,"frame_id","")), encoding=str(getattr(msg,"encoding","")), width=si(getattr(msg,"width",0)), height=si(getattr(msg,"height",0)), step=si(getattr(msg,"step",0)), data_size_bytes=raw_len(data) if data else raw_len(raw)))
            elif logical == "lidar":
                pts = getattr(msg, "point", ())
                point_count = len(pts)
                st.add("06_sensor_raw/lidar_timestamps.csv", dict(base, point_count=point_count, measurement_time=sf(getattr(msg,"measurement_time",math.nan))))
                x_min = y_min = z_min = math.inf
                x_max = y_max = z_max = -math.inf
                for point_index, p in enumerate(pts):
                    if point_index >= 200000:
                        break
                    x,y,z=sf(getattr(p,"x",math.nan)),sf(getattr(p,"y",math.nan)),sf(getattr(p,"z",math.nan))
                    if not isn(x): x_min, x_max = min(x_min, x), max(x_max, x)
                    if not isn(y): y_min, y_max = min(y_min, y), max(y_max, y)
                    if not isn(z): z_min, z_max = min(z_min, z), max(z_max, z)
                st.add("06_sensor_raw/lidar_pointcloud_summary.csv", dict(
                    base,
                    point_count=point_count,
                    x_min=x_min if x_min != math.inf else math.nan,
                    x_max=x_max if x_max != -math.inf else math.nan,
                    y_min=y_min if y_min != math.inf else math.nan,
                    y_max=y_max if y_max != -math.inf else math.nan,
                    z_min=z_min if z_min != math.inf else math.nan,
                    z_max=z_max if z_max != -math.inf else math.nan,
                ))
            elif logical == "radar":
                st.add("06_sensor_raw/radar_timestamps.csv", idx)
                objs=[]
                for fn in ["contiobs","conti_obs","obstacle","objects","radar_obstacle"]:
                    if hasattr(msg, fn): objs=list(getattr(msg, fn)); break
                for i,o in enumerate(objs): st.add("06_sensor_raw/radar_objects.csv", dict(base, radar_object_index=i, obstacle_id=si(getattr(o,"obstacle_id",getattr(o,"id",0))), longitude_dist=sf(getattr(o,"longitude_dist",getattr(o,"range",math.nan))), lateral_dist=sf(getattr(o,"lateral_dist",getattr(o,"angle",math.nan))), longitude_vel=sf(getattr(o,"longitude_vel",getattr(o,"velocity",math.nan))), lateral_vel=sf(getattr(o,"lateral_vel",math.nan)), rcs=sf(getattr(o,"rcs",math.nan)), raw_json=proto_json(o,args.json_max_chars)))
            elif logical == "system_event": st.add("07_diagnostics/system_events.csv", dict(base, system_channel=ch, raw_json=proto_json(msg,args.json_max_chars)))
    for cs in channel_stat.values(): st.add("00_meta/record_channels.csv", cs)
    build_derived(st, args, map_index)
    st.write_all(args.out)
    summary = {
        "record_files": files,
        "processed_record_files": processed_files,
        "skipped_record_files": skipped_files,
        "record_file_count": len(files),
        "record_total_size_bytes": sum(os.path.getsize(p) for p in files if os.path.exists(p)),
        "channel_count": len(channel_stat),
        "message_count": len(st.rows.get("00_meta/record_message_index.csv", [])),
        "parse_errors": dict(parse_errors),
        "map_path": args.map,
        "map_error": map_error,
        "last_seconds_requested": args.last_seconds,
        "effective_start_time_ns": effective_start_ns if args.last_seconds is not None else None,
        "effective_end_time_ns": effective_end_ns if args.last_seconds is not None else None,
        "effective_start_time_sec": rtime_sec(effective_start_ns) if args.last_seconds is not None else None,
        "effective_end_time_sec": rtime_sec(effective_end_ns) if args.last_seconds is not None else None,
        "record_bounds": {
            rf: {"begin_time_ns": b, "end_time_ns": e, "source": source}
            for rf, (b, e, source) in file_bounds.items()
        },
        "row_counts": {k: len(v) for k,v in sorted(st.rows.items())},
        "notes": [
            "record 只能解析已写入的 channel message",
            "planning_reference_line/path_boundary/optimizer_costs 依赖 ADCTrajectory.debug 是否序列化对应字段",
            "vehicle_lane_relation/planning_trajectory_lane_projection 依赖 --map",
            "--last-seconds 使用 record 时间戳窗口，所有输出表仅覆盖该窗口",
        ],
    }
    with open(os.path.join(args.out, "00_meta", "record_summary.json"), "w", encoding="utf-8") as f: json.dump(summary, f, ensure_ascii=False, indent=2)
    manifest = build_manifest()
    with open(os.path.join(args.out, "output_manifest.json"), "w", encoding="utf-8") as f: json.dump(manifest, f, ensure_ascii=False, indent=2)
    with open(os.path.join(args.out, "extraction_summary.json"), "w", encoding="utf-8") as f: json.dump(summary, f, ensure_ascii=False, indent=2)
    print("[DONE] Output directory:", args.out)
    for x in ["00_meta/record_summary.json", "00_meta/record_channels.csv", "02_planning/planning_trajectory_points.csv", "03_control/control_current_target_point.csv", "03_control/control_planning_reuse.csv", "03_control/control_chassis_feedback.csv", "07_diagnostics/abnormal_frames_summary.csv", "output_manifest.json"]:
        print(" -", os.path.join(args.out, x))


def build_manifest() -> Dict[str, Any]:
    return {
        "00_meta": ["record_summary.json", "record_channels.csv", "record_message_index.csv", "record_topic_rate.csv"],
        "01_localization_chassis": ["localization_pose.csv", "localization_velocity_acc.csv", "localization_status.csv", "chassis.csv", "chassis_signal.csv", "tf.csv", "tf_static.csv", "gnss_best_pose.csv", "gnss_odometry.csv", "imu.csv", "ins_status.csv"],
        "02_planning": ["planning_header.csv", "planning_trajectory_summary.csv", "planning_trajectory_points.csv", "planning_trajectory_first_points.csv", "planning_status.csv", "planning_latency_stats.csv", "planning_decision.csv", "planning_obstacle_decision.csv", "planning_routing_header.csv", "planning_debug_raw.jsonl", "planning_debug_stage_points.csv", "planning_stitching_trajectory.csv", "planning_reference_line.csv", "planning_path_boundary.csv", "planning_optimizer_costs.csv"],
        "03_control": ["control_command.csv", "control_header.csv", "control_latency.csv", "control_debug_raw.jsonl", "control_lat_debug.csv", "control_lon_debug.csv", "control_current_target_point.csv", "control_target_point_compare.csv", "control_planning_reuse.csv", "control_vehicle_state.csv", "control_steering_breakdown.csv", "control_chassis_feedback.csv"],
        "04_prediction_perception": ["prediction_obstacles.csv", "prediction_trajectories.csv", "prediction_raw.jsonl", "perception_obstacles.csv", "perception_obstacle_points.csv", "perception_raw.jsonl", "traffic_light.csv"],
        "05_routing_map": ["routing_request.csv", "routing_response.csv", "routing_lane_segments.csv", "vehicle_lane_relation.csv", "planning_trajectory_lane_projection.csv"],
        "06_sensor_raw": ["camera_image_index.csv", "lidar_timestamps.csv", "lidar_pointcloud_summary.csv", "radar_objects.csv", "radar_timestamps.csv", "sensor_timeline.csv"],
        "07_diagnostics": ["module_timeline.csv", "planning_control_alignment.csv", "control_reuse_summary.csv", "sensor_to_control_reaction_age.csv", "abnormal_frames_summary.csv", "system_events.csv"],
    }


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Apollo 10.0.0 record one-shot forensic extractor")
    p.add_argument("--record", nargs="+", required=True, help="record file(s) or directory")
    p.add_argument("--out", required=True, help="output directory")
    p.add_argument("--map", default="", help="optional base_map.bin for lane projection")
    p.add_argument("--planning-channel", default="/apollo/planning")
    p.add_argument("--control-channel", default="/apollo/control")
    p.add_argument("--chassis-channel", default="/apollo/canbus/chassis")
    p.add_argument("--localization-channel", default="/apollo/localization/pose")
    p.add_argument("--first-n-points", type=int, default=50)
    p.add_argument("--seq-start", type=int, default=None)
    p.add_argument("--seq-end", type=int, default=None)
    p.add_argument("--json-max-chars", type=int, default=0)
    p.add_argument(
        "--last-seconds",
        type=float,
        default=None,
        help="only parse the final N seconds of the combined record time range; omit for full parsing",
    )
    p.add_argument("--lane-search-radius", type=float, default=10.0)
    return p

if __name__ == "__main__":
    run(build_arg_parser().parse_args())
