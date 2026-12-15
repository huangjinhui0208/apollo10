"""Column definitions for perf trace narrow tables."""

from __future__ import annotations

# Identity columns: always string in analyzer (avoid float64 precision loss).
ID_COLS_AS_STR = frozenset(
    {
        "trace_id",
        "parent_trace_id",
        "primary_parent_trace_id",
        "fusion_trace_id",
        "event_id",
    }
)

EVENTS_COLUMNS = [
    "run_id",
    "schema_version",
    "event_id",
    "trace_id",
    "proc_id",
    "module",
    "phase",
    "mono_ns",
    "pid",
    "tid",
]

MESSAGE_CONTEXT_COLUMNS = [
    "run_id",
    "schema_version",
    "event_id",
    "trace_id",
    "proc_id",
    "module",
    "edge",
    "mono_ns",
    "trace_valid",
    "channel",
    "input_seq",
    "output_seq",
    "data_ts_ns",
    "object_count",
    "primary_parent_trace_id",
    "parent_trace_count",
    "pid",
    "tid",
]

FUSION_INPUTS_COLUMNS = [
    "run_id",
    "schema_version",
    "fusion_trace_id",
    "parent_trace_id",
    "sensor",
    "sensor_kind",
    "frame_time_ns",
    "sensor_ts_ns",
    "object_count",
    "is_main_sensor",
]

TRACE_ANCHOR_COLUMNS = [
    "run_id",
    "schema_version",
    "trace_id",
    "sensor_kind",
    "sensor_id",
    "data_ts_ns",
    "sensor_time_sec",
    "preproc_enter_ns",
    "ingress_ms",
]

# Large counters: int64 (never float).
INT64_COLS = frozenset(
    {
        "mono_ns",
        "data_ts_ns",
        "frame_time_ns",
        "sensor_ts_ns",
        "preproc_enter_ns",
    }
)

INT32_COLS = frozenset(
    {
        "proc_id",
        "input_seq",
        "output_seq",
        "object_count",
        "pid",
        "tid",
    }
)

BOOL_COLUMNS = frozenset({"trace_valid", "is_main_sensor"})

# Backward compat alias used by older imports.
UINT64_COLUMNS = INT64_COLS
UINT32_COLUMNS = INT32_COLS
