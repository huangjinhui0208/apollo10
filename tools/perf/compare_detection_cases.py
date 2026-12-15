#!/usr/bin/env python3
"""Success / failure / borderline case comparison for lidar detection at high sensor rates."""

from __future__ import annotations

import argparse
import warnings
from datetime import datetime
from pathlib import Path

import numpy as np
import pandas as pd

CASE_COMPARE_COLS = [
    "case_type",
    "trace_id",
    "sensor_kind",
    "relative_time_s",
    "rt_ms",
    "dataage_ms",
    "sensor_to_fusion_ms",
    "ground_to_detection_wait_ms",
    "lidar_detection_compute_ms",
    "fusion_compute_ms",
    "pred_to_plan_lag_ms",
    "plan_to_ctrl_lag_ms",
    "control_reuse_count",
    "drop_same_window",
    "ddl_miss",
    "reason",
]

SATURATION_COLS = [
    "sensor_period_ms",
    "sample_count",
    "lidar_detection_p50",
    "lidar_detection_p95",
    "lidar_detection_p99",
    "lidar_detection_max",
    "detection_p95_over_period",
    "detection_miss_rate",
    "ground_to_detection_wait_p50",
    "ground_to_detection_wait_p95",
    "ground_to_detection_wait_p99",
    "sensor_to_fusion_p95",
    "rt_p95",
    "dataage_p95",
]

OPTIONAL_TABLES = [
    "e2e_frame_table.csv",
    "trace_link_table.csv",
    "module_phase_table.csv",
    "drop_event_table.csv",
    "latency_timeline_table.csv",
    "message_handoff_table.csv",
    "message_handoff_detail.csv",
    "planning_reuse_by_control.csv",
    "lidar_component_breakdown.csv",
    "sensor_to_fusion_breakdown.csv",
    "deadline_miss_summary.csv",
]

MOD_GROUND = "perception.pointcloud_ground_detection"
MOD_DETECTION = "perception.lidar_detection"
MOD_FUSION = "perception.multi_sensor_fusion"


def _load_csv(path: Path) -> pd.DataFrame | None:
    if not path.is_file():
        return None
    try:
        return pd.read_csv(path, low_memory=False)
    except Exception as exc:
        warnings.warn(f"failed to read {path}: {exc}")
        return None


def _num(s, default=np.nan) -> float:
    v = pd.to_numeric(s, errors="coerce")
    if pd.isna(v):
        return float(default)
    return float(v)


def _quantile(s: pd.Series, q: float) -> float:
    s = pd.to_numeric(s, errors="coerce").dropna()
    if s.empty:
        return float("nan")
    return round(float(s.quantile(q)), 3)


def _phase_latency(
    module_phase: pd.DataFrame | None,
    module: str,
    trace_id: str,
    phase_label: str = "total",
) -> float:
    if module_phase is None or module_phase.empty or not trace_id:
        return float("nan")
    sub = module_phase[
        (module_phase["module"] == module)
        & (module_phase["phase_label"] == phase_label)
        & (module_phase["trace_id"].astype(str) == str(trace_id))
    ]
    if sub.empty:
        return float("nan")
    return _num(sub.iloc[0]["latency_ms"])


def _phase_bounds(
    module_phase: pd.DataFrame | None,
    module: str,
    trace_id: str,
    phase_label: str = "total",
) -> tuple[float, float]:
    if module_phase is None or module_phase.empty or not trace_id:
        return float("nan"), float("nan")
    sub = module_phase[
        (module_phase["module"] == module)
        & (module_phase["phase_label"] == phase_label)
        & (module_phase["trace_id"].astype(str) == str(trace_id))
    ]
    if sub.empty:
        return float("nan"), float("nan")
    row = sub.iloc[0]
    return _num(row.get("enter_ns", 0), 0), _num(row.get("exit_ns", 0), 0)


def _ground_to_detection_wait(
    module_phase: pd.DataFrame | None,
    parent_trace_id: str,
    breakdown: pd.DataFrame | None = None,
) -> float:
    if breakdown is not None and not breakdown.empty:
        cols = {c.lower(): c for c in breakdown.columns}
        tid_col = cols.get("trace_id") or cols.get("parent_trace_id")
        wait_col = (
            cols.get("ground_to_detection_wait_ms")
            or cols.get("ground_to_detection_wait")
        )
        if tid_col and wait_col:
            sub = breakdown[breakdown[tid_col].astype(str) == str(parent_trace_id)]
            if not sub.empty:
                return _num(sub.iloc[0][wait_col])

    ground_exit = _phase_bounds(module_phase, MOD_GROUND, parent_trace_id)[1]
    det_enter = _phase_bounds(module_phase, MOD_DETECTION, parent_trace_id)[0]
    if ground_exit > 0 and det_enter > 0 and det_enter >= ground_exit:
        return round((det_enter - ground_exit) / 1e6, 3)
    return float("nan")


def _handoff_lag(
    handoff: pd.DataFrame | None,
    fusion_trace_id: str,
    edge_name: str,
) -> float:
    if handoff is None or handoff.empty or not fusion_trace_id:
        return float("nan")
    edge_col = "edge_name" if "edge_name" in handoff.columns else None
    if not edge_col:
        return float("nan")
    sub = handoff[
        (handoff[edge_col] == edge_name)
        & (handoff["trace_id"].astype(str) == str(fusion_trace_id))
    ]
    if sub.empty:
        return float("nan")
    col = "handoff_ms" if "handoff_ms" in sub.columns else None
    if not col:
        return float("nan")
    return _num(sub.iloc[0][col])


def _drop_same_window(
    drop_event: pd.DataFrame | None,
    relative_s: float,
    window_s: float = 1.0,
) -> int:
    if drop_event is None or drop_event.empty or pd.isna(relative_s):
        return 0
    rel_col = "relative_s" if "relative_s" in drop_event.columns else None
    if not rel_col:
        return 0
    rel = pd.to_numeric(drop_event[rel_col], errors="coerce")
    hits = (rel >= relative_s - window_s) & (rel <= relative_s + window_s)
    startup = drop_event.get("is_startup", pd.Series([0] * len(drop_event)))
    steady = ~startup.astype(str).isin(("1", "True", "true"))
    return int((hits & steady).any())


def _classify_case(
    *,
    period: float,
    rt: float,
    dataage: float,
    stf: float,
    wait: float,
    det_compute: float,
) -> tuple[str, str, int]:
    """Return (case_type, reason, ddl_miss)."""
    ddl_miss = 0
    reasons: list[str] = []

    fail = False
    if pd.notna(rt) and rt > 2 * period:
        fail = True
        reasons.append(f"RT>{2*period:.0f}ms")
        ddl_miss = 1
    if pd.notna(dataage) and dataage > 3 * period:
        fail = True
        reasons.append(f"DataAge>{3*period:.0f}ms")
        ddl_miss = 1
    if pd.notna(stf) and stf > 2 * period:
        fail = True
        reasons.append(f"sensor_to_fusion>{2*period:.0f}ms")
        ddl_miss = 1
    if pd.notna(wait) and wait > period:
        fail = True
        reasons.append(f"ground_wait>{period:.0f}ms")
        ddl_miss = 1
    if pd.notna(det_compute) and det_compute > period:
        fail = True
        reasons.append(f"detection_compute>{period:.0f}ms")
        ddl_miss = 1

    if fail:
        return "failure", "; ".join(reasons), ddl_miss

    success = (
        (pd.isna(rt) or rt <= 2 * period)
        and (pd.isna(dataage) or dataage <= 3 * period)
        and (pd.isna(stf) or stf <= 1.5 * period)
        and (pd.isna(wait) or wait <= 0.2 * period)
    )
    if success:
        return "success", "within success thresholds", 0

    border_reasons: list[str] = []
    if pd.notna(det_compute) and det_compute >= 0.9 * period:
        border_reasons.append(f"detection_compute>={0.9*period:.0f}ms")
    if pd.notna(wait) and wait >= 0.5 * period:
        border_reasons.append(f"ground_wait>={0.5*period:.0f}ms")
    if pd.notna(stf) and stf >= 1.5 * period:
        border_reasons.append(f"sensor_to_fusion>={1.5*period:.0f}ms")

    if border_reasons:
        return "borderline", "; ".join(border_reasons), int(
            pd.notna(det_compute) and det_compute > period
        )

    return "borderline", "mixed metrics, not strict success", 0


def _attribution_summary(df: pd.DataFrame, period: float) -> list[str]:
    """Section 9 decision rules."""
    if df.empty:
        return ["No samples to attribute."]

    fail = df[df["case_type"] == "failure"]
    if fail.empty:
        return ["No failure samples; check borderline rows for saturation trends."]

    det_high = fail["lidar_detection_compute_ms"] > period
    wait_high = fail["ground_to_detection_wait_ms"] > 0.5 * period

    lines: list[str] = []
    both = fail[det_high & wait_high]
    wait_only = fail[~det_high & wait_high]
    det_only = fail[det_high & ~wait_high]
    downstream = fail[~det_high & ~wait_high]

    if len(both):
        lines.append(
            f"**Case A** ({len(both)}): detection compute and pre-detection wait both elevated "
            "→ lidar_detection service time near/exceeds period, queue buildup likely."
        )
    if len(wait_only):
        lines.append(
            f"**Case B** ({len(wait_only)}): wait elevated, compute within period "
            "→ scheduling/callback queue/GPU queue/lock contention more likely than raw compute."
        )
    if len(det_only):
        lines.append(
            f"**Case C** ({len(det_only)}): compute elevated, wait normal "
            "→ bottleneck inside lidar_detection (inference/post-process/point cloud scale)."
        )
    if len(downstream):
        lines.append(
            f"**Case D** ({len(downstream)}): detection/wait normal but RT/DataAge high "
            "→ look at fusion→prediction→planning→control or source timestamp."
        )
    return lines


def build_case_compare(
    tables_dir: Path,
    sensor_period_ms: float,
    debug_dir: Path | None = None,
) -> tuple[pd.DataFrame, pd.DataFrame, list[str]]:
    notes: list[str] = []
    loaded: dict[str, pd.DataFrame] = {}

    search_dirs = [tables_dir]
    if debug_dir and debug_dir.is_dir():
        search_dirs.append(debug_dir)

    for name in OPTIONAL_TABLES:
        found = None
        for d in search_dirs:
            p = d / name
            df = _load_csv(p)
            if df is not None:
                found = df
                break
        if found is not None:
            loaded[name] = found
        else:
            notes.append(f"missing optional table: {name}")

    e2e = loaded.get("e2e_frame_table.csv")
    if e2e is None or e2e.empty:
        notes.append("e2e_frame_table.csv required but missing/empty — output will be empty")
        empty = pd.DataFrame(columns=CASE_COMPARE_COLS)
        sat = pd.DataFrame(columns=SATURATION_COLS)
        return empty, sat, notes

    trace_link = loaded.get("trace_link_table.csv")
    module_phase = loaded.get("module_phase_table.csv")
    handoff = loaded.get("message_handoff_detail.csv")
    if handoff is None:
        handoff = loaded.get("message_handoff_table.csv")
    drop_event = loaded.get("drop_event_table.csv")
    breakdown = loaded.get("lidar_component_breakdown.csv")
    if breakdown is None:
        breakdown = loaded.get("sensor_to_fusion_breakdown.csv")

    link_by_key: dict[tuple[str, str], pd.Series] = {}
    if trace_link is not None and not trace_link.empty:
        for _, r in trace_link.iterrows():
            key = (str(r["fusion_trace_id"]), str(r["parent_trace_id"]))
            link_by_key[key] = r

    rows: list[dict] = []
    period = float(sensor_period_ms)

    for _, frame in e2e.iterrows():
        fusion_id = str(frame.get("fusion_trace_id", ""))
        parent_id = str(frame.get("parent_trace_id", ""))
        sensor_kind = str(frame.get("sensor_kind", "") or "")

        link = link_by_key.get((fusion_id, parent_id))
        stf = _num(link["sensor_to_fusion_ms"]) if link is not None else float("nan")

        trace_key = parent_id if sensor_kind == "lidar" else parent_id
        wait = _ground_to_detection_wait(module_phase, trace_key, breakdown)
        det_compute = _phase_latency(module_phase, MOD_DETECTION, trace_key)
        fusion_compute = _phase_latency(module_phase, MOD_FUSION, fusion_id)
        if pd.isna(fusion_compute):
            fusion_compute = _phase_latency(module_phase, MOD_FUSION, parent_id)

        rt = _num(frame.get("reaction_time_ms"))
        dataage = _num(frame.get("data_age_ms", frame.get("data_lifetime_ms")))
        rel = _num(frame.get("relative_s"))
        reuse = int(_num(frame.get("control_reuse_count"), 0))

        pred_plan = _handoff_lag(handoff, fusion_id, "prediction_to_planning")
        plan_ctrl = _handoff_lag(handoff, fusion_id, "planning_to_control")

        case_type, reason, ddl_miss = _classify_case(
            period=period,
            rt=rt,
            dataage=dataage,
            stf=stf,
            wait=wait,
            det_compute=det_compute,
        )

        rows.append(
            {
                "case_type": case_type,
                "trace_id": fusion_id or parent_id,
                "sensor_kind": sensor_kind or "unknown",
                "relative_time_s": round(rel, 3) if pd.notna(rel) else float("nan"),
                "rt_ms": rt,
                "dataage_ms": dataage,
                "sensor_to_fusion_ms": stf,
                "ground_to_detection_wait_ms": wait,
                "lidar_detection_compute_ms": det_compute,
                "fusion_compute_ms": fusion_compute,
                "pred_to_plan_lag_ms": pred_plan,
                "plan_to_ctrl_lag_ms": plan_ctrl,
                "control_reuse_count": reuse,
                "drop_same_window": _drop_same_window(drop_event, rel),
                "ddl_miss": ddl_miss,
                "reason": reason,
            }
        )

    case_df = pd.DataFrame(rows)[CASE_COMPARE_COLS]

    lidar_df = case_df[case_df["sensor_kind"].str.lower() == "lidar"].copy()
    if lidar_df.empty:
        lidar_df = case_df.copy()
        notes.append("no lidar sensor_kind rows; saturation uses all samples")

    det = pd.to_numeric(lidar_df["lidar_detection_compute_ms"], errors="coerce").dropna()
    wait_s = pd.to_numeric(lidar_df["ground_to_detection_wait_ms"], errors="coerce").dropna()
    stf_s = pd.to_numeric(lidar_df["sensor_to_fusion_ms"], errors="coerce").dropna()
    rt_s = pd.to_numeric(lidar_df["rt_ms"], errors="coerce").dropna()
    age_s = pd.to_numeric(lidar_df["dataage_ms"], errors="coerce").dropna()

    p95_det = _quantile(det, 0.95)
    miss_rate = round(float((det > period).mean()), 4) if len(det) else float("nan")

    sat_row = {
        "sensor_period_ms": period,
        "sample_count": len(lidar_df),
        "lidar_detection_p50": _quantile(det, 0.50),
        "lidar_detection_p95": p95_det,
        "lidar_detection_p99": _quantile(det, 0.99),
        "lidar_detection_max": round(float(det.max()), 3) if len(det) else float("nan"),
        "detection_p95_over_period": round(p95_det / period, 3) if pd.notna(p95_det) else float("nan"),
        "detection_miss_rate": miss_rate,
        "ground_to_detection_wait_p50": _quantile(wait_s, 0.50),
        "ground_to_detection_wait_p95": _quantile(wait_s, 0.95),
        "ground_to_detection_wait_p99": _quantile(wait_s, 0.99),
        "sensor_to_fusion_p95": _quantile(stf_s, 0.95),
        "rt_p95": _quantile(rt_s, 0.95),
        "dataage_p95": _quantile(age_s, 0.95),
    }
    sat_df = pd.DataFrame([sat_row])[SATURATION_COLS]

    return case_df, sat_df, notes


def _df_to_md_table(df: pd.DataFrame) -> str:
    if df.empty:
        return "_empty_"
    cols = list(df.columns)
    lines = [
        "| " + " | ".join(cols) + " |",
        "| " + " | ".join("---" for _ in cols) + " |",
    ]
    for _, row in df.iterrows():
        lines.append("| " + " | ".join(str(row[c]) for c in cols) + " |")
    return "\n".join(lines)


def write_case_markdown(
    path: Path,
    case_df: pd.DataFrame,
    sat_df: pd.DataFrame,
    period: float,
    notes: list[str],
) -> None:
    counts = case_df["case_type"].value_counts().to_dict() if not case_df.empty else {}
    lines = [
        "# Detection Case Compare Summary",
        "",
        f"Generated: {datetime.now().isoformat(timespec='seconds')}",
        f"Sensor period: **{period} ms**",
        "",
        "## Sample counts",
        "",
        f"- success: {counts.get('success', 0)}",
        f"- failure: {counts.get('failure', 0)}",
        f"- borderline: {counts.get('borderline', 0)}",
        "",
    ]

    if not sat_df.empty:
        lines += ["## Saturation", ""]
        lines.append(_df_to_md_table(sat_df))
        lines.append("")

    attr = _attribution_summary(case_df, period)
    lines += ["## Attribution (section 9 rules)", ""]
    lines.extend(f"- {a}" for a in attr)
    lines.append("")

    if notes:
        lines += ["## Warnings", ""]
        lines.extend(f"- {n}" for n in notes)
        lines.append("")

    path.write_text("\n".join(lines), encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(description="Compare success/failure detection cases")
    parser.add_argument(
        "--tables-dir",
        required=True,
        help="Path to trace_analyzer analysis/tables directory",
    )
    parser.add_argument(
        "--sensor-period-ms",
        type=float,
        required=True,
        help="Sensor input period in ms (e.g. 60 or 70)",
    )
    parser.add_argument(
        "--out-dir",
        required=True,
        help="Output directory for case compare CSVs and Markdown",
    )
    parser.add_argument(
        "--debug-dir",
        default="",
        help="Optional analysis/debug directory for extra tables",
    )
    args = parser.parse_args()

    tables_dir = Path(args.tables_dir)
    out_dir = Path(args.out_dir)
    debug_dir = Path(args.debug_dir) if args.debug_dir else tables_dir.parent / "debug"
    out_dir.mkdir(parents=True, exist_ok=True)

    case_df, sat_df, notes = build_case_compare(
        tables_dir, args.sensor_period_ms, debug_dir=debug_dir
    )

    case_df.to_csv(out_dir / "success_failure_case_compare.csv", index=False)
    sat_df.to_csv(out_dir / "detection_saturation_summary.csv", index=False)
    write_case_markdown(
        out_dir / "case_compare_summary.md",
        case_df,
        sat_df,
        args.sensor_period_ms,
        notes,
    )

    print(
        f"[compare_detection_cases] rows={len(case_df)} "
        f"period={args.sensor_period_ms}ms -> {out_dir}"
    )
    if notes:
        for n in notes[:8]:
            print(f"  warn: {n}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
