"""Write analysis artifacts — SOP tables + debug companions."""

from __future__ import annotations

from pathlib import Path

import pandas as pd


def ensure_output_dirs(output_dir: Path) -> dict[str, Path]:
    dirs = {
        "tables": output_dir / "tables",
        "quality": output_dir / "quality",
        "debug": output_dir / "debug",
        "figures": output_dir / "figures",
        "root": output_dir,
    }
    for d in dirs.values():
        d.mkdir(parents=True, exist_ok=True)
    return dirs


def export_results(output_dir: Path, artifacts: dict[str, pd.DataFrame]) -> Path:
    dirs = ensure_output_dirs(output_dir)

    for sub in ("tables", "quality"):
        folder = output_dir / sub
        if folder.is_dir():
            for f in folder.glob("*.csv"):
                f.unlink()

    exports = {
        "module_phase_table": dirs["tables"] / "module_phase_table.csv",
        "message_handoff_table": dirs["tables"] / "message_handoff_table.csv",
        "trace_link_table": dirs["tables"] / "trace_link_table.csv",
        "e2e_frame_table": dirs["tables"] / "e2e_frame_table.csv",
        "control_usage_table": dirs["tables"] / "control_usage_table.csv",
        "quality_table": dirs["quality"] / "quality_table.csv",
        "drop_event_table": dirs["tables"] / "drop_event_table.csv",
        "latency_timeline_table": dirs["tables"] / "latency_timeline_table.csv",
        "latency_drop_alignment_table": dirs["tables"] / "latency_drop_alignment_table.csv",
        "e2e_summary": dirs["tables"] / "e2e_summary.csv",
        "module_phase_stats": dirs["tables"] / "module_phase_stats.csv",
        "drop_position_summary": dirs["tables"] / "drop_position_summary.csv",
        "run_periods": dirs["tables"] / "run_periods.csv",
        "deadline_miss_summary": dirs["tables"] / "deadline_miss_summary.csv",
    }

    debug_exports = {
        "trace_link_summary": dirs["debug"] / "trace_link_summary.csv",
        "message_handoff_stats": dirs["debug"] / "message_handoff_stats.csv",
        "control_cycle_detail": dirs["debug"] / "control_cycle_detail.csv",
        "message_handoff_unmatched": dirs["debug"] / "handoff_unmatched.csv",
        "quality_events": dirs["debug"] / "quality_events.csv",
        "quality_message_context": dirs["debug"] / "quality_message_context.csv",
        "quality_fusion_inputs": dirs["debug"] / "quality_fusion_inputs.csv",
        "trace_anchor": dirs["debug"] / "trace_anchor.csv",
        "fusion_bridge_quality": dirs["debug"] / "fusion_bridge_quality.csv",
        "fusion_bridge_debug": dirs["debug"] / "fusion_bridge_debug.csv",
        "anomalies_raw": dirs["debug"] / "anomalies_raw.csv",
        "anomalies": dirs["debug"] / "anomalies.csv",
        "incomplete_e2e_frames": dirs["debug"] / "incomplete_e2e_frames.csv",
        "planning_reuse_by_control": dirs["debug"] / "planning_reuse_by_control.csv",
        "trace_coverage": dirs["debug"] / "trace_coverage.csv",
        "trace_coverage_by_channel": dirs["debug"] / "trace_coverage_by_channel.csv",
        "fusion_parent_quality": dirs["debug"] / "fusion_parent_quality.csv",
    }

    for key, path in {**exports, **debug_exports}.items():
        if key.startswith("_"):
            continue
        if key in artifacts and isinstance(artifacts[key], pd.DataFrame):
            artifacts[key].to_csv(path, index=False)

    return output_dir
