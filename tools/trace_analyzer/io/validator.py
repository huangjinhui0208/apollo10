"""Quality checks for events / message_context / fusion_inputs."""

from __future__ import annotations

import pandas as pd

from trace_analyzer.config import INPUT_SEQ_REQUIRED_MODULES, SCHEMA_VERSION

ACCEPTED_SCHEMA_VERSIONS = frozenset({SCHEMA_VERSION, "e2e_trace_v2"})
from trace_analyzer.model.ids import is_nonzero_id


def _quality_row(check: str, dimension: str, key: str, value, note: str = "") -> dict:
    return {
        "check": check,
        "dimension": dimension,
        "key": key,
        "value": value,
        "note": note,
    }


def validate_events(events: pd.DataFrame) -> pd.DataFrame:
    rows: list[dict] = []
    if events.empty:
        rows.append(_quality_row("empty", "table", "events", 0, "no rows"))
        return pd.DataFrame(rows)

    total = len(events)
    rows.append(_quality_row("row_count", "table", "events", total))

    versions = events["schema_version"].unique().tolist()
    rows.append(_quality_row("schema_versions", "table", "events", ",".join(map(str, versions))))
    if len(versions) > 1:
        rows.append(
            _quality_row(
                "schema_version_mismatch",
                "table",
                "events",
                len(versions),
                "multiple schema_version values",
            )
        )
    elif versions and not all(v in ACCEPTED_SCHEMA_VERSIONS for v in versions):
        rows.append(
            _quality_row(
                "schema_version_unexpected",
                "table",
                "events",
                ",".join(map(str, versions)),
                f"expected one of {sorted(ACCEPTED_SCHEMA_VERSIONS)}",
            )
        )

    dup = events.duplicated(subset=["event_id", "pid"], keep=False)
    dup_count = int(dup.sum())
    rows.append(_quality_row("duplicate_event_id_pid", "table", "events", dup_count))

    zero_mono = int((events["mono_ns"] == 0).sum())
    rows.append(_quality_row("mono_ns_zero", "table", "events", zero_mono))

    empty_module = int((events["module"] == "").sum())
    empty_phase = int((events["phase"] == "").sum())
    rows.append(_quality_row("empty_module", "table", "events", empty_module))
    rows.append(_quality_row("empty_phase", "table", "events", empty_phase))

    trace_zero = int((~is_nonzero_id(events["trace_id"])).sum())
    rows.append(
        _quality_row(
            "trace_id_zero_ratio",
            "table",
            "events",
            round(trace_zero / total, 6),
            f"{trace_zero}/{total}",
        )
    )

    for module, cnt in events["module"].value_counts().items():
        rows.append(_quality_row("rows_by_module", "module", module, int(cnt)))

    for phase, cnt in events.groupby(["module", "phase"]).size().items():
        mod, ph = phase
        rows.append(_quality_row("rows_by_phase", f"{mod}", ph, int(cnt)))

    for module, grp in events.groupby("module"):
        z = int((~is_nonzero_id(grp["trace_id"])).sum())
        rows.append(
            _quality_row(
                "trace_id_zero_ratio",
                "module",
                module,
                round(z / len(grp), 6),
                f"{z}/{len(grp)}",
            )
        )

    return pd.DataFrame(rows)


def validate_messages(messages: pd.DataFrame) -> pd.DataFrame:
    rows: list[dict] = []
    if messages.empty:
        rows.append(_quality_row("empty", "table", "message_context", 0, "no rows"))
        return pd.DataFrame(rows)

    total = len(messages)
    rows.append(_quality_row("row_count", "table", "message_context", total))

    bad_edge = messages[~messages["edge"].isin(["in", "out"])]
    rows.append(_quality_row("invalid_edge", "table", "message_context", len(bad_edge)))

    ins = messages[messages["edge"] == "in"]
    outs = messages[messages["edge"] == "out"]

    in_bad_seq = int(((ins["input_seq"] == 0) | (ins["output_seq"] != 0)).sum())
    out_bad_seq = int(((outs["output_seq"] == 0) | (outs["input_seq"] != 0)).sum())
    rows.append(_quality_row("edge_in_bad_seq", "table", "message_context", in_bad_seq))
    rows.append(_quality_row("edge_out_bad_seq", "table", "message_context", out_bad_seq))

    zero_data_ts = int((messages["data_ts_ns"] == 0).sum())
    rows.append(
        _quality_row(
            "data_ts_ns_zero_ratio",
            "table",
            "message_context",
            round(zero_data_ts / total, 6),
            f"{zero_data_ts}/{total}",
        )
    )

    invalid_trace = int((~messages["trace_valid"]).sum())
    rows.append(
        _quality_row(
            "trace_valid_false_ratio",
            "table",
            "message_context",
            round(invalid_trace / total, 6),
            f"{invalid_trace}/{total}",
        )
    )

    for module, grp in messages.groupby("module"):
        has_in = (grp["edge"] == "in").any()
        has_out = (grp["edge"] == "out").any()
        if has_in and not has_out:
            rows.append(
                _quality_row("only_input_no_output", "module", module, 1, "has in, no out")
            )
        if has_out and not has_in:
            rows.append(
                _quality_row("only_output_no_input", "module", module, 1, "has out, no in")
            )

        for edge_name, edge_grp in grp.groupby("edge"):
            z = int((edge_grp["data_ts_ns"] == 0).sum())
            rows.append(
                _quality_row(
                    "data_ts_ns_zero_ratio",
                    f"{module}/{edge_name}",
                    module,
                    round(z / len(edge_grp), 6),
                    f"{z}/{len(edge_grp)}",
                )
            )

        if module in INPUT_SEQ_REQUIRED_MODULES:
            mod_in = grp[grp["edge"] == "in"]
            if not mod_in.empty:
                z = int((mod_in["input_seq"] == 0).sum())
                rows.append(
                    _quality_row(
                        "input_seq_zero",
                        "module",
                        module,
                        z,
                        f"on edge=in rows",
                    )
                )

    return pd.DataFrame(rows)


def validate_fusion(fusion: pd.DataFrame) -> pd.DataFrame:
    rows: list[dict] = []
    if fusion.empty:
        rows.append(_quality_row("empty", "table", "fusion_inputs", 0, "no rows"))
        return pd.DataFrame(rows)

    total = len(fusion)
    rows.append(_quality_row("row_count", "table", "fusion_inputs", total))

    zero_fusion = int((~is_nonzero_id(fusion["fusion_trace_id"])).sum())
    zero_parent = int((~is_nonzero_id(fusion["parent_trace_id"])).sum())
    rows.append(_quality_row("fusion_trace_id_zero", "table", "fusion_inputs", zero_fusion))
    rows.append(_quality_row("parent_trace_id_zero", "table", "fusion_inputs", zero_parent))

    same_id = int(
        (
            (fusion["fusion_trace_id"] == fusion["parent_trace_id"])
            & is_nonzero_id(fusion["fusion_trace_id"])
        ).sum()
    )
    rows.append(_quality_row("parent_eq_fusion", "table", "fusion_inputs", same_id))

    parents_per_fusion = fusion.groupby("fusion_trace_id")["parent_trace_id"].nunique()
    for fid, cnt in parents_per_fusion.items():
        rows.append(
            _quality_row("parents_per_fusion", "fusion_trace_id", str(fid), int(cnt))
        )

    for sensor, cnt in fusion["sensor"].value_counts().items():
        rows.append(_quality_row("rows_by_sensor", "sensor", sensor, int(cnt)))

    for kind, cnt in fusion["sensor_kind"].value_counts().items():
        rows.append(_quality_row("rows_by_sensor_kind", "sensor_kind", kind, int(cnt)))

    return pd.DataFrame(rows)


def validate_all(
    events: pd.DataFrame,
    messages: pd.DataFrame,
    fusion: pd.DataFrame,
) -> tuple[pd.DataFrame, pd.DataFrame, pd.DataFrame]:
    return (
        validate_events(events),
        validate_messages(messages),
        validate_fusion(fusion),
    )
