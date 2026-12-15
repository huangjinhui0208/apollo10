"""Normalize an e2e_trace_v3 simulation run without changing its originals."""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path
import shutil
import tempfile
import uuid
from datetime import datetime, timezone

from prepare_record_inputs import prepare_record_inputs


TRACE_TABLES = ("events", "message_context", "fusion_inputs", "trace_anchor",
                "trace_health", "prediction_worker_events", "control_timer_diagnostics")


def digest(path):
    with Path(path).open("rb") as handle:
        return hashlib.file_digest(handle, "sha256").hexdigest()


def write_json(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding="utf-8")


def inspect_trace(run_dir):
    """Reject mixed runs, unsupported schema and explicitly conflicting clocks."""
    run_ids, files = set(), []
    required = {"events", "message_context", "fusion_inputs"}
    for table in TRACE_TABLES:
        paths = sorted((run_dir / "trace" / table).glob("*.csv"))
        if table in required and not paths:
            raise ValueError(f"Missing required trace table: {run_dir / 'trace' / table}")
        for path in paths:
            count = 0
            with path.open(encoding="utf-8-sig", newline="") as handle:
                reader = csv.DictReader(handle)
                if not reader.fieldnames or "run_id" not in reader.fieldnames:
                    raise ValueError(f"Trace table has no run_id column: {path}")
                for row in reader:
                    count += 1
                    if not row.get("run_id"):
                        raise ValueError(f"Empty run_id: {path}, row {reader.line_num}")
                    run_ids.add(row["run_id"])
                    expected = "async_writer_v3" if table == "trace_health" else "e2e_trace_v3"
                    if row.get("schema_version") != expected:
                        raise ValueError(f"Unsupported trace schema in {path}: {row.get('schema_version')}")
                    for key in ("timestamp_domain", "clockid", "clock_id", "clock_domain"):
                        if row.get(key) and row[key] != "CLOCK_MONOTONIC_RAW":
                            raise ValueError(f"Unsupported application clock in {path}: {row[key]}")
            files.append({"path": str(path), "relative_path": path.relative_to(run_dir).as_posix(),
                          "row_count": count, "size_bytes": path.stat().st_size, "sha256": digest(path)})
    if len(run_ids) != 1:
        raise ValueError(f"Trace must contain exactly one run_id, found: {sorted(run_ids)}")
    return next(iter(run_ids)), files


def prepare_run(run_dir, analysis_dir=None):
    raw = Path(run_dir).expanduser().resolve()
    target = Path(analysis_dir or raw / "tdfg_analysis").expanduser().resolve()
    if not raw.is_dir():
        raise FileNotFoundError(raw)
    # Only a generated child (or an independent directory) can be replaced.
    if target == raw or target in raw.parents or target in (raw / "trace", raw / "record", raw / "log"):
        raise ValueError("Analysis output must not replace the raw run or its input directories")
    if any(parent in target.parents for parent in (raw / "trace", raw / "record", raw / "log")):
        raise ValueError("Analysis output must stay outside raw input subdirectories")
    run_id, sources = inspect_trace(raw)
    if target.exists() and any(target.iterdir()):
        marker = target / "preparation.json"
        if not marker.is_file():
            raise ValueError(f"Refusing to replace a non-generated directory: {target}")
        previous = json.loads(marker.read_text(encoding="utf-8"))
        if previous.get("raw_run_dir") != str(raw) or previous.get("run_id") != run_id:
            raise ValueError("Analysis directory belongs to a different raw run")
    target.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".tdfg-prepare-", dir=target.parent) as temporary:
        stage = Path(temporary) / "prepared"
        stage.mkdir()
        for source in sources:
            destination = stage / "inputs" / source["relative_path"]
            destination.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source["path"], destination)
        record_audit = prepare_record_inputs(raw, stage, run_id)
        manifest = {"run_id": run_id, "application_clock_domain": "CLOCK_MONOTONIC_RAW",
                    "application_clock_evidence": "e2e_trace_v3 adapter contract: MonoNowNs uses CLOCK_MONOTONIC_RAW; capture-time binary equivalence is not independently proven",
                    "raw_run_dir": str(raw), "preparation_schema": "runtime-tdfg-preparation-v1"}
        original_manifest = raw / "run_manifest.json"
        if original_manifest.is_file():
            original = json.loads(original_manifest.read_text(encoding="utf-8-sig"))
            if original.get("run_id") != run_id or original.get("application_clock_domain", "CLOCK_MONOTONIC_RAW") != "CLOCK_MONOTONIC_RAW":
                raise ValueError("Raw run manifest conflicts with trace identity or clock domain")
            manifest = {**original, **manifest}
            sources.append({"path": str(original_manifest), "relative_path": "run_manifest.json", "sha256": digest(original_manifest)})
        alignment_path = raw / "clock_alignment.json"
        if alignment_path.is_file():
            alignment = json.loads(alignment_path.read_text(encoding="utf-8-sig"))
            if alignment.get("run_id") != run_id or alignment.get("source_clock", "CLOCK_MONOTONIC_RAW") != "CLOCK_MONOTONIC_RAW":
                raise ValueError("Raw clock_alignment conflicts with trace identity or RAW clock domain")
            shutil.copy2(alignment_path, stage / alignment_path.name)
            sources.append({"path": str(alignment_path), "relative_path": alignment_path.name, "sha256": digest(alignment_path)})
        write_json(stage / "run_manifest.json", manifest)
        # Prefer real snapshots; a separate adapter may derive current-run anchor
        # observations, with their own provenance and validation, when absent.
        snapshots = raw / "clock_snapshots.csv"
        if snapshots.is_file():
            with snapshots.open(encoding="utf-8-sig", newline="") as handle:
                rows = list(csv.DictReader(handle))
            if not rows or any(row.get("run_id") != run_id for row in rows):
                raise ValueError("Clock snapshots are empty or belong to another run")
            shutil.copy2(snapshots, stage / snapshots.name)
            sources.append({"path": str(snapshots), "relative_path": snapshots.name, "sha256": digest(snapshots)})
        else:
            from prepare_source_clock import prepare_anchor_clock
            prepare_anchor_clock(raw, stage, run_id)
        report = {"schema_version": "runtime-tdfg-preparation-v1", "status": "complete",
                  "run_id": run_id, "raw_run_dir": str(raw), "analysis_dir": str(target),
                  "generated_at": datetime.now(timezone.utc).isoformat(),
                  "trace_sources": sources, "record": record_audit,
                  "originals_modified": False}
        write_json(stage / "preparation.json", report)
        # Stage first so a failed extraction never leaves a half-prepared cache.
        # The only recursive cleanup is inside this owned temporary directory.
        backup = target.parent / (".tdfg-backup-" + uuid.uuid4().hex)
        had_previous = target.exists()
        if had_previous:
            target.rename(backup)
        try:
            stage.rename(target)
        except OSError:
            # A backup lives outside TemporaryDirectory so even a failed
            # rollback cannot cause automatic deletion of the previous cache.
            if had_previous:
                backup.rename(target)
            raise
        if had_previous:
            shutil.rmtree(backup)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", type=Path, default=Path.cwd())
    parser.add_argument("--analysis-dir", type=Path)
    args = parser.parse_args()
    report = prepare_run(args.run_dir, args.analysis_dir)
    print(json.dumps({k: report[k] for k in ("status", "run_id", "analysis_dir")}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
