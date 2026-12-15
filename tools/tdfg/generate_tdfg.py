"""Prepare a raw simulation run, then call build_runtime_tdfg_dashboard.py."""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import uuid

from prepare_runtime_tdfg_run import prepare_run, write_json


def output_kind(output, raw):
    """Recognize public reports and old owned exports without deleting files."""
    if not output.exists():
        return "new"
    if not output.is_dir():
        raise ValueError("Output must be a directory: " + str(output))
    children = list(output.iterdir())
    if not children:
        return "new"
    if len(children) == 1 and children[0].name == "tdfg.html" and children[0].is_file():
        return "report"
    marker = output / "pipeline_status.json"
    if marker.is_file():
        try:
            if json.loads(marker.read_text(encoding="utf-8")).get("raw_run_dir") == str(raw):
                return "legacy"
        except (ValueError, OSError):
            pass
    raise ValueError("Output contains unrelated files; choose a dedicated report directory: " + str(output))


def publish_html(source, output, raw, work):
    """Publish one file atomically; move old multi-file exports into a backup."""
    kind = output_kind(output, raw)
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".tdfg-publish-", dir=str(output.parent)) as temporary:
        stage = Path(temporary) / "report"
        stage.mkdir()
        shutil.copyfile(str(source), str(stage / "tdfg.html"))
        if kind == "report":
            os.replace(str(stage / "tdfg.html"), str(output / "tdfg.html"))
        elif kind == "new" and output.exists():
            os.replace(str(stage / "tdfg.html"), str(output / "tdfg.html"))
        else:
            backup = None
            if kind == "legacy":
                # Keep the rename on the same filesystem for custom --out.
                backups = work / "backups" if output.parent.stat().st_dev == work.stat().st_dev else output.parent / ".tdfg_backups"
                backups.mkdir(parents=True, exist_ok=True)
                backup = backups / (output.name + "-" + uuid.uuid4().hex)
                output.rename(backup)
            try:
                stage.rename(output)
            except OSError:
                if backup is not None:
                    backup.rename(output)
                raise
    return output / "tdfg.html"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", "--run-dir", dest="run_dir", metavar="DATA_DIR", type=Path, default=Path.cwd(), help="Data directory containing trace/, record/, log/; default: current directory")
    parser.add_argument("--analysis-dir", type=Path, help="Prepared cache; default: <data>/.tdfg_work/analysis")
    parser.add_argument("--out", "--output-dir", dest="output_dir", metavar="OUT_DIR", type=Path, help="Directory containing only tdfg.html; default: <data>/tdfg")
    parser.add_argument("--prepare-only", action="store_true", help="Normalize inputs only")
    parser.add_argument("--data-only", action="store_true", help="Prepare and export statistics without HTML")
    # The normal entry point keeps the established source-time chart by default.
    # Accept the old flag so previously saved commands continue to work.
    parser.add_argument("--source-is-generation-time", action="store_true", default=True, help=argparse.SUPPRESS)
    parser.add_argument("--deadline-config", type=Path)
    parser.add_argument("--node")
    parser.add_argument("--data-plugin-root")
    args = parser.parse_args()
    raw = args.run_dir.expanduser().resolve()
    if not raw.is_dir():
        parser.error("Data directory not found: " + str(raw))
    work = (raw / ".tdfg_work").resolve()
    analysis = (args.analysis_dir or work / "analysis").expanduser().resolve()
    output = (args.output_dir or raw / "tdfg").expanduser().resolve()
    build_name = "build" if output == raw / "tdfg" else "build-" + hashlib.sha256(str(output).encode("utf-8")).hexdigest()[:12]
    build = (work / build_name).resolve()
    if output == analysis or output in analysis.parents or analysis in output.parents or output == work or work in output.parents or output in work.parents:
        parser.error("Analysis and dashboard directories must be separate")
    if output == raw or output in raw.parents or any(output == raw / name or raw / name in output.parents for name in ("trace", "record", "log")):
        parser.error("Dashboard output must stay outside raw input directories")
    if work.parent != raw or build.parent != work or build == analysis or build in analysis.parents or analysis in build.parents:
        parser.error("Build and analysis caches must be separate managed directories")
    backup_roots = ((work / "backups").resolve(), (output.parent / ".tdfg_backups").resolve())
    if any(analysis == root or analysis in root.parents or root in analysis.parents for root in backup_roots):
        parser.error("Analysis cache must stay separate from report backups")
    if any(output == root or output in root.parents or root in output.parents for root in backup_roots):
        parser.error("Dashboard output must stay separate from report backups")
    if not args.prepare_only and not args.data_only:
        try:
            output_kind(output, raw)
        except ValueError as error:
            parser.error(str(error))
    workspace_marker = work / "workspace.json"
    if work.exists() and any(work.iterdir()):
        if not workspace_marker.is_file() or json.loads(workspace_marker.read_text(encoding="utf-8")).get("raw_run_dir") != str(raw):
            parser.error("Work directory is not owned by this run: " + str(work))
    work.mkdir(parents=True, exist_ok=True)
    write_json(workspace_marker, {"raw_run_dir": str(raw), "layout": "single-html-v1"})
    if args.prepare_only:
        print(f"[1/1] Preparing {raw}", flush=True)
        prepare_run(raw, analysis)
        print(f"Prepared inputs: {analysis}", flush=True)
        return
    build.mkdir(parents=True, exist_ok=True)
    status = {"run_id": None, "raw_run_dir": str(raw), "analysis_dir": str(analysis),
              "output_dir": str(output), "build_dir": str(build), "started_at": datetime.now(timezone.utc).isoformat(),
              "status": "preparing", "html": None}
    write_json(build / "pipeline_status.json", status)
    command = [sys.executable, "-X", "utf8", str(Path(__file__).with_name("build_runtime_tdfg_dashboard.py")),
               "--analysis-dir", str(analysis), "--output-dir", str(build)]
    for name in ("deadline_config", "node", "data_plugin_root"):
        if getattr(args, name):
            command.extend(["--" + name.replace("_", "-"), str(getattr(args, name))])
    for name in ("data_only", "source_is_generation_time"):
        if getattr(args, name):
            command.append("--" + name.replace("_", "-"))
    try:
        # Check dependencies before expensive data processing, after marking a
        # new attempt so a failed rerun cannot leave a misleading 'complete'.
        if not args.data_only:
            from render_dashboard import check_renderer_available
            check_renderer_available(node=args.node, data_plugin_root=args.data_plugin_root)
        print(f"[1/2] Preparing {raw}", flush=True)
        report = prepare_run(raw, analysis)
        status.update(run_id=report["run_id"], status="building")
        write_json(build / "pipeline_status.json", status)
        print("[2/2] Running build_runtime_tdfg_dashboard.py", flush=True)
        subprocess.run(command, check=True)
        if not args.data_only:
            published = publish_html(build / "dashboard.html", output, raw, work)
            status["html"] = str(published)
    except Exception as error:
        status.update(status="failed", error=str(error))
        write_json(build / "pipeline_status.json", status)
        raise
    status.update(status="complete", finished_at=datetime.now(timezone.utc).isoformat())
    write_json(build / "pipeline_status.json", status)
    print(f"Generated: {status['html'] or build / 'dashboard_data.json'}", flush=True)


if __name__ == "__main__":
    main()
