"""Prepare a raw simulation run, then call build_runtime_tdfg_dashboard.py."""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import subprocess
import sys

from prepare_runtime_tdfg_run import prepare_run, write_json


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", "--run-dir", dest="run_dir", metavar="DATA_DIR", type=Path, default=Path.cwd(), help="Data directory containing trace/, record/, log/; default: current directory")
    parser.add_argument("--analysis-dir", type=Path, help="Prepared cache; default: <data>/tdfg_analysis")
    parser.add_argument("--out", "--output-dir", dest="output_dir", metavar="OUT_DIR", type=Path, help="Output directory; default: <data>/runtime_tdfg_dashboard")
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
    analysis = (args.analysis_dir or raw / "tdfg_analysis").expanduser().resolve()
    output = (args.output_dir or raw / "runtime_tdfg_dashboard").expanduser().resolve()
    if output == analysis or output in analysis.parents or analysis in output.parents:
        parser.error("Analysis and dashboard directories must be separate")
    if output == raw or output in raw.parents or any(output == raw / name or raw / name in output.parents for name in ("trace", "record", "log")):
        parser.error("Dashboard output must stay outside raw input directories")
    if args.prepare_only:
        print(f"[1/1] Preparing {raw}", flush=True)
        prepare_run(raw, analysis)
        print(f"Prepared inputs: {analysis}", flush=True)
        return
    if output.exists() and any(output.iterdir()):
        marker = output / "pipeline_status.json"
        if not marker.is_file() or json.loads(marker.read_text(encoding="utf-8")).get("raw_run_dir") != str(raw):
            parser.error("Output directory is nonempty and is not owned by this run's TDFG pipeline")
    output.mkdir(parents=True, exist_ok=True)
    status = {"run_id": None, "raw_run_dir": str(raw), "analysis_dir": str(analysis),
              "output_dir": str(output), "started_at": datetime.now(timezone.utc).isoformat(),
              "status": "preparing", "html": None}
    write_json(output / "pipeline_status.json", status)
    command = [sys.executable, "-X", "utf8", str(Path(__file__).with_name("build_runtime_tdfg_dashboard.py")),
               "--analysis-dir", str(analysis), "--output-dir", str(output)]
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
        write_json(output / "pipeline_status.json", status)
        print("[2/2] Running build_runtime_tdfg_dashboard.py", flush=True)
        subprocess.run(command, check=True)
    except Exception as error:
        status.update(status="failed", error=str(error))
        write_json(output / "pipeline_status.json", status)
        raise
    status.update(status="complete", finished_at=datetime.now(timezone.utc).isoformat(),
                  html=str(output / "dashboard.html") if not args.data_only else None)
    write_json(output / "pipeline_status.json", status)
    print(f"Generated: {status['html'] or output / 'dashboard_data.json'}", flush=True)


if __name__ == "__main__":
    main()
