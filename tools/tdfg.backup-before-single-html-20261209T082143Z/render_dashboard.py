"""Export the packaged offline TDFG viewer using Python's standard library.

Explicit Node/plugin overrides select the development-time native build path.
"""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import shutil
import subprocess
import uuid


HERE = Path(__file__).resolve().parent


def find_data_plugin(explicit: str | Path | None = None) -> Path:
    if explicit or os.environ.get("CODEX_DATA_PLUGIN_ROOT"):
        root = Path(explicit or os.environ["CODEX_DATA_PLUGIN_ROOT"]).expanduser().resolve()
        if not (root / "scripts/data-app.mjs").is_file():
            raise FileNotFoundError(f"Data plugin build script not found in {root}")
        return root
    codex_dir = Path(os.environ.get("CODEX_HOME", Path.home() / ".codex"))
    candidates = list((codex_dir / "plugins/cache").glob("*/data-analytics/*/scripts/data-app.mjs"))
    if not candidates:
        raise FileNotFoundError("Data plugin unavailable. Use --data-only, or supply --data-plugin-root.")
    return max(candidates, key=lambda p: p.stat().st_mtime).parent.parent


def find_node(explicit: str | Path | None = None) -> Path:
    if explicit:
        node = Path(explicit).expanduser().resolve()
        if not node.is_file():
            raise FileNotFoundError(node)
        return node
    bundled = Path.home() / ".cache/codex-runtimes/codex-primary-runtime/dependencies/node/bin"
    for name in ("node.exe", "node"):
        if (bundled / name).is_file():
            return bundled / name
    found = shutil.which("node")
    if found:
        return Path(found).resolve()
    raise FileNotFoundError("Node unavailable. Supply --node or use --data-only.")


def make_snapshot(payload: dict, *, app_id: str | None = None, build_status: str = "complete") -> dict:
    """Keep the complete source-frame grain and nulls in the source inspector."""
    run_id = payload.get("run", {}).get("run_id", "unknown-run")
    source = {
        "label": f"Apollo application trace + decoded Record headers · {run_id}",
        "files": [row.get("relative_path") or row["path"] for row in payload.get("audit", {}).get("sources", [])],
        "filters": ["All observed main-LiDAR input messages; unmatched and unconsumed inputs retained."],
        "evidenceFlow": [
            {"title": "Source identity", "detail": "Match run, exact channel, source trace, timestamp and message identity; never nearest-time matching."},
            {"title": "Time", "detail": "Original nanoseconds remain decimal strings. Source header is mapped into application CLOCK_MONOTONIC_RAW using this run's clock snapshots. The source endpoint definition, timeline origin, synchronization evidence and validation are retained in reviewed metadata."},
            {"title": "Reproduce", "detail": "python build_runtime_tdfg_dashboard.py --analysis-dir <analysis-dir> --output-dir <output-dir>. See generated audit and CSV tables for coverage and row-level endpoint provenance."},
        ],
        "metricDefinitions": [
            {"label": "Ingress → Control首次获取", "definition": "First exact-matched Control local_view-ready timestamp minus the source frame's first Perception input timestamp; a host-side ingress proxy, not physical sensor end-to-end response."},
            {"label": "Sensor → Control", "definition": payload.get("definitions", {}).get("physical_e2e_ms", "Source time to first matched Control selection; NA when either endpoint is unavailable.")},
            {"label": "Control复用", "definition": "Count exact-matched Control selections per Planning message, then count selections beyond its first use. Verified solver uses are counted separately."},
            {"label": "Deadline miss", "definition": "Completion strictly after a configured deadline. Equality meets the deadline. Prediction uses the immediate next actual output in the complete Fusion stream; unconfigured nodes have NA."},
            {"label": "Percentiles", "definition": "Linear interpolation of valid frame-level first-use response values only; unconsumed and unavailable frames remain in the source ledger and are excluded from the metric denominator."},
        ],
    }
    business = payload.get("record_business", {})
    lane_map = payload.get("lane_map", {})
    business_source = {
        **source,
        "label": f"Decoded Record business payload + exact application lineage · {run_id}",
        "files": [row.get("relative_path") or row["path"] for row in business.get("audit", {}).get("sources", [])],
        "metricDefinitions": [
            {"label": "Control curve time", "definition": "Actual application proc_ready trajectory-selection time relative to the same source origin as TDFG; not Record reception or header time."},
            {"label": "Business association", "definition": "Exact run/channel/sequence/LiDAR identity joins. Unmatched outputs retain unavailable business values and break curves."},
            {"label": "Trajectory time", "definition": "Planning and Prediction relative trajectory seconds. Negative Planning times are a historical stitched prefix, not future targets."},
            {"label": "Control speed", "definition": "Longitudinal debug speed reference and current speed. Command speed_target and target-point v/a fields are not used because they are zero in this run."},
            {"label": "Trajectory identity", "definition": "Application proc_ready selection and Control debug input-trajectory header are checked separately. When different, command values still belong to the exact output callback; the target marker is not overlaid on the selected new Planning path."},
        ],
    }
    return {
        "id": app_id or f"runtime-tdfg-{uuid.uuid4().hex}",
        "surface": "dashboard", "title": f"Apollo 逐帧时序 · {run_id}",
        "generatedAt": datetime.now(timezone.utc).isoformat(), "status": "observed",
        "buildStatus": build_status, "filters": [],
        "exportPreferences": {"selected": None, "destinations": []},
        "queries": {
            "runtime_frames": {"rows": payload.get("frames", []), "source": source},
            "runtime_metadata": {
                "rows": [{"payload": json.dumps({**{k: v for k, v in payload.items() if k not in ("frames", "record_business", "lane_map")}, "record_business_audit": business.get("audit", {}), "lane_map_audit": lane_map.get("audit", {})}, ensure_ascii=False, separators=(",", ":"), allow_nan=False)}],
                "payloadColumns": ["payload"], "source": source,
            },
            "runtime_record_business": {
                "rows": [{"frame_id": frame_id, **row} for frame_id, row in business.get("frames", {}).items()],
                "source": business_source,
            },
            "runtime_lane_map": {
                "rows": lane_map.get("lanes", []),
                "source": {"label": "Apollo HD map lane geometry", "files": [value for value in [lane_map.get("audit", {}).get("geometry_source", {}).get("relative_path")] if value],
                    "metricDefinitions": [
                        {"label": "Lane geometry", "definition": "Original Apollo HD map central_curve and left/right boundary Curve segments, in world/map metres. No lane boundaries inferred from Planning trajectories."},
                        {"label": "Planning lane IDs", "definition": "Planning lane_id names segments along the current reference line; target_lane_id names segments along the target reference line. Multiple IDs may be consecutive road or junction segments, not simultaneous driving lanes."},
                    ], "evidenceFlow": [{"title": "Map provenance", "detail": json.dumps(lane_map.get("source", {}), ensure_ascii=False, allow_nan=False)}]},
            },
        },
    }


def _run(node: Path, script: Path, *args: str) -> str:
    command = [str(node), str(script), *map(str, args)]
    result = subprocess.run(command, cwd=script.parent.parent, capture_output=True, text=True, encoding="utf-8")
    if result.returncode:
        raise RuntimeError(f"HTML build failed ({result.returncode}):\n{result.stdout}\n{result.stderr}")
    return result.stdout


def check_renderer_available(*, node=None, data_plugin_root=None):
    if node or data_plugin_root:
        return {"mode": "native_build", "plugin": find_data_plugin(data_plugin_root), "node": find_node(node)}
    from portable_html import validate_template
    validate_template()
    return {"mode": "bundled_html"}


def render(payload: dict, output_dir: str | Path, *, node: str | Path | None = None,
           data_plugin_root: str | Path | None = None, build_status: str = "complete") -> dict:
    output = Path(output_dir).resolve()
    output.mkdir(parents=True, exist_ok=True)
    renderer = check_renderer_available(node=node, data_plugin_root=data_plugin_root)
    if renderer["mode"] == "bundled_html":
        from portable_html import write_portable_html
        previous_path = output / "html_build.json"
        previous = json.loads(previous_path.read_text(encoding="utf-8")) if previous_path.is_file() else {}
        snapshot = make_snapshot(payload, app_id=previous.get("app_id"), build_status=build_status)
        result = write_portable_html(snapshot, output)
        (output / "html_build.json").write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
        (output / "html_build.log").write_text("Exported the bundled native offline viewer with current reviewed data; no Node or Data plugin required.\n", encoding="utf-8")
        return result
    plugin, node_path = renderer["plugin"], renderer["node"]
    app = output / "app"
    snapshot_path = output / "reviewed_snapshot.json"
    existing = app / "src/data.json"
    old_snapshot = json.loads(existing.read_text(encoding="utf-8")) if existing.is_file() else {}
    snapshot = make_snapshot(payload, app_id=old_snapshot.get("id"), build_status=build_status)
    snapshot_path.write_text(json.dumps(snapshot, ensure_ascii=False, separators=(",", ":")), encoding="utf-8")
    if not app.exists():
        _run(node_path, plugin / "scripts/prepare-data-app.mjs", "--surface", "dashboard",
             "--output", str(app), "--snapshot", str(snapshot_path))
    if not existing.is_file():
        raise FileNotFoundError(f"Existing app is not a Data app: {app}")
    # Stable app identity and the shared runtime remain untouched on refresh.
    prepared_id = json.loads(existing.read_text(encoding="utf-8")).get("id")
    if not old_snapshot.get("id") and prepared_id:
        snapshot["id"] = prepared_id
    existing.write_text(json.dumps(snapshot, ensure_ascii=False, separators=(",", ":")), encoding="utf-8")
    content = HERE / "dashboard_content"
    if not (content / "dashboard/DashboardContent.jsx").is_file():
        raise FileNotFoundError(f"Dashboard authored content is missing: {content}")
    shutil.copytree(content, app / "src/content", dirs_exist_ok=True)
    log = _run(node_path, plugin / "scripts/data-app.mjs", "build", "--project-dir", str(app), "--separate-data")
    offline = app / ".data-app-offline/exports/runtime_tdfg_dashboard.html"
    log += _run(node_path, plugin / "scripts/data-app.mjs", "export-offline", "--project-dir", str(app), "--output", str(offline))
    html = output / "dashboard.html"
    shutil.copyfile(offline, html)
    result = {"app_dir": str(app), "preview_dir": str(app / "dist"), "html": str(html),
              "snapshot": str(existing), "node": str(node_path), "data_plugin_root": str(plugin)}
    (output / "html_build.json").write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    (output / "html_build.log").write_text(log, encoding="utf-8")
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--payload", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--node")
    parser.add_argument("--data-plugin-root")
    args = parser.parse_args()
    payload = json.loads(args.payload.read_text(encoding="utf-8"))
    print(json.dumps(render(payload, args.output_dir, node=args.node, data_plugin_root=args.data_plugin_root), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
