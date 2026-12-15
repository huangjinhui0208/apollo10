"""Freeze an existing verified offline viewer without its source-run dataset.

This is a developer packaging step. The resulting template retains the original
compiled runtime, authored viewer and CSS; only dataset and host metadata change.
"""
from __future__ import annotations

import argparse
import base64
import hashlib
import json
from pathlib import Path
import re


HERE = Path(__file__).resolve().parent
SNAPSHOT_MARKER = "__RUNTIME_TDFG_REVIEWED_SNAPSHOT__"
TITLE_MARKER = "__RUNTIME_TDFG_TITLE__"
SHA_MARKER = "__RUNTIME_TDFG_SNAPSHOT_SHA256__"
SNAPSHOT_BLOCK = re.compile(
    r'<script type="application/json" (?:id="data-app-reviewed-snapshot"|data-app-snapshot-chunk)>(.*?)</script>',
    re.DOTALL,
)


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def attribute(attributes, name):
    match = re.search(r"\b" + re.escape(name) + r"\s*=\s*(['\"])(.*?)\1", attributes, re.DOTALL | re.IGNORECASE)
    return match.group(2) if match else None


def asset_fingerprints(html):
    """Hash actual script bytes and style text, excluding embedded JSON data."""
    assets, counts = [], {"script": 0, "style": 0}
    for match in re.finditer(r"<(script|style)\b([^>]*)>(.*?)</\1>", html, re.DOTALL | re.IGNORECASE):
        kind, attributes, body = match.groups()
        kind = kind.lower()
        if kind == "script" and attribute(attributes, "type") == "application/json":
            continue
        source = attribute(attributes, "src") if kind == "script" else None
        if source is not None:
            if not source.startswith("data:text/javascript;charset=utf-8;base64,"):
                raise ValueError("Viewer script is not an embedded JavaScript bundle")
            data = base64.b64decode(source.partition(",")[2], validate=True)
            encoding = "decoded-base64"
        else:
            data, encoding = body.encode("utf-8"), "utf8"
        assets.append({"kind": kind, "index": counts[kind], "sha256": sha256(data), "encoding": encoding})
        counts[kind] += 1
    if not counts["script"] or not counts["style"]:
        raise ValueError("The export must contain compiled scripts and CSS")
    return assets


def check_local_dependencies(html):
    for match in re.finditer(r"<(script|link)\b([^>]*)>", html, re.IGNORECASE):
        kind, attributes = match.groups()
        source = attribute(attributes, "src" if kind.lower() == "script" else "href")
        if source is not None and not source.startswith("data:"):
            raise ValueError("External script or link dependency in export: " + source)
    for style in re.findall(r"<style\b[^>]*>(.*?)</style>", html, re.DOTALL | re.IGNORECASE):
        if re.search(r"@import\b", style, re.IGNORECASE):
            raise ValueError("CSS import is not allowed in the offline template")
        for url in re.findall(r"url\((.*?)\)", style, re.DOTALL | re.IGNORECASE):
            if not url.strip(" \t\r\n\"'").startswith("data:"):
                raise ValueError("External CSS resource in export")


def freeze(html_path, output_dir=HERE, app_dir=None):
    html_path, output_dir = Path(html_path).resolve(), Path(output_dir).resolve()
    app_dir = Path(app_dir).resolve() if app_dir else html_path.parent / "app"
    authored_root = HERE / "dashboard_content"
    authored_files = []
    for source in sorted(path for path in authored_root.rglob("*") if path.is_file()):
        relative = source.relative_to(authored_root)
        reviewed = app_dir / "src/content" / relative
        source_bytes = source.read_bytes()
        if not reviewed.is_file() or reviewed.read_bytes() != source_bytes:
            raise ValueError("Compiled export has different authored content: " + str(relative))
        authored_files.append({"path": relative.as_posix(), "sha256": sha256(source_bytes)})
    if not authored_files:
        raise ValueError("No authored dashboard content found")

    original_bytes = html_path.read_bytes()
    original = original_bytes.decode("utf-8")
    if any(marker in original for marker in (SNAPSHOT_MARKER, TITLE_MARKER, SHA_MARKER)):
        raise ValueError("The source export already contains template markers")
    blocks = list(SNAPSHOT_BLOCK.finditer(original))
    if not blocks or 'id="data-app-reviewed-snapshot"' not in blocks[0].group(0):
        raise ValueError("The source export has no reviewed snapshot")
    if any(original[first.end():second.start()].strip() for first, second in zip(blocks, blocks[1:])):
        raise ValueError("Snapshot continuation blocks must form a contiguous dataset")
    snapshot = json.loads("".join(block.group(1) for block in blocks))
    reviewed_path = app_dir / "src/data.json"
    if not reviewed_path.is_file() or snapshot != json.loads(reviewed_path.read_bytes()):
        raise ValueError("Offline data differs from the reviewed app snapshot")
    metadata_rows = snapshot.get("queries", {}).get("runtime_metadata", {}).get("rows", [])
    run_id = json.loads(metadata_rows[0]["payload"]).get("run", {}).get("run_id") if metadata_rows else None
    del snapshot

    template = original[:blocks[0].start()] + SNAPSHOT_MARKER + original[blocks[-1].end():]
    template, title_count = re.subn(r"(?<=<title>).*?(?=</title>)", TITLE_MARKER, template, flags=re.DOTALL)
    template, sha_count = re.subn(
        r'(<meta name="data-app-snapshot-sha256" content=")[^"]*(">)',
        lambda match: match.group(1) + SHA_MARKER + match.group(2), template,
    )
    thread_ids = re.findall(r'<meta name="data-app-local-thread" content="([^"]*)">', template)
    template = re.sub(r'[ \t]*<meta name="data-app-local-thread" content="[^"]*">[ \t]*(?:\r?\n)?', "", template)
    if title_count != 1 or sha_count != 1:
        raise ValueError("The export must contain one title and one snapshot SHA meta")
    if run_id and run_id in template or any(thread_id and thread_id in template for thread_id in thread_ids):
        raise ValueError("Source-run or local-thread identity remains outside the removed snapshot")
    if SNAPSHOT_BLOCK.search(template):
        raise ValueError("Source snapshot data remains in the template")
    if any(template.count(marker) != 1 for marker in (SNAPSHOT_MARKER, TITLE_MARKER, SHA_MARKER)):
        raise ValueError("Template markers must each occur once")
    check_local_dependencies(template)
    assets = asset_fingerprints(original)
    if assets != asset_fingerprints(template):
        raise ValueError("Freezing changed compiled script or CSS bytes")

    template_bytes = template.encode("utf-8")
    manifest = {"format_version": 1, "template_file": "dashboard_template.html",
                "template_sha256": sha256(template_bytes), "authored_files": authored_files,
                "assets": assets, "source_export_sha256": sha256(original_bytes),
                "snapshot_blocks_removed": len(blocks),
                "source_snapshot_equal_to_reviewed_app": True,
                "compiled_assets_unchanged": True, "local_thread_removed": True,
                "scope": "Compiled native viewer only; no source-run rows are bundled in the template"}
    output_dir.mkdir(parents=True, exist_ok=True)
    (output_dir / manifest["template_file"]).write_bytes(template_bytes)
    (output_dir / "dashboard_template_manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--html", type=Path, required=True, help="Existing verified native offline export")
    parser.add_argument("--app-dir", type=Path, help="Corresponding reviewed app; default: <html parent>/app")
    parser.add_argument("--output-dir", type=Path, default=HERE)
    args = parser.parse_args()
    manifest = freeze(args.html, args.output_dir, args.app_dir)
    print(json.dumps({"template": str(args.output_dir / manifest["template_file"]),
                      "template_sha256": manifest["template_sha256"], "assets": manifest["assets"],
                      "snapshot_blocks_removed": manifest["snapshot_blocks_removed"]}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
