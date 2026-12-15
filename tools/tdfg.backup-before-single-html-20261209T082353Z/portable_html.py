"""Fill the verified offline viewer with current data using Python only.

The packaged viewer retains the native export's JavaScript and CSS unchanged.
Only its title, snapshot provenance and reviewed JSON blocks are substituted.
"""
from __future__ import annotations

import hashlib
import html
import json
from pathlib import Path
import tempfile
import os


HERE = Path(__file__).resolve().parent
SNAPSHOT_MARKER = "__RUNTIME_TDFG_REVIEWED_SNAPSHOT__"
TITLE_MARKER = "__RUNTIME_TDFG_TITLE__"
SHA_MARKER = "__RUNTIME_TDFG_SNAPSHOT_SHA256__"
CHUNK_SIZE = 65536


def validate_template(directory=None):
    root = Path(directory or HERE)
    manifest_path = root / "dashboard_template_manifest.json"
    if not manifest_path.is_file():
        raise FileNotFoundError("Offline viewer missing: copy the complete tools/tdfg folder, including dashboard_template.html and its manifest.")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    if manifest.get("format_version") != 1 or manifest.get("template_file") != "dashboard_template.html":
        raise ValueError("Unsupported offline viewer manifest")
    template_path = root / manifest["template_file"]
    if not template_path.is_file():
        raise FileNotFoundError("Offline viewer missing: " + str(template_path))
    template_bytes = template_path.read_bytes()
    if hashlib.sha256(template_bytes).hexdigest() != manifest["template_sha256"]:
        raise ValueError("Offline viewer checksum mismatch; update the complete tools/tdfg bundle")
    expected = {item["path"]: item["sha256"] for item in manifest["authored_files"]}
    content = root / "dashboard_content"
    actual = {path.relative_to(content).as_posix(): hashlib.sha256(path.read_bytes()).hexdigest()
              for path in content.rglob("*") if path.is_file()}
    if not expected or actual != expected:
        raise ValueError("Offline viewer is out of date with dashboard_content; rebuild and freeze the viewer on the development machine, then copy the complete bundle")
    template = template_bytes.decode("utf-8")
    for marker in (SNAPSHOT_MARKER, TITLE_MARKER, SHA_MARKER):
        if template.count(marker) != 1:
            raise ValueError("Invalid offline viewer placeholder: " + marker)
    return template, manifest


def write_portable_html(snapshot, output_dir, *, template_directory=None):
    """Use the native viewer's chunked JSON path, with no external assets."""
    template, manifest = validate_template(template_directory)
    output = Path(output_dir)
    output.mkdir(parents=True, exist_ok=True)
    encoder = json.JSONEncoder(ensure_ascii=False, separators=(",", ":"), allow_nan=False)
    # Write once to disk while hashing the original compact JSON. HTML escaping
    # happens afterward, matching native export's snapshot provenance semantics.
    snapshot_path = output / "reviewed_snapshot.json"
    snapshot_hash = hashlib.sha256()
    with snapshot_path.open("w", encoding="utf-8", newline="") as handle:
        tokens, length = [], 0
        for token in encoder.iterencode(snapshot):
            tokens.append(token)
            length += len(token)
            if length >= CHUNK_SIZE:
                block = "".join(tokens)
                handle.write(block)
                snapshot_hash.update(block.encode("utf-8"))
                tokens, length = [], 0
        if tokens:
            block = "".join(tokens)
            handle.write(block)
            snapshot_hash.update(block.encode("utf-8"))
    snapshot_digest = snapshot_hash.hexdigest()
    prefix, suffix = template.split(SNAPSHOT_MARKER)
    def fill_shell(section):
        return section.replace(SHA_MARKER, snapshot_digest).replace(
            TITLE_MARKER, html.escape(str(snapshot.get("title", "Runtime TDFG")), quote=True))
    prefix, suffix = fill_shell(prefix), fill_shell(suffix)
    html_path = output / "dashboard.html"
    temporary = None
    chunks = 0
    try:
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", newline="", suffix=".html.tmp", dir=str(output), delete=False) as target:
            temporary = Path(target.name)
            target.write(prefix)
            pending = ""

            def write_chunk(text):
                nonlocal chunks
                attr = 'id="data-app-reviewed-snapshot"' if chunks == 0 else 'data-app-snapshot-chunk'
                target.write('<script type="application/json" ' + attr + '>' + text + '</script>\n')
                chunks += 1

            with snapshot_path.open(encoding="utf-8", newline="") as source:
                while True:
                    text = source.read(CHUNK_SIZE)
                    if not text:
                        break
                    # Application/json is still parsed by the HTML parser;
                    # escaped angle brackets cannot terminate a script element.
                    text = (text.replace("&", "\\u0026").replace("<", "\\u003c")
                            .replace(">", "\\u003e").replace("\u2028", "\\u2028").replace("\u2029", "\\u2029"))
                    pending += text
                    while len(pending) >= CHUNK_SIZE:
                        write_chunk(pending[:CHUNK_SIZE])
                        pending = pending[CHUNK_SIZE:]
            if pending:
                write_chunk(pending)
            target.write(suffix)
        os.replace(str(temporary), str(html_path))
        temporary = None
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()
    return {"mode": "bundled_html", "html": str(html_path.resolve()),
            "snapshot": str(snapshot_path.resolve()), "app_id": snapshot["id"],
            "template_sha256": manifest["template_sha256"], "snapshot_sha256": snapshot_digest,
            "snapshot_chunks": chunks, "node": None, "data_plugin_root": None,
            "app_dir": None, "preview_dir": None}
