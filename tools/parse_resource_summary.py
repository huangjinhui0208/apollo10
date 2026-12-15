#!/usr/bin/env python3
"""Parse perf resource collection runs into summary CSVs and Markdown."""

from __future__ import annotations

import argparse
import re
import statistics
from datetime import datetime
from pathlib import Path

import pandas as pd

RESOURCE_SUMMARY_COLS = [
    "run_id",
    "trace_run_id",
    "pid",
    "cpu_avg",
    "cpu_max",
    "mem_avg",
    "mem_max",
    "read_kb_avg",
    "write_kb_avg",
    "sample_count",
    "resource_dir",
]

THREAD_SUMMARY_COLS = [
    "run_id",
    "tid",
    "thread_name",
    "cpu_avg",
    "cpu_max",
    "voluntary_ctxsw_avg",
    "nonvoluntary_ctxsw_avg",
    "sample_count",
]

TEGRA_SUMMARY_COLS = [
    "run_id",
    "gpu_util_avg",
    "gpu_util_max",
    "emc_util_avg",
    "emc_util_max",
    "ram_used_avg",
    "ram_used_max",
    "temp_max",
    "sample_count",
]


def _safe_mean(values: list[float]) -> float | str:
    if not values:
        return "NA"
    return round(float(statistics.mean(values)), 3)


def _safe_max(values: list[float]) -> float | str:
    if not values:
        return "NA"
    return round(float(max(values)), 3)


def _read_meta_pid(run_dir: Path) -> str:
    return _read_meta_field(run_dir, "pid") or "NA"


def _read_meta_field(run_dir: Path, key: str) -> str:
    meta = run_dir / "meta.txt"
    if meta.is_file():
        for line in meta.read_text(encoding="utf-8", errors="replace").splitlines():
            if line.startswith(f"{key}="):
                return line.split("=", 1)[1].strip()
    if key == "pid":
        tp = run_dir / "target_pid.txt"
        if tp.is_file():
            return tp.read_text(encoding="utf-8", errors="replace").strip()
    if key == "marker_run_id" or key == "trace_run_id":
        tr = run_dir / "trace_run_id.txt"
        if tr.is_file():
            return tr.read_text(encoding="utf-8", errors="replace").strip()
    return ""


def parse_pidstat_process(path: Path) -> dict:
    if not path.is_file():
        return {"sample_count": 0}

    cpu: list[float] = []
    mem: list[float] = []
    read_kb: list[float] = []
    write_kb: list[float] = []

    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = line.strip()
        if not line or line.startswith("#") or line.startswith("Linux"):
            continue
        if line.startswith("Average:"):
            continue
        parts = line.split()
        # # Time UID PID %usr %system %guest %wait %CPU CPU minflt/s majflt/s VSZ RSS %MEM kB_rd/s kB_wr/s ...
        if len(parts) < 18:
            continue
        try:
            cpu.append(float(parts[7]))
            mem.append(float(parts[13]))  # %MEM
            read_kb.append(float(parts[14]))
            write_kb.append(float(parts[15]))
        except (ValueError, IndexError):
            continue

    return {
        "cpu_avg": _safe_mean(cpu),
        "cpu_max": _safe_max(cpu),
        "mem_avg": _safe_mean(mem),
        "mem_max": _safe_max(mem),
        "read_kb_avg": _safe_mean(read_kb),
        "write_kb_avg": _safe_mean(write_kb),
        "sample_count": len(cpu),
    }


def parse_pidstat_threads(path: Path) -> pd.DataFrame:
    rows: list[dict] = []
    if not path.is_file():
        return pd.DataFrame(columns=THREAD_SUMMARY_COLS)

    buckets: dict[tuple[str, str], dict] = {}

    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = line.strip()
        if not line or line.startswith("#") or line.startswith("Linux"):
            continue
        if line.startswith("Average:"):
            continue
        parts = line.split()
        # # Time UID TGID TID %usr %system %guest %wait %CPU CPU cswch/s nvcswch/s Command...
        if len(parts) < 12:
            continue
        tid = parts[3] if parts[3] != "-" else (parts[2] if parts[2] != "-" else "")
        if tid == "-" or not str(tid).isdigit():
            continue
        try:
            cpu = float(parts[8])
            vcsw = float(parts[10])
            nvcsw = float(parts[11])
        except (ValueError, IndexError):
            continue
        cmd = " ".join(parts[12:]) if len(parts) > 12 else ""
        key = (tid, cmd)
        if key not in buckets:
            buckets[key] = {"cpu": [], "vcsw": [], "nvcsw": []}
        buckets[key]["cpu"].append(cpu)
        buckets[key]["vcsw"].append(vcsw)
        buckets[key]["nvcsw"].append(nvcsw)

    for (tid, cmd), vals in buckets.items():
        rows.append(
            {
                "tid": tid,
                "thread_name": cmd,
                "cpu_avg": _safe_mean(vals["cpu"]),
                "cpu_max": _safe_max(vals["cpu"]),
                "voluntary_ctxsw_avg": _safe_mean(vals["vcsw"]),
                "nonvoluntary_ctxsw_avg": _safe_mean(vals["nvcsw"]),
                "sample_count": len(vals["cpu"]),
            }
        )

    return pd.DataFrame(rows)


def _parse_tegra_line(line: str) -> dict | None:
    line = line.strip()
    if not line or line.startswith("#"):
        return None

    ram_m = re.search(r"RAM\s+(\d+)/\d+MB", line)
    emc_m = re.search(r"EMC_FREQ\s+(\d+)%", line)
    gr3d_m = re.search(r"GR3D_FREQ\s+(\d+)%", line)
    temps = [float(x) for x in re.findall(r"@(-?\d+(?:\.\d+)?)C", line)]

    if not ram_m and not emc_m and not gr3d_m:
        return None

    return {
        "gpu_util": float(gr3d_m.group(1)) if gr3d_m else float("nan"),
        "emc_util": float(emc_m.group(1)) if emc_m else float("nan"),
        "ram_used_mb": float(ram_m.group(1)) if ram_m else float("nan"),
        "temp_max": max(temps) if temps else float("nan"),
    }


def parse_tegrastats(path: Path) -> dict:
    if not path.is_file():
        return {"sample_count": 0}

    gpu: list[float] = []
    emc: list[float] = []
    ram: list[float] = []
    temps: list[float] = []

    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        rec = _parse_tegra_line(line)
        if not rec:
            continue
        if pd.notna(rec["gpu_util"]):
            gpu.append(rec["gpu_util"])
        if pd.notna(rec["emc_util"]):
            emc.append(rec["emc_util"])
        if pd.notna(rec["ram_used_mb"]):
            ram.append(rec["ram_used_mb"])
        if pd.notna(rec["temp_max"]):
            temps.append(rec["temp_max"])

    n = max(len(gpu), len(emc), len(ram), len(temps), 0)
    return {
        "gpu_util_avg": _safe_mean(gpu),
        "gpu_util_max": _safe_max(gpu),
        "emc_util_avg": _safe_mean(emc),
        "emc_util_max": _safe_max(emc),
        "ram_used_avg": _safe_mean(ram),
        "ram_used_max": _safe_max(ram),
        "temp_max": _safe_max(temps),
        "sample_count": n,
    }


def discover_runs(resource_root: Path) -> list[Path]:
    if not resource_root.is_dir():
        return []
    runs = []
    for p in sorted(resource_root.iterdir()):
        if not p.is_dir():
            continue
        if p.name == "analysis":
            continue
        if (p / "meta.txt").is_file() or (p / "tegrastats.log").is_file():
            runs.append(p)
    return runs


def build_summaries(resource_root: Path) -> tuple[pd.DataFrame, pd.DataFrame, pd.DataFrame, list[str]]:
    notes: list[str] = []
    resource_rows: list[dict] = []
    thread_rows: list[dict] = []
    tegra_rows: list[dict] = []

    runs = discover_runs(resource_root)
    if not runs:
        notes.append(f"No resource runs found under {resource_root}")

    for run_dir in runs:
        run_id = run_dir.name
        pid = _read_meta_pid(run_dir)
        trace_run_id = (
            _read_meta_field(run_dir, "marker_run_id")
            or _read_meta_field(run_dir, "trace_run_id")
            or "NA"
        )

        proc = parse_pidstat_process(run_dir / "pidstat_process.txt")
        resource_rows.append(
            {
                "run_id": run_id,
                "trace_run_id": trace_run_id,
                "pid": pid,
                "resource_dir": str(run_dir),
                **{
                    k: proc.get(k, "NA")
                    for k in RESOURCE_SUMMARY_COLS
                    if k not in ("run_id", "trace_run_id", "pid", "resource_dir")
                },
            }
        )
        if proc.get("sample_count", 0) == 0:
            notes.append(f"{run_id}: pidstat_process.txt missing or empty (pid={pid})")

        tdf = parse_pidstat_threads(run_dir / "pidstat_threads_ctxsw.txt")
        if tdf.empty:
            notes.append(f"{run_id}: no thread samples parsed")
        else:
            for _, r in tdf.iterrows():
                thread_rows.append({"run_id": run_id, **r.to_dict()})

        tegra = parse_tegrastats(run_dir / "tegrastats.log")
        tegra_rows.append(
            {
                "run_id": run_id,
                **{k: tegra.get(k, "NA") for k in TEGRA_SUMMARY_COLS if k != "run_id"},
            }
        )
        if tegra.get("sample_count", 0) == 0:
            notes.append(f"{run_id}: tegrastats.log missing or unparsed")

    return (
        pd.DataFrame(resource_rows, columns=RESOURCE_SUMMARY_COLS),
        pd.DataFrame(thread_rows, columns=THREAD_SUMMARY_COLS),
        pd.DataFrame(tegra_rows, columns=TEGRA_SUMMARY_COLS),
        notes,
    )


def _df_to_md_table(df: pd.DataFrame, max_rows: int = 20) -> str:
    if df.empty:
        return "_empty_"
    view = df.head(max_rows)
    cols = list(view.columns)
    lines = [
        "| " + " | ".join(cols) + " |",
        "| " + " | ".join("---" for _ in cols) + " |",
    ]
    for _, row in view.iterrows():
        lines.append("| " + " | ".join(str(row[c]) for c in cols) + " |")
    if len(df) > max_rows:
        lines.append(f"\n_… {len(df) - max_rows} more rows_")
    return "\n".join(lines)


def write_markdown(
    path: Path,
    resource_df: pd.DataFrame,
    thread_df: pd.DataFrame,
    tegra_df: pd.DataFrame,
    notes: list[str],
) -> None:
    lines = [
        "# Resource Analysis Summary",
        "",
        f"Generated: {datetime.now().isoformat(timespec='seconds')}",
        "",
        f"- Runs parsed: **{len(resource_df)}**",
        f"- Thread rows: **{len(thread_df)}**",
        "",
    ]

    if not resource_df.empty:
        lines += ["## Process CPU / Memory", ""]
        lines.append(_df_to_md_table(resource_df))
        lines.append("")

    if not thread_df.empty:
        top = thread_df.sort_values("cpu_avg", ascending=False, na_position="last").head(10)
        lines += ["## Top threads by avg CPU", ""]
        lines.append(_df_to_md_table(top))
        lines.append("")

    if not tegra_df.empty:
        lines += ["## Tegrastats", ""]
        lines.append(_df_to_md_table(tegra_df))
        lines.append("")

    if notes:
        lines += ["## Notes", ""]
        for n in notes:
            lines.append(f"- {n}")
        lines.append("")

    path.write_text("\n".join(lines), encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(description="Parse perf resource collection runs")
    parser.add_argument(
        "--resource-root",
        default="/apollo/data/perf_trace/resource",
        help="Root directory containing resource run folders",
    )
    parser.add_argument(
        "--out-dir",
        default="/apollo/data/perf_trace/resource/analysis",
        help="Output directory for summary CSVs and Markdown",
    )
    args = parser.parse_args()

    resource_root = Path(args.resource_root)
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    resource_df, thread_df, tegra_df, notes = build_summaries(resource_root)

    resource_df.to_csv(out_dir / "resource_summary.csv", index=False)
    thread_df.to_csv(out_dir / "thread_summary.csv", index=False)
    tegra_df.to_csv(out_dir / "tegrastats_summary.csv", index=False)

    if not resource_df.empty and "trace_run_id" in resource_df.columns:
        map_df = resource_df[resource_df["trace_run_id"].astype(str) != "NA"][
            ["trace_run_id", "run_id", "resource_dir", "cpu_avg", "cpu_max"]
        ].copy()
        if not tegra_df.empty:
            map_df = map_df.merge(
                tegra_df[["run_id", "gpu_util_avg", "gpu_util_max"]],
                on="run_id",
                how="left",
            )
        map_df.to_csv(out_dir / "trace_resource_map.csv", index=False)

    write_markdown(out_dir / "resource_analysis_summary.md", resource_df, thread_df, tegra_df, notes)

    print(f"[parse_resource_summary] runs={len(resource_df)} -> {out_dir}")
    if notes:
        for n in notes[:5]:
            print(f"  note: {n}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
