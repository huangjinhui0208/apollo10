"""Generate E2E scatters, module figures, and SOP drop-latency alignment charts."""

from __future__ import annotations

import shutil
import warnings
from pathlib import Path
from typing import Any

from trace_analyzer.plot.plot_alignment import plot_alignment_figures, plot_timeline_figures
from trace_analyzer.plot.plot_main import plot_main_figures
from trace_analyzer.plot.plot_modules import plot_module_figures
from trace_analyzer.plot.style import apply_style


def ensure_figure_dirs(analysis_dir: Path, *, clean: bool = True) -> dict[str, Path]:
    root = analysis_dir / "figures"
    dirs = {
        "root": root,
        "reaction_time": root / "reaction_time",
        "data_life": root / "data_life",
        "ingress": root / "ingress",
        "modules": root / "modules",
        "alignment": root / "alignment",
        "timeline": root / "timeline",
    }
    if clean:
        for sub in (
            "reaction_time",
            "data_life",
            "ingress",
            "timeline",
            "main",
            "modules",
            "debug",
            "alignment",
        ):
            p = root / sub
            if p.is_dir():
                shutil.rmtree(p)
    for key in dirs:
        dirs[key].mkdir(parents=True, exist_ok=True)
    return dirs


def generate_all_figures(
    analysis_dir: Path,
    artifacts: dict[str, Any] | None = None,
    include_detail: bool = False,  # noqa: ARG001 — legacy CLI flag
    events: Any = None,
    selected_modules: set[str] | None = None,
) -> list[Path]:
    apply_style()
    dirs = ensure_figure_dirs(analysis_dir)
    if artifacts is None:
        artifacts = {}
    if events is not None:
        artifacts = {**artifacts, "events": events}
    paths: list[Path] = []
    paths.extend(plot_main_figures(analysis_dir, artifacts, dirs["root"]))
    paths.extend(
        plot_module_figures(
            analysis_dir,
            artifacts,
            dirs["modules"],
            events=events,
            selected_modules=selected_modules,
        )
    )
    paths.extend(plot_alignment_figures(artifacts, dirs["alignment"]))
    paths.extend(plot_timeline_figures(artifacts, dirs["timeline"]))

    if paths:
        e2e_n = sum(
            1
            for p in paths
            if any(k in str(p) for k in ("reaction_time", "data_life", "ingress"))
            and "timeline" not in str(p)
        )
        timeline_n = sum(1 for p in paths if "timeline" in str(p))
        align_n = sum(1 for p in paths if "alignment" in str(p))
        mod_n = len(paths) - e2e_n - align_n - timeline_n
        print(
            f"  [plots] {len(paths)} figures -> {dirs['root']}  "
            f"(e2e={e2e_n}, timeline={timeline_n}, alignment={align_n}, modules={mod_n})"
        )
    else:
        warnings.warn("no figures generated")
    return paths
