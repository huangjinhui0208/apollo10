# Deprecated plot modules

These files are **not** used by `plot/generate.py`. Kept for reference only.

Active pipeline:

- `plot_main.py` → `figures/reaction_time/`, `figures/data_life/` (per sensor_kind scatter)
- `plot_modules.py` → `figures/modules/<module>/` (internal phase cost + jitter)
- `plot_modules.py` → `figures/modules/<module>/`
- `plot_debug.py` → `figures/debug/`

Style: `trace_analyzer/plot_style.py` (do not import `theme.py` here).
