#!/usr/bin/env bash
# Save uncommitted diffs (and optional full-file copies) before git restore.
#
# Usage:
#   bash tools/git_restore_with_backup.sh <path> [path...]
#   bash tools/git_restore_with_backup.sh --label async_trace \
#       modules/common/util/perf_trace_writer.cc \
#       modules/common/util/perf_trace_writer.h
#
# Backups go to: data/debug/wip_backups/<timestamp>_<label>/
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
BACKUP_ROOT="${REPO_ROOT}/data/debug/wip_backups"

label=""
paths=()

usage() {
  cat <<EOF
Usage:
  bash tools/git_restore_with_backup.sh [--label NAME] <file> [file...]

Before restoring tracked files to HEAD, writes:
  - combined.patch   (git diff for listed paths)
  - files/           (full working-tree copies, if present)

Example:
  bash tools/git_restore_with_backup.sh --label perf_trace_async \\
      modules/common/util/perf_trace_writer.cc \\
      modules/common/util/perf_trace_writer.h
EOF
}

while [ $# -gt 0 ]; do
  case "$1" in
    --label)
      label="${2:-}"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      paths+=("$1")
      shift
      ;;
  esac
done

if [ ${#paths[@]} -eq 0 ]; then
  usage
  exit 1
fi

ts="$(date '+%Y%m%d_%H%M%S')"
safe_label="${label:-restore}"
safe_label="${safe_label//[^a-zA-Z0-9._-]/_}"
dest="${BACKUP_ROOT}/${ts}_${safe_label}"
mkdir -p "${dest}/files"

cd "${REPO_ROOT}"

has_diff=0
for p in "${paths[@]}"; do
  if [ ! -e "${p}" ]; then
    echo "warn: missing path ${p}" >&2
    continue
  fi
  mkdir -p "${dest}/files/$(dirname "${p}")"
  cp -a "${p}" "${dest}/files/${p}"
done

if /usr/bin/git diff -- "${paths[@]}" > "${dest}/combined.patch"; then
  if [ -s "${dest}/combined.patch" ]; then
    has_diff=1
  fi
fi

{
  echo "created_at=$(date -Iseconds)"
  echo "head=$(/usr/bin/git rev-parse --short HEAD 2>/dev/null || echo unknown)"
  echo "label=${safe_label}"
  echo "paths:"
  for p in "${paths[@]}"; do
    echo "  - ${p}"
  done
  if [ "${has_diff}" -eq 1 ]; then
    echo "patch_lines=$(wc -l < "${dest}/combined.patch")"
    echo "patch_bytes=$(wc -c < "${dest}/combined.patch")"
  else
    echo "patch_lines=0"
    echo "note=no git diff (already matched HEAD or untracked only)"
  fi
} > "${dest}/manifest.txt"

echo "backup: ${dest}"
if [ "${has_diff}" -eq 0 ]; then
  echo "note: no diff to save; copied current files only" >&2
fi

/usr/bin/git restore -- "${paths[@]}"
echo "restored to HEAD: ${paths[*]}"
