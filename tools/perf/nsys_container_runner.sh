#!/usr/bin/env bash
# Run the matching Nsight Systems target inside an already-running container
# and copy the finalized report back to the host run directory.

set -euo pipefail

[[ $# -eq 8 ]] || {
  echo "usage: nsys_container_runner.sh CONTAINER NSYS CONTAINER_PREFIX HOST_PREFIX MODE DURATION TARGET_COMMAND IMPORTER" >&2
  exit 2
}

container="$1"
container_nsys="$2"
container_prefix="$3"
host_prefix="$4"
mode="$5"
duration="$6"
target_command="$7"
host_importer="$8"

trace="cuda,nvtx"
extra=()
if [[ "$mode" == "cuda-deep" ]]; then
  trace="cuda,nvtx,cublas,cudnn,osrt"
  extra+=("--cuda-memory-usage=true")
fi

command=(
  docker exec "$container"
  "$container_nsys" profile
  "--trace=${trace}"
  "--sample=none"
  "--cpuctxsw=none"
  "--process-scope=process-tree"
  "--force-overwrite=true"
  "--kill=none"
  "--output=${container_prefix}"
)
if (( duration > 0 )); then
  command+=("--duration=${duration}")
fi
command+=("${extra[@]}" bash -lc "$target_command")

child_pid=""
forward_signal() {
  if [[ -n "$child_pid" ]] && kill -0 "$child_pid" 2>/dev/null; then
    kill -INT "$child_pid" 2>/dev/null || true
  fi
}
trap forward_signal INT TERM

set +e
"${command[@]}" &
child_pid=$!
wait "$child_pid"
status=$?
set -e

report="${container_prefix}.nsys-rep"
raw_trace="${container_prefix}.qdstrm"
if docker exec "$container" test -f "$report"; then
  docker cp "${container}:${report}" "${host_prefix}.nsys-rep"
elif docker exec "$container" test -f "$raw_trace"; then
  docker cp "${container}:${raw_trace}" "${host_prefix}.qdstrm"
  "$host_importer" \
    --input-file "${host_prefix}.qdstrm" \
    --output-file "${host_prefix}.nsys-rep" \
    --force-overwrite
else
  echo "Nsight trace was not generated inside container: ${report} or ${raw_trace}" >&2
  exit "${status:-1}"
fi
exit "$status"
