#!/usr/bin/env bash
# Run inside the Apollo 10.0 container. The target must be a fresh, isolated
# directory under /apollo/data/map_data; this never switches the active map.
set -euo pipefail

map_dir="${1:?usage: generate_apollo_maps.sh /apollo/data/map_data/apollo_highway_NAME [config.json]}"
project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
config_path="${2:-${project_dir}/configs/highway_1km.json}"

case "${map_dir}" in
  /apollo/data/map_data/apollo_highway_*) ;;
  *) echo "output must be an isolated /apollo/data/map_data/apollo_highway_* directory" >&2; exit 2 ;;
esac
if [[ -e "${map_dir}" ]]; then
  echo "output already exists: ${map_dir}" >&2
  exit 2
fi

protobuf_root=""
for candidate in /apollo/.cache/bazel/*/execroot/__main__/bazel-out/*/bin; do
  if [[ -f "${candidate}/modules/common_msgs/map_msgs/map_pb2.py" ]]; then
    protobuf_root="${candidate}"
    break
  fi
done
if [[ -z "${protobuf_root}" ]]; then
  echo "Apollo generated map_pb2.py was not found; build the map protobufs first" >&2
  exit 2
fi

export PYTHONPATH="${protobuf_root}:${project_dir}${PYTHONPATH:+:${PYTHONPATH}}"
cd /apollo
python3 -m apollo_highway_generator.cli \
  --config "${config_path}" --output "${map_dir}" --apollo
/opt/apollo/neo/bin/bin_map_generator \
  --map_dir="${map_dir}" --output_dir="${map_dir}"
/opt/apollo/neo/bin/topo_creator \
  --flagfile=modules/routing/conf/routing.conf --map_dir="${map_dir}"
/opt/apollo/neo/bin/sim_map_generator \
  --map_dir="${map_dir}" --output_dir="${map_dir}"
python3 "${project_dir}/tools/apollo_map_validate.py" --map-dir "${map_dir}"
echo "Apollo map files generated and validated in ${map_dir}"
