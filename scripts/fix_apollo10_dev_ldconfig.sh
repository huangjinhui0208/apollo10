#!/usr/bin/env bash
# Restore Apollo dynamic linker paths in apollo10_dev after container recreate.
# Run on HOST or inside container (aem enter). Needs docker on host; in-container uses local ldconfig.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONTAINER="${APOLLO_ENV_CONTAINER_NAME:-apollo_neo_dev_apollo10_dev}"
CONF_DST="/etc/ld.so.conf.d/apollo.conf"

# Prefer workspace copy (visible in container); then AEM env on host.
for candidate in \
  "${SCRIPT_DIR}/apollo.ld.conf" \
  "${APOLLO_ENV_HOME:-$HOME/.aem/envs/apollo10_dev}/apollo.ld.conf"; do
  if [[ -f "$candidate" ]]; then
    CONF_SRC="$candidate"
    break
  fi
done

if [[ -z "${CONF_SRC:-}" || ! -f "$CONF_SRC" ]]; then
  echo "Missing apollo.ld.conf. Expected one of:" >&2
  echo "  ${SCRIPT_DIR}/apollo.ld.conf" >&2
  echo "  ~/.aem/envs/apollo10_dev/apollo.ld.conf" >&2
  exit 1
fi

in_container() { [[ -f /.dockerenv ]]; }

apply_ldconfig() {
  cp -a "$CONF_DST" "${CONF_DST}.bak.$(date +%Y%m%d_%H%M%S)" 2>/dev/null || true
  cp "$CONF_SRC" "$CONF_DST"
  chmod 644 "$CONF_DST"
  if command -v apt-get >/dev/null 2>&1; then
    apt-get install -y -qq libfdk-aac1 2>/dev/null || true
  fi
  ldconfig
  echo "apollo.conf lines: $(wc -l < "$CONF_DST")"
  ldconfig -p | grep -E 'fastrtps|libbvar' | head -3 || true
}

if in_container; then
  if [[ "$(id -u)" -ne 0 ]]; then
    echo "Inside container: run with sudo:" >&2
    echo "  sudo bash $0" >&2
    exit 1
  fi
  apply_ldconfig
  echo "Done (in container). Then: aem bootstrap restart --plus"
  exit 0
fi

if ! docker ps --format '{{.Names}}' | grep -qx "$CONTAINER"; then
  echo "Container $CONTAINER is not running." >&2
  exit 1
fi

docker cp "$CONF_SRC" "$CONTAINER:/tmp/apollo.ld.conf"
docker exec -u root "$CONTAINER" bash -lc "
  CONF_SRC=/tmp/apollo.ld.conf
  CONF_DST=$CONF_DST
  $(declare -f apply_ldconfig); apply_ldconfig
"
echo "Done (host). Then: aem enter -n apollo10_dev && aem bootstrap restart --plus"
