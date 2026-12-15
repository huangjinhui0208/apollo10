#!/usr/bin/env bash
# One-time / after-recreate setup for apollo10_dev — does NOT compile modules/cyber/tools.
# Fixes: missing lib paths (ldconfig), optional apt libs, AEM bind-mounts for next container create.
set -euo pipefail

WORKSPACE="${APOLLO_WORKSPACE:-/media/ssd/apollo10}"
ENV_NAME="${APOLLO_ENV_NAME:-apollo10_dev}"
ENV_HOME="${APOLLO_ENV_HOME:-$HOME/.aem/envs/${ENV_NAME}}"
ENV_CONFIG="${ENV_HOME}/env.config"
CONTAINER="${APOLLO_ENV_CONTAINER_NAME:-apollo_neo_dev_${ENV_NAME}}"
SCRIPT_DIR="${WORKSPACE}/scripts"
LD_CONF_SRC="${SCRIPT_DIR}/apollo.ld.conf"
PROFILE_SRC="${SCRIPT_DIR}/apollo10_container_profile.sh"

die() { echo "ERROR: $*" >&2; exit 1; }

[[ -f "${LD_CONF_SRC}" ]] || die "missing ${LD_CONF_SRC} (copy from apollonew or run fix_apollo10_dev_ldconfig.sh on host first)"

echo "== [1/5] Persist ld config in AEM envroot =="
mkdir -p "${ENV_HOME}/envroot/etc/ld.so.conf.d"
cp -f "${LD_CONF_SRC}" "${ENV_HOME}/envroot/etc/ld.so.conf.d/apollo.conf"
cp -f "${LD_CONF_SRC}" "${ENV_HOME}/apollo.ld.conf"
echo "  envroot apollo.conf: $(wc -l < "${ENV_HOME}/envroot/etc/ld.so.conf.d/apollo.conf") lines"

echo "== [2/5] Update env.config bind-mounts (survives next aem create) =="
[[ -f "${ENV_CONFIG}" ]] || die "missing ${ENV_CONFIG}"

python3 - <<'PY' "${ENV_CONFIG}" "${LD_CONF_SRC}" "${PROFILE_SRC}"
import re, sys
path, ld_src, prof_src = sys.argv[1:4]
text = open(path).read()
mounts = [
    f'"/media/ssd/apollo10/records:/home/nividia/.apollo/resources/records"',
    f'"{ld_src}:/etc/ld.so.conf.d/apollo.conf:ro"',
    f'"{prof_src}:/etc/profile.d/apollo10-ldconfig.sh:ro"',
]
block = "export APOLLO_ENV_MOUNTS=(" + "\n  ".join([""] + mounts) + "\n)"
if re.search(r'^export APOLLO_ENV_MOUNTS=', text, re.M):
    text = re.sub(r'^export APOLLO_ENV_MOUNTS=.*?(?=\nexport |\Z)', block, text, flags=re.M | re.S)
else:
    text += "\n" + block + "\n"
open(path, "w").write(text)
print("  updated APOLLO_ENV_MOUNTS in", path)
PY

echo "== [3/5] Apply to running container (no recreate) =="
if docker ps --format '{{.Names}}' | grep -qx "${CONTAINER}"; then
  docker cp "${LD_CONF_SRC}" "${CONTAINER}:/tmp/apollo.ld.conf"
  docker cp "${PROFILE_SRC}" "${CONTAINER}:/tmp/apollo10-ldconfig.sh"
  docker exec -u root "${CONTAINER}" bash -lc "
    cp /tmp/apollo.ld.conf /etc/ld.so.conf.d/apollo.conf
    chmod 644 /etc/ld.so.conf.d/apollo.conf
    cp /tmp/apollo10-ldconfig.sh /etc/profile.d/apollo10-ldconfig.sh
    chmod 755 /etc/profile.d/apollo10-ldconfig.sh
    apt-get install -y -qq libfdk-aac1 2>/dev/null || true
    ldconfig
    ldconfig -p | grep -E 'fastrtps|libbvar' | head -2
  "
else
  echo "  container ${CONTAINER} not running — skip live apply"
fi

echo "== [4/5] Regenerate envroot ld cache (neo packages only, no workspace build) =="
if [[ -x "${WORKSPACE}/aem/update_dylib.sh" ]] && [[ -d "${ENV_HOME}/envroot/opt/apollo/neo/lib" ]]; then
  APOLLO_ENV_ROOT="${ENV_HOME}/envroot" \
  APOLLO_ENV_WORKSPACE="${WORKSPACE}" \
  bash "${WORKSPACE}/aem/update_dylib.sh" || echo "  WARN: update_dylib.sh failed (optional)"
else
  echo "  skip update_dylib (envroot neo lib missing)"
fi

echo "== [5/5] DreamView clean start =="
if docker ps --format '{{.Names}}' | grep -qx "${CONTAINER}"; then
  docker exec -u nividia "${CONTAINER}" bash -lc \
    "source /opt/apollo/neo/setup.sh; bash ${WORKSPACE}/scripts/restart_dreamview_plus.sh" \
    || echo "  run manually inside container: bash /apollo_workspace/scripts/restart_dreamview_plus.sh"
fi

cat <<EOF

Done.

What this did (no modules/cyber/tools compile):
  - Saved apollo.ld.conf under ~/.aem/envs/${ENV_NAME}/ and envroot
  - Added bind-mounts in env.config for /etc/ld.so.conf.d/apollo.conf
  - Applied ldconfig + libfdk-aac in the running container
  - Restarted DreamView Plus cleanly

Daily use:
  aem enter -n ${ENV_NAME}
  aem bootstrap restart --plus
  Browser: http://<orin-ip>:8888  (e.g. http://10.0.0.20:8888 from your PC)

If DreamView UI shows Websocket failed:
  bash /apollo_workspace/scripts/restart_dreamview_plus.sh

IMPORTANT — avoid breaking the env again:
  - Do NOT use "aem create -f" / "docker rm" unless you re-run this script after.
  - To add mounts later, edit env.config then recreate once (without -f if possible).

Optional (neo runtime packages only, still no workspace compile):
  aem enter -n ${ENV_NAME}
  buildtool profile
  # or: buildtool install <package-name>

EOF
