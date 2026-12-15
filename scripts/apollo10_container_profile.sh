#!/bin/sh
# Regenerate dynamic linker cache when apollo.conf is bind-mounted from workspace.
if [ -f /etc/ld.so.conf.d/apollo.conf ] && [ "$(wc -l < /etc/ld.so.conf.d/apollo.conf)" -gt 10 ] 2>/dev/null; then
  ldconfig 2>/dev/null || true
fi
