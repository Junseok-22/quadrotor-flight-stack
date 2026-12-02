#!/usr/bin/env bash
# Installs apt packages on a CI runner without hanging: man-db's index rebuild is
# skipped, network operations time out, and a stalled attempt is killed and retried.
#   scripts/ci_apt_install.sh PACKAGE...
set -uo pipefail
sudo rm -f /var/lib/man-db/auto-update
APT=(sudo apt-get -o Acquire::Retries=3 -o Acquire::http::Timeout=30 -o DPkg::Lock::Timeout=60)
for attempt in 1 2 3; do
  if timeout 300 "${APT[@]}" update && timeout 600 "${APT[@]}" install -y --no-install-recommends "$@"; then
    exit 0
  fi
  echo "apt attempt $attempt failed or stalled; retrying" >&2
  sudo dpkg --configure -a || true
  sleep 10
done
exit 1
