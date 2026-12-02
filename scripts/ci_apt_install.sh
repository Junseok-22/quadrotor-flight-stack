#!/usr/bin/env bash
# Installs apt packages on a CI runner: man-db's index rebuild is skipped, and with
# APT_ARCHIVES set the downloaded .deb files are kept there (for actions/cache), so a
# cached run installs without the mirror. A stalled connection times out and the install
# is retried; a slow download that is still moving is left to finish (the step's own
# timeout bounds it).
#   APT_ARCHIVES=~/apt-archives scripts/ci_apt_install.sh PACKAGE...
set -uo pipefail
sudo rm -f /var/lib/man-db/auto-update
APT=(sudo apt-get -o Acquire::Retries=5 -o Acquire::http::Timeout=60 -o DPkg::Lock::Timeout=60)
if [ -n "${APT_ARCHIVES:-}" ]; then
  mkdir -p "$APT_ARCHIVES/partial"
  APT+=(-o "Dir::Cache::Archives=$APT_ARCHIVES")
fi
status=1
for attempt in 1 2 3; do
  if "${APT[@]}" update && "${APT[@]}" install -y --no-install-recommends "$@"; then
    status=0
    break
  fi
  echo "apt attempt $attempt failed; retrying" >&2
  sudo dpkg --configure -a || true
  sleep 10
done
# Leave the archive readable by the cache action, without the lock or partial downloads.
if [ -n "${APT_ARCHIVES:-}" ]; then
  sudo rm -rf "$APT_ARCHIVES/partial" "$APT_ARCHIVES/lock"
  sudo chown -R "$(id -u):$(id -g)" "$APT_ARCHIVES"
fi
exit $status
