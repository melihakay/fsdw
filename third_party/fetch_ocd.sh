#!/usr/bin/env bash
set -euo pipefail

# Fetch TUMFTM Open-Car-Dynamics at a pinned commit for reproducible builds.
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TARGET_DIR="${REPO_ROOT}/third_party/Open-Car-Dynamics"
OCD_COMMIT="d23c8b581d349379484ef448fdd0cbf626a1423d"

if [ -d "${TARGET_DIR}/.git" ]; then
  echo "Open-Car-Dynamics already present at ${TARGET_DIR}"
  exit 0
fi

git clone --depth 1 --recurse-submodules --shallow-submodules \
  https://github.com/TUMFTM/Open-Car-Dynamics.git "${TARGET_DIR}"

if [ "$(git -C "${TARGET_DIR}" rev-parse HEAD)" != "${OCD_COMMIT}" ]; then
  git -C "${TARGET_DIR}" fetch --depth 1 origin "${OCD_COMMIT}" || true
  git -C "${TARGET_DIR}" checkout "${OCD_COMMIT}" || true
  git -C "${TARGET_DIR}" submodule update --init --recursive --depth 1
fi
