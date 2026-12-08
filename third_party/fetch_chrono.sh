#!/usr/bin/env bash
set -euo pipefail

# Fetch (and optionally build) Project Chrono 9.0.1 (BSD-3-Clause) at a pinned tag.
# Usage:
#   third_party/fetch_chrono.sh          # clone source only
#   third_party/fetch_chrono.sh --build  # clone + minimal headless Chrono::Vehicle build
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CHRONO_ROOT="${REPO_ROOT}/third_party/chrono"
SRC_DIR="${CHRONO_ROOT}/src"
BUILD_DIR="${CHRONO_ROOT}/build"
INSTALL_DIR="${CHRONO_ROOT}/install"
CHRONO_TAG="9.0.1"

mkdir -p "${CHRONO_ROOT}"

if [ ! -d "${SRC_DIR}/.git" ] && [ ! -f "${SRC_DIR}/CMakeLists.txt" ]; then
  git clone --depth 1 --branch "${CHRONO_TAG}" \
    https://github.com/projectchrono/chrono.git "${SRC_DIR}"
  echo "Fetched Project Chrono ${CHRONO_TAG} into ${SRC_DIR}"
else
  echo "Project Chrono source already present at ${SRC_DIR}"
fi

if [ "${1:-}" = "--build" ]; then
  JOBS="${CHRONO_BUILD_JOBS:-$(nproc)}"
  cmake -S "${SRC_DIR}" -B "${BUILD_DIR}" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="${INSTALL_DIR}" \
    -DBUILD_SHARED_LIBS=ON \
    -DBUILD_DEMOS=OFF \
    -DBUILD_TESTING=OFF \
    -DBUILD_BENCHMARKING=OFF \
    -DENABLE_MODULE_VEHICLE=ON \
    -DENABLE_MODULE_VEHICLE_MODELS=OFF \
    -DENABLE_OPENMP=OFF \
    -DENABLE_TBB=OFF \
    -DUSE_SIMD=ON
  cmake --build "${BUILD_DIR}" -j"${JOBS}"
  cmake --install "${BUILD_DIR}"
  echo "Installed minimal Project Chrono ${CHRONO_TAG} into ${INSTALL_DIR}"
fi
