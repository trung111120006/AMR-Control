#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
BUILD_DIR="${PROJECT_DIR}/firmware/.pio/build/esp32dev"
RELEASE_DIR="${PROJECT_DIR}/release"
FILES=(bootloader.bin firmware.bin partitions.bin)

# Check every build artifact before deleting anything from release/.
for file in "${FILES[@]}"; do
    if [[ ! -f "${BUILD_DIR}/${file}" ]]; then
        printf 'Error: missing build file: %s\n' "${BUILD_DIR}/${file}" >&2
        exit 1
    fi
done

mkdir -p -- "${RELEASE_DIR}"
find "${RELEASE_DIR}" -mindepth 1 -maxdepth 1 -exec rm -rf -- {} +
cp -- "${FILES[@]/#/${BUILD_DIR}/}" "${RELEASE_DIR}/"

printf 'Copied bootloader.bin, firmware.bin, partitions.bin to %s\n' "${RELEASE_DIR}"
