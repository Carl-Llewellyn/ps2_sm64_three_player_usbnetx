#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
PS2_ROOT=$(cd -- "${ROOT_DIR}/.." && pwd)
IMAGE_NAME=ps2_sm64

docker build -t "${IMAGE_NAME}" -f "${ROOT_DIR}/Dockerfile" "${ROOT_DIR}"

docker run --rm \
  --mount type=bind,source="${PS2_ROOT}",destination=/workspace \
  "${IMAGE_NAME}" bash -lc 'export PS2SDKSRC=/workspace/ps2_usb_pico/ps2sdk && export PS2SDK=/workspace/ps2_usb_pico/ps2sdk && make -C /workspace/ps2_sm64/iop/sm64_usb clean && make -C /workspace/ps2_sm64/iop/sm64_usb'
