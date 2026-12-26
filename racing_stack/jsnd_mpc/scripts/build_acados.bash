#!/usr/bin/env bash
# Private dependency of jsnd_mpc. The PP launch does not load these libraries.
set -euo pipefail
root="$(cd "$(dirname "$0")/../.." && pwd -P)"
if [[ "$root" == */racing_stack ]]; then
    root="${root%/racing_stack}"
    root="${root%/src}"
fi
src="$root/build/mpcc_deps/acados"
rev=48e223e85f0408ebfd1d8c6d6fb0589e9c41b3aa
blasfeo_target=GENERIC
if [[ "$(uname -m)" == aarch64 ]]; then
    # Jetson Orin Nano uses Cortex-A78AE. BLASFEO's A76 kernels use the
    # compatible ARMv8 NEON ISA and are substantially faster than GENERIC.
    blasfeo_target=ARMV8A_ARM_CORTEX_A76
fi
mkdir -p "$root/build/mpcc_deps"
touch "$root/build/mpcc_deps/COLCON_IGNORE"
if [[ ! -d "$src/.git" ]]; then
    git clone --branch v0.5.1 --depth 1 https://github.com/acados/acados.git "$src"
fi
if [[ "$(git -C "$src" rev-parse HEAD)" != "$rev" ]]; then
    echo "Expected acados v0.5.1 at $src" >&2
    exit 1
fi
git -C "$src" submodule update --init --depth 1 external/blasfeo external/hpipm
cmake -S "$src" -B "$src/build" -DCMAKE_BUILD_TYPE=Release -DACADOS_WITH_QPOASES=OFF -DACADOS_SILENT=ON \
    -DBLASFEO_TARGET="$blasfeo_target" -DHPIPM_TARGET=GENERIC -DCMAKE_INSTALL_PREFIX="$src"
cmake --build "$src/build" --parallel "${JOBS:-2}" --target install
