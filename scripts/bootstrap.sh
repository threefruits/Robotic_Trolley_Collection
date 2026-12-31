#!/usr/bin/env bash
# Pixi supplies the toolchain and Python packages. Build the pinned native solver locally.
set -euo pipefail
cd "$(dirname "$0")/.."
if [[ "${PIXI_PROJECT_ROOT:-}" != "$PWD" ]]; then
    exec pixi run build
fi

acados="$PWD/.deps.nosync/acados"
commit=87c18f18fbcbf86527eb264de4898fb735f7929b
if [[ ! -d "$acados/.git" ]]; then
    git clone --branch v0.6.2 --depth 1 https://github.com/acados/acados.git "$acados"
fi
if [[ $(git -C "$acados" rev-parse HEAD) != "$commit" ]]; then
    echo "Expected acados v0.6.2 ($commit) in $acados" >&2
    exit 1
fi

case $(uname -s) in Darwin) os=osx; ext=dylib;; Linux) os=linux; ext=so;; *) exit 1;; esac
case $(uname -m) in arm64|aarch64) arch=arm64;; x86_64) arch=amd64;; *) exit 1;; esac
if [[ ! -f "$acados/include/acados_c/ocp_nlp_interface.h" || ! -f "$acados/lib/libacados.$ext" ]]; then
    git -C "$acados" submodule update --init --depth 1 --jobs 2 external/blasfeo external/hpipm
    target=GENERIC
    if [[ $os-$arch == osx-arm64 ]]; then target=ARMV8A_APPLE_M1; fi
    cmake -S "$acados" -B "$acados/build-pixi" -G Ninja -DCMAKE_BUILD_TYPE=Release \
        -DACADOS_SILENT=ON -DBLASFEO_TARGET="$target"
    if [[ $target == ARMV8A_APPLE_M1 ]]; then
        # The BLASFEO pivot kernel uses a source-relative include on arm64.
        cmake -E copy_if_different "$acados/build-pixi/external/blasfeo/include/blasfeo_target.h" "$acados/external/blasfeo/include/"
    fi
    cmake --build "$acados/build-pixi" --target install --parallel 4
fi
if [[ ! -x "$acados/bin/t_renderer" ]]; then
    mkdir -p "$acados/bin"
    curl -fsSL --retry 3 "https://github.com/acados/tera_renderer/releases/download/v0.2.1/t_renderer-v0.2.1-$os-$arch" -o "$acados/bin/t_renderer"
    chmod +x "$acados/bin/t_renderer"
fi

build=build-pixi.nosync
if [[ ! -f "$build/build.ninja" ]] || ! grep -Fqx "Python3_EXECUTABLE:FILEPATH=$CONDA_PREFIX/bin/python" "$build/CMakeCache.txt"; then
    cmake -S . -B "$build" -G Ninja -DCMAKE_BUILD_TYPE=Release \
        -DPython3_EXECUTABLE:FILEPATH="$CONDA_PREFIX/bin/python"
fi
cmake --build "$build" --parallel 4
