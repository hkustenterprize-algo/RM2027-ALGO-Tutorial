#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

TARGET="auto_aim_sim"
EXTRA_ARGS=()

for arg in "$@"; do
    if [[ "$arg" == "--answer" ]]; then
        TARGET="auto_aim_answer"
    else
        EXTRA_ARGS+=("$arg")
    fi
done

echo "[1/3] Configuring & building (${TARGET})..."
cmake -B build -DCMAKE_BUILD_TYPE=Release >/dev/null
cmake --build build --target "${TARGET}" -j"$(nproc)"

echo "[2/3] Running closed-loop evaluation..."
"./build/${TARGET}" "${EXTRA_ARGS[@]}"

echo "[3/3] Generating evaluation summary figure..."
if command -v python3 >/dev/null 2>&1; then
    python3 scripts/evaluate.py --output-dir output || true
fi
