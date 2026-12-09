#!/usr/bin/env bash
set -euo pipefail

# Build TubeHarmonics as a Universal (Apple Silicon + Intel) macOS Audio Unit (.component)
# and VST3 plugin, install into ~/Library/Audio/Plug-Ins/Components, and validate with auval.

if [[ "$(uname -s)" != "Darwin" ]]; then
    echo "Error: build_macos.sh must be run on macOS (Xcode Command Line Tools required)."
    exit 1
fi

if ! command -v cmake >/dev/null 2>&1; then
    echo "CMake not found. Install it with: brew install cmake"
    exit 1
fi

BUILD_DIR="${1:-build-macos}"
ARCHS="${CMAKE_OSX_ARCHITECTURES:-arm64;x86_64}"

echo "==> Configuring TubeHarmonics (${ARCHS})..."
cmake -B "${BUILD_DIR}" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_OSX_ARCHITECTURES="${ARCHS}" \
    -DCMAKE_OSX_DEPLOYMENT_TARGET=11.0 \
    -DTUBEHARMONICS_COPY_PLUGIN=ON

echo "==> Building AU, VST3, Standalone, and DSP tests..."
cmake --build "${BUILD_DIR}" --config Release -j"$(sysctl -n hw.ncpu)"

echo "==> Running DSP & FFT spectral verification tests..."
ctest --test-dir "${BUILD_DIR}" --output-on-failure

AU_PATH="${HOME}/Library/Audio/Plug-Ins/Components/TubeHarmonics.component"
if [[ -d "${AU_PATH}" ]]; then
    echo "==> Ad-hoc signing Audio Unit for macOS Gatekeeper / SoundSource / eqMac..."
    codesign --force --deep --sign - "${AU_PATH}"
fi

echo "==> Refreshing macOS Audio Unit registry..."
killall -9 AudioComponentRegistrar 2>/dev/null || true

if command -v auval >/dev/null 2>&1; then
    echo "==> Validating Audio Unit with Apple auval (aufx Tbhx Agty)..."
    auval -v aufx Tbhx Agty
fi

echo ""
echo "Done! Installed Audio Unit at:"
echo "  ${AU_PATH}"
echo ""
echo "Next steps:"
echo "  - SoundSource: Click '+ Add Effect' -> 'Audio Unit Effects' -> 'Antigravity Audio' -> 'TubeHarmonics'"
echo "  - eqMac Pro:   Open the Audio Unit panel -> '+' -> select 'TubeHarmonics'"
