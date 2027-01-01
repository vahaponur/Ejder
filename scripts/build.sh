#!/bin/bash
# Builds Ejder (Release) into ./build: VST3, AU, Standalone, the command line tools and the tests.
#   scripts/build.sh            build only
#   scripts/build.sh --test     build, then run the core unit tests
set -euo pipefail
cd "$(dirname "$0")/.."

GENERATOR=()
if command -v ninja >/dev/null 2>&1; then GENERATOR=(-G Ninja); fi

cmake -S . -B build "${GENERATOR[@]}" -DCMAKE_BUILD_TYPE=Release \
      -DEJDER_BUILD_PLUGIN=ON -DEJDER_STUB_ENGINE=OFF -DEJDER_CORE_MODULES="" -DEJDER_SANITIZE=""
cmake --build build

if [[ "${1:-}" == "--test" ]]; then
    ctest --test-dir build --output-on-failure
fi

echo
echo "Built:"
echo "  build/Ejder_artefacts/Release/VST3/Ejder.vst3"
echo "  build/Ejder_artefacts/Release/AU/Ejder.component"
echo "  build/Ejder_artefacts/Release/Standalone/Ejder.app"
