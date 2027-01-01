#!/bin/bash
# Copies the built plugins into the user's plug-in folders (no admin rights needed):
#   ~/Library/Audio/Plug-Ins/VST3/Ejder.vst3
#   ~/Library/Audio/Plug-Ins/Components/Ejder.component
# Run scripts/build.sh first. Restart your DAW (or rescan plug-ins) afterwards.
set -euo pipefail
cd "$(dirname "$0")/.."

SRC="build/Ejder_artefacts/Release"
VST3_DIR="$HOME/Library/Audio/Plug-Ins/VST3"
AU_DIR="$HOME/Library/Audio/Plug-Ins/Components"

[[ -d "$SRC/VST3/Ejder.vst3" && -d "$SRC/AU/Ejder.component" ]] || { echo "Nothing to install: run scripts/build.sh first." >&2; exit 1; }

mkdir -p "$VST3_DIR" "$AU_DIR"
rm -rf "$VST3_DIR/Ejder.vst3" "$AU_DIR/Ejder.component"
ditto "$SRC/VST3/Ejder.vst3" "$VST3_DIR/Ejder.vst3"
ditto "$SRC/AU/Ejder.component" "$AU_DIR/Ejder.component"

# Ad-hoc signature (required on Apple Silicon; the build already signs, this keeps it valid after copying).
codesign --force --deep --sign - "$VST3_DIR/Ejder.vst3" >/dev/null 2>&1
codesign --force --deep --sign - "$AU_DIR/Ejder.component" >/dev/null 2>&1

# Make macOS notice the new Audio Unit without a logout.
killall -9 AudioComponentRegistrar >/dev/null 2>&1 || true

echo "Installed:"
echo "  $VST3_DIR/Ejder.vst3"
echo "  $AU_DIR/Ejder.component"
