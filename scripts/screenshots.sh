#!/usr/bin/env bash
# Takes the README screenshots (docs/ui_*.png) from the real editor of a finished build.
#
#   scripts/screenshots.sh [build-dir] [output-dir]
set -euo pipefail
cd "$(dirname "$0")/.."
shot="${1:-build}/ejder_snapshot"
out="${2:-docs}"
mkdir -p "$out"
size=(--size 1200x750 --scale 2 --level -12)

# Loads the n-th factory preset with the "next" button
preset() { for ((i = 0; i < $1; i++)); do clicks+=(--click 455,22); done; }

# Main view: "Vocal Lantern", four bands
clicks=(); preset 11
"$shot" "${size[@]}" "${clicks[@]}" --hover 1150,725 --run 3 --shot "$out/ui_main.png"

# Modulation: "Crossfire Sweep" with the modulation panel open
clicks=(); preset 15
"$shot" "${size[@]}" "${clicks[@]}" --run 0.5 --click 60,736 --hover 1150,600 --run 3 --shot "$out/ui_modulation.png"

# Heavy distortion: "Scorched Earth", five bands
clicks=(); preset 18
"$shot" "${size[@]}" "${clicks[@]}" --hover 1150,725 --run 3 --shot "$out/ui_heavy.png"
