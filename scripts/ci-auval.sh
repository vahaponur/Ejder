#!/usr/bin/env bash
# Installs the Audio Unit from a packaged download for the current user and runs Apple's auval on it.
# Meant for the machines of GitHub Actions: it never touches an Ejder.component that is already there.
set -euo pipefail
zip="${1:?usage: scripts/ci-auval.sh <Ejder-...-macOS-universal.zip>}"
component="$HOME/Library/Audio/Plug-Ins/Components/Ejder.component"
if [ -e "$component" ]; then echo "$component is already installed: not replaced" >&2; exit 1; fi

unpacked="$(mktemp -d)"
ditto -x -k "$zip" "$unpacked"
mkdir -p "$(dirname "$component")"
ditto "$unpacked"/*/Ejder.component "$component"
lipo -archs "$component/Contents/MacOS/Ejder"
killall -9 AudioComponentRegistrar 2>/dev/null || true
for attempt in 1 2 3 4 5; do # the registrar needs a moment to notice a new component
    if auval -a 2>/dev/null | grep "Ejdr Vhpl" >/dev/null; then break; fi
    echo "waiting for the component to be registered ($attempt)"
    sleep 3
done
auval -v aufx Ejdr Vhpl
