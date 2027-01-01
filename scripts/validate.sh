#!/bin/bash
# Validates the built plugins: pluginval (VST3, strictness 10) and Apple's auval (AU, must be installed first).
# pluginval is looked for in $PLUGINVAL, third_party/pluginval and /Applications.
set -uo pipefail
cd "$(dirname "$0")/.."

PLUGINVAL="${PLUGINVAL:-}"
for candidate in third_party/pluginval/pluginval.app /Applications/pluginval.app; do
    [[ -z "$PLUGINVAL" && -x "$candidate/Contents/MacOS/pluginval" ]] && PLUGINVAL="$candidate/Contents/MacOS/pluginval"
done
VST3="build/Ejder_artefacts/Release/VST3/Ejder.vst3"
STATUS=0

if [[ -n "$PLUGINVAL" && -x "$PLUGINVAL" ]]; then
    echo "== pluginval: $VST3"
    "$PLUGINVAL" --strictness-level 10 --validate-in-process --timeout-ms 600000 --validate "$VST3" || STATUS=1
else
    echo "pluginval not found (skipped): put pluginval.app into third_party/pluginval or /Applications, or set PLUGINVAL"
fi

if [[ -d "$HOME/Library/Audio/Plug-Ins/Components/Ejder.component" ]]; then
    echo "== auval: aufx Ejdr Vhpl"
    auval -v aufx Ejdr Vhpl || STATUS=1
else
    echo "AU not installed (run scripts/install.sh to validate it with auval)"
fi

exit $STATUS
