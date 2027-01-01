#!/usr/bin/env bash
# Packs a finished Release build into the downloads: one archive, on macOS and Windows also an installer, and the
# SHA-256 checksum of each.
#
#   scripts/package.sh <platform-label> [build-dir] [output-dir]
#   scripts/package.sh macOS-universal build dist
#
# GitHub Actions runs exactly this script, so anyone can repeat the packaging locally.
set -euo pipefail

label="${1:?usage: scripts/package.sh <platform-label> [build-dir] [output-dir]}"
build="${2:-build}"
out="${3:-dist}"
cd "$(dirname "$0")/.."

artefacts="$build/Ejder_artefacts/Release"
version="$(sed -n 's/^CMAKE_PROJECT_VERSION:STATIC=//p' "$build/CMakeCache.txt" | tr -d '\r')"
juce="$(sed -n 's/^EJDER_JUCE_DIR:PATH=//p' "$build/CMakeCache.txt" | tr -d '\r')"
[ -f "$juce/LICENSE.md" ] || juce="$build/_deps/juce-src"
if [ -z "$version" ] || [ ! -f "$juce/LICENSE.md" ]; then echo "No finished build in $build" >&2; exit 1; fi

name="Ejder-$version-$label"
stage="$out/$name"
if [ -e "$stage" ]; then echo "$stage already exists: move it away first" >&2; exit 1; fi
mkdir -p "$stage/licenses"

# ---- binaries + install notes
case "$label" in
    macOS-*)
        cp -R "$artefacts/VST3/Ejder.vst3" "$artefacts/AU/Ejder.component" "$artefacts/Standalone/Ejder.app" "$stage/"
        for bundle in "$stage"/Ejder.*; do
            xattr -cr "$bundle"
            codesign --force --deep --sign - "$bundle"   # ad-hoc: no Apple Developer ID
            codesign --verify --deep --strict "$bundle"
        done
        ;;
    Windows-*) cp -R "$artefacts/VST3/Ejder.vst3" "$artefacts/Standalone/Ejder.exe" "$stage/" ;;
    Linux-*)   cp -R "$artefacts/VST3/Ejder.vst3" "$artefacts/Standalone/Ejder" "$stage/" ;;
    *) echo "Unknown platform label: $label" >&2; exit 1 ;;
esac
cp "scripts/install-notes/${label%%-*}.txt" "$stage/INSTALL.txt"

# ---- licences
cp LICENSE "$stage/LICENSE.txt"
modules="$juce/modules"
cp "$juce/LICENSE.md"                                                          "$stage/licenses/JUCE.md"
cp "$modules/juce_audio_processors_headless/format_types/VST3_SDK/LICENSE.txt" "$stage/licenses/VST3-SDK.txt"
cp "$modules/juce_audio_plugin_client/AU/AudioUnitSDK/LICENSE.txt"             "$stage/licenses/AudioUnitSDK.txt"
cp "$modules/juce_graphics/fonts/harfbuzz/COPYING"                             "$stage/licenses/HarfBuzz.txt"
cp "$modules/juce_graphics/unicode/sheenbidi/LICENSE"                          "$stage/licenses/SheenBidi.txt"
cp "$modules/juce_graphics/image_formats/pnglib/LICENSE"                       "$stage/licenses/libpng.txt"
cp "$modules/juce_graphics/image_formats/jpglib/README"                        "$stage/licenses/jpeglib.txt"
cp "$modules/juce_core/zip/zlib/README"                                        "$stage/licenses/zlib.txt"
cp "$modules/juce_audio_formats/codecs/flac/Flac Licence.txt"                  "$stage/licenses/FLAC.txt"
cp "$modules/juce_audio_formats/codecs/oggvorbis/Ogg Vorbis Licence.txt"       "$stage/licenses/Ogg-Vorbis.txt"

# ---- where this build came from
compiler_file="$(ls "$build"/CMakeFiles/*/CMakeCXXCompiler.cmake | head -1)"
compiler="$(sed -n 's/^set(CMAKE_CXX_COMPILER_ID "\(.*\)").*/\1/p' "$compiler_file" | tr -d '\r') $(sed -n 's/^set(CMAKE_CXX_COMPILER_VERSION "\(.*\)").*/\1/p' "$compiler_file" | tr -d '\r')"
if [ -n "${GITHUB_SHA:-}" ]; then
    source="$GITHUB_SERVER_URL/$GITHUB_REPOSITORY/tree/$GITHUB_SHA"
    built_by="$GITHUB_SERVER_URL/$GITHUB_REPOSITORY/actions/runs/$GITHUB_RUN_ID"
else
    source="local working copy of https://github.com/vahaponur/Ejder"
    built_by="local build, not an official download"
fi
cat > "$stage/BUILD-INFO.txt" <<TXT
Ejder $version ($label)
Source:    $source
Built by:  $built_by
JUCE:      https://github.com/juce-framework/JUCE/tree/${JUCE_COMMIT:-8.0.15}
Compiler:  $compiler
TXT

# ---- the installer that people double-click
case "$label" in
    macOS-*)   installer="Ejder-$version-macOS-installer.pkg" ;;
    Windows-*) installer="Ejder-$version-Windows-installer.exe" ;;
    *)         installer="" ;;
esac
if [ -n "$installer" ]; then
    ./scripts/make-installer.sh "$stage" effect Ejder "Ejder" "$version" com.asyncedlabs.ejder "$out/$installer"
fi

# ---- archive + checksums
cd "$out"
case "$label" in
    macOS-*)   archive="$name.zip";    ditto -c -k --norsrc --keepParent "$name" "$archive" ;;
    Windows-*) archive="$name.zip";    cmake -E tar cf "$archive" --format=zip "$name" ;;
    Linux-*)   archive="$name.tar.gz"; tar -czf "$archive" "$name" ;;
esac
cat "$name/BUILD-INFO.txt"
for file in "$archive" ${installer:+"$installer"}; do
    if command -v sha256sum >/dev/null; then sha256sum "$file"; else shasum -a 256 "$file"; fi | tee "$file.sha256"
done
