**Multiband saturation and distortion with up to 6 bands and 25 styles.** Free for everyone and open source.

**New in 1.0.1:** the maker name is now Asynced Labs, so your DAW may list the plugin under a new maker. The sound has not changed and the plugin IDs are the same, so your DAW treats it as the same plugin as 1.0.0. Presets you saved with 1.0.0 are copied to the new preset folder the first time you open this version, and the old folder is left as it is.

| System | File | Contains |
| --- | --- | --- |
| macOS 11 or newer, Apple Silicon and Intel | `Ejder-@VERSION@-macOS-universal.zip` | VST3, Audio Unit, standalone app |
| Windows 10 or newer, 64-bit | `Ejder-@VERSION@-Windows-x64.zip` | VST3, standalone app |
| Linux, 64-bit (x86-64, glibc 2.35 or newer) | `Ejder-@VERSION@-Linux-x64.tar.gz` | VST3, standalone app |

**Install:** unpack the file, follow the `INSTALL.txt` inside, then rescan plugins in your DAW. If you are updating, replace the old files.

**Not signed:** the files have no paid Apple or Microsoft certificate, so your system will warn you the first time. `INSTALL.txt` explains what to do.

**Tested:** every system passes the automatic tests and pluginval at its strictest level, and the Audio Unit passes Apple's `auval`. None of them has been tried by hand in a real DAW yet, and the Windows and Linux versions are the newest. Please report problems under [Issues](https://github.com/vahaponur/Ejder/issues).

**Verify** that a file was built by this repository: `gh attestation verify <downloaded-file> --repo vahaponur/Ejder`
