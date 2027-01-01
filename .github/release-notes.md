**Multiband saturation and distortion with up to 6 bands and 25 styles.** Free for everyone and open source.

**New in 1.0.2:** installers for macOS and Windows. Double-click, install, done. The plugin sounds and works the same as 1.0.1.

| System | File | Contains |
| --- | --- | --- |
| macOS 11 or newer, Apple Silicon and Intel | `Ejder-@VERSION@-macOS-installer.pkg` | VST3, Audio Unit |
| Windows 10 or newer, 64-bit | `Ejder-@VERSION@-Windows-installer.exe` | VST3 |
| Linux, 64-bit (x86-64, glibc 2.35 or newer) | `Ejder-@VERSION@-Linux-x64.tar.gz` | VST3, standalone app |

**Install:** on macOS and Windows, double-click the installer. It puts everything in the right place and replaces an older version. [The steps with every click](https://github.com/vahaponur/Ejder#install).

**Not signed:** the first time, your system warns you, because the files have no paid Apple or Microsoft certificate. On macOS, click **Done** (not **Move to Trash**), then **Open Anyway** in **System Settings > Privacy & Security**. On Windows, click **More info**, then **Run anyway**.

The `.zip` files are for installing by hand, and they also have the standalone app.

**Tested:** every system passes the automatic tests and pluginval at its strictest level, and the Audio Unit passes Apple's `auval`. None of them has been tried by hand in a real DAW yet, and the Windows and Linux versions are the newest. Please report problems under [Issues](https://github.com/vahaponur/Ejder/issues).

**Verify** that a file was built by this repository: `gh attestation verify <downloaded-file> --repo vahaponur/Ejder`
