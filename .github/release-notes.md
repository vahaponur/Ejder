**Ejder**, 6 bantlı multiband saturation / distortion. Herkese ücretsiz ve açık kaynak (AGPLv3). Hayrına: indir, kullan, paylaş.
*6-band multiband saturation / distortion. Free for everyone, open source (AGPLv3).*

| Sistem / System | Dosya / File | İçinde / Contains |
|---|---|---|
| macOS 11+, Apple Silicon + Intel | `Ejder-@VERSION@-macOS-universal.zip` | VST3, Audio Unit, Standalone |
| Windows 10+, 64 bit | `Ejder-@VERSION@-Windows-x64.zip` | VST3, Standalone |
| Linux x86-64, glibc 2.35+ | `Ejder-@VERSION@-Linux-x64.tar.gz` | VST3, Standalone |

**Kurulum:** arşivi aç, içindeki `INSTALL.txt`'yi izle. / *Unpack and follow `INSTALL.txt`.*

**İmza:** dosyalar Apple ya da Microsoft sertifikasıyla imzalı değildir (macOS'ta yalnızca ad-hoc imza var, notarization yok). Sistem ilk açılışta uyarır; `INSTALL.txt` ne yapılacağını anlatır.
*Not signed with an Apple or Microsoft certificate (ad-hoc signature on macOS, not notarized), so your system will warn you the first time.*

**Deneme durumu:** her platformda GitHub Actions'ta birim testlerinden ve pluginval'den (en sıkı seviye), macOS'ta ayrıca `auval`'dan geçti. Hiçbiri henüz gerçek bir DAW'da elle denenmedi; Windows ve Linux sürümleri ayrıca daha yenidir. Sorun görürsen [Issues](https://github.com/vahaponur/Ejder/issues) sayfasına yaz.
*Passed the unit tests and pluginval (strictest level) on every platform, plus `auval` on macOS. None of them has been tried by hand in a real DAW yet, and the Windows and Linux versions are newer still. Please report problems under [Issues](https://github.com/vahaponur/Ejder/issues).*

**Dosya gerçekten buradan mı? / Is the file genuine?** `gh attestation verify <file> --repo vahaponur/Ejder`
