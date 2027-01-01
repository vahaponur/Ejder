# Ejder

Vahap Labs — 6 bantlı multiband saturation / distortion (VST3, Audio Unit, Standalone; macOS, Windows, Linux).
Herkese ücretsiz, açık kaynak. *Free and open source; English install notes are in every download.*

[![Build](https://github.com/vahaponur/Ejder/actions/workflows/build.yml/badge.svg?branch=main)](https://github.com/vahaponur/Ejder/actions/workflows/build.yml)

Sinyali 1–6 banda böler, her banda 25 distortion stilinden birini uygular; bant başına dynamics, tone,
feedback, pan/width ve her şeyi oynatan bir modülasyon sistemi vardır.

## İndir

**[Son sürümü indir](https://github.com/vahaponur/Ejder/releases/latest)**, arşivi aç, içindeki `INSTALL.txt`'yi izle.

| Sistem | Dosya | Formatlar |
|---|---|---|
| macOS 11 veya üstü, Apple Silicon ve Intel | `Ejder-<sürüm>-macOS-universal.zip` | VST3, Audio Unit, Standalone |
| Windows 10 veya üstü, 64 bit | `Ejder-<sürüm>-Windows-x64.zip` | VST3, Standalone |
| Linux, x86-64, glibc 2.35 veya üstü | `Ejder-<sürüm>-Linux-x64.tar.gz` | VST3, Standalone |

**İmzalama:** dosyalar Apple ya da Microsoft sertifikasıyla imzalı değildir; macOS'ta yalnızca ad-hoc imza
vardır, notarization yoktur. Bu yüzden sistem ilk açılışta uyarır. macOS'ta kopyaladıktan sonra:

```bash
xattr -dr com.apple.quarantine ~/Library/Audio/Plug-Ins/VST3/Ejder.vst3
```

**Olmayanlar:** AAX (Pro Tools), VST2, CLAP, LV2, ARM Windows / ARM Linux ve kurulum programı (installer).

**Dosyalar nereden geliyor?** Hepsi bu depodaki koddan [GitHub Actions](https://github.com/vahaponur/Ejder/actions/workflows/build.yml)
üzerinde derlenir, test edilir ve paketlenir; `BUILD-INFO.txt` hangi commit'ten çıktığını yazar. Kendin doğrula:

```bash
gh attestation verify <indirilen-dosya> --repo vahaponur/Ejder
```

## Kaynaktan derleme

macOS'ta gerekenler: macOS 11 veya üstü, Xcode Command Line Tools, CMake, Ninja.

```bash
./scripts/build.sh --test    # derler, birim testlerini çalıştırır
./scripts/install.sh         # kullanıcının plug-in klasörlerine kopyalar
./scripts/validate.sh        # pluginval + auval
```

Live'da görünmüyorsa: Ayarlar → Plug-Ins → "Rescan".

Windows (Visual Studio 2022 ve "C++ Clang tools" bileşeni) ve Linux (clang; paket listesi
[build.yml](.github/workflows/build.yml) içinde):

```bash
cmake -B build -A x64 -T ClangCL                                       # Windows
cmake -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++   # Linux
cmake --build build --config Release --parallel 4
```

**Bağımlılıklar** depoya dahil değildir:
- JUCE 8.0.15: `third_party/JUCE` klasöründe varsa oradaki kullanılır, yoksa CMake GitHub'dan indirir. Başka
  bir kopya için: `cmake … -DEJDER_JUCE_DIR=/yol/JUCE`.
- pluginval (isteğe bağlı, sadece doğrulama için): `third_party/pluginval/pluginval.app`, `/Applications` ya da
  `PLUGINVAL` ortam değişkeni.

## Ne var

| | |
|---|---|
| Bantlar | 1–6; crossover 6 / 12 / 24 / 48 dB/oct; **Minimum Phase** veya **Linear Phase** |
| Stiller (25) | Tube: Soft Triode, Warm Pentode, Hot Stack · Tape: Smooth, Hot, Worn · Iron: Console, Transformer, Op-Amp · Amp: Clean, Crunch, Lead · Clip: Soft Clip, Hard Clip, Diode, Fuzz · Fold: Foldback, Sine Fold, Rectify · Digital: Bit Crush, Decimate · Enhance: Exciter, Warmth · Broken: Sputter, Shred |
| Bant başına | Drive, Mix, Level, Feedback + frekansı, Dynamics (sol = gate, sağ = kompresör), Tone (bass / mid / treble / presence), Pan, Width, Solo / Mute / Bypass |
| Kalite | Eco (1x), Normal (2x), High (4x), Ultra (8x) oversampling |
| Modülasyon | 4 LFO (sine, triangle, saw up/down, square, S&H, drift; serbest veya tempoya kilitli), 2 envelope follower, 16 yönlendirme, 81 hedef |
| Genel | Input, Output, Mix, A/B, undo/redo, 18 fabrika preset'i |

### Gecikme (latency)

Host'a otomatik bildirilir; sadece crossover modu, kalite ve örnekleme hızına bağlıdır.

| Kalite | Minimum Phase | Linear Phase (44,1 / 48 kHz) |
|---|---|---|
| Eco (1x) | 0 | 2048 örnek |
| Normal (2x) | 71 örnek (~1,5 ms) | 2119 |
| High (4x) | 77 | 2125 |
| Ultra (8x) | 79 | 2127 |

88,2 / 96 kHz'de Linear Phase crossover 4096 örnek ekler.

## Kullanım

**Ekran**
- Bir bandın içine **çift tık**: bandı oradan ikiye böler.
- Crossover çizgisini **sürükle**: frekans (Shift = ince ayar). **Çift tık**: çizgiyi kaldırır. **Sağ tık**: menü (kaldır, frekansı yaz, modülasyon).
- Bant etiketindeki stil adına tık: stil menüsü. S / M / güç düğmeleri: solo, mute, bypass.
- Yatay tutamak: bandın seviyesi.

**Düğmeler**
- Dikey sürükle; **Shift** = ince; **çift tık** = varsayılan; değere tıklayıp yaz; fare tekerleği.
- **Sağ tık**: modülasyon ekle / derinliği düzenle / kaldır.
- Modüle edilen düğmede **Alt + sürükle**: son yönlendirmenin derinliği.

**Modülasyon paneli** (alttaki MODULATION)
- Bir kaynağın başlık satırını tutup herhangi bir düğmenin veya crossover çizgisinin üstüne **sürükle-bırak**: yönlendirme oluşur.
- SOURCES: 6 kaynak, canlı skoplarıyla. MATRIX: 16 yönlendirmenin listesi (kaynak, hedef, derinlik, sil).

**Presetler**: üst çubuktaki menü. Kendi presetlerin `~/Library/Audio/Presets/Vahap Labs/Ejder/` altına kaydedilir
(Windows: `%APPDATA%\Vahap Labs\Ejder\Presets`, Linux: `~/.config/Vahap Labs/Ejder/Presets`).

## Bilmen gerekenler

- **Drive %0 ve Feedback %0 iken bant tamamen temizdir** (bit bit aynı); stil devreden çıkar. Drive'ı sıfırdan
  ilk açtığında stilin kendi filtre karakteri de (amp kabini, tape başlığı…) devreye girer.
- **Eşikli stiller** (Soft/Hard Clip, Op-Amp, Foldback, Shred) giriş seviyesine bağlıdır: kısık malzemede
  drive'ın ilk yarısı az şey yapar. INPUT'u veya drive'ı aç.
- **Feedback** her drive ayarında aynı anlama gelir; %100'de uzun çınlar ama kendi kendine ötmez. İstisna:
  Bit Crush %100 feedback'te tutturduğu tonu bırakmayabilir.
- Bant sayısı, eğim, crossover modu veya kalite değişince ~13 ms'lik kısa bir geçiş duyulur (tık yok).
- Eco (1x) modda parlak malzemede aliasing duyulabilir; temiz üstler için High / Ultra.
- CPU (M4, 48 kHz, 512 buffer): 3 bant Normal ≈ %0,7 · 6 bant High ≈ %2,9 · 6 bant Ultra + feedback ≈ %6.

## Doğrulama durumu

- 43 birim testi (crossover, oversampling, stiller, bant işleme, modülasyon, motor), sanitizer'lar temiz.
- Plugin katmanı öz-testi 26/26; pluginval (en sıkı seviye) VST3 ve AU; `auval` geçiyor.
- Sayısal ölçümler: nötr ayarda bit-şeffaf, gecikme tam, seviye telafisi analog stillerde ±0,16 dB,
  aliasing her kalite adımında en az 10 dB düşüyor.
- **GitHub Actions** her değişiklikte macOS (Apple Silicon ve Intel), Windows ve Linux'ta derler, birim
  testlerini, plugin katmanı öz-testini ve pluginval'i çalıştırır; macOS'ta ayrıca `auval`.
- **Windows ve Linux sürümleri yenidir:** otomatik testlerden geçer, gerçek bir DAW'da henüz denenmedi. Apple'ın
  Accelerate kütüphanesi yerine `core/portable` kullanılır: aynı sonuç (float hassasiyetinde), biraz daha çok CPU.
  Yukarıdaki CPU ve doğruluk sayıları Mac'te ölçüldü.
- **Kulakla test edilmedi.** Stillerin karakteri ölçümle (harmonik bozulma eğrileri, frekans yanıtı, seviye)
  ayarlandı; son söz senin kulağında.

## Proje yapısı

```
core/      JUCE'suz DSP kütüphanesi (namespace ejder) + testler
plugin/    JUCE işlemci ve arayüz, fabrika presetleri (plugin/Assets)
tools/     komut satırı araçları: snapshot (arayüzü PNG'ye çizer), processor_check
docs/      ARCHITECTURE.md — tasarım ve şartname
scripts/   build / install / validate / package (GitHub Actions da aynı package.sh'i kullanır)
```

## Lisans

Copyright (C) 2026-2027 Vahap Labs

Ejder özgür yazılımdır: [GNU Affero General Public License v3.0](LICENSE) (yalnızca 3. sürüm) koşullarıyla
kullanabilir, değiştirebilir ve dağıtabilirsin. Hiçbir garanti verilmez.

Plugin [JUCE](https://juce.com) ile yapılmıştır; JUCE burada AGPLv3 altında kullanılır. JUCE ile gelen VST3 SDK
MIT lisanslıdır.
