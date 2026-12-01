# KAT for the M5Stack Cardputer-ADV

A standalone, handheld port of **KAT (Keyfob Analysis Toolkit)** to the
**M5Stack Cardputer-ADV (ESP32-S3)** with an external CC1101 Sub-GHz radio.
It runs KAT's real decoder + encoder engine as `no_std` ESP32-S3 firmware and
reproduces KAT's terminal look and controls on the Cardputer's LCD + keyboard.

---

## Credit — this is a port of KAT by .kara (KaraZajac)

All of the protocol intelligence here — the 155 decoders, the encoders, the
keystore and the protocol metadata — is **KAT**, created by **.kara (KaraZajac)**:

- **Upstream project:** https://github.com/KaraZajac/KAT
- **Website (a page per protocol):** https://kat.karazajac.io

This repository is an independent, derivative **port** of KAT to ESP32-S3
hardware. It is **not** affiliated with or endorsed by the KAT author. KAT is
licensed **BSD-3-Clause**; this port keeps that license and the original
copyright notice (see [`LICENSE`](LICENSE)). If you find this useful, please
star and support the upstream **[KAT](https://github.com/KaraZajac/KAT)** first.

---

## What it does

- **Receive & decode** Sub-GHz car-key / gate / garage / sensor remotes live,
  via a CC1101 (async-serial RX, pulses captured by the ESP32-S3 RMT) → KAT's
  `ProtocolRegistry` (155 protocols) → the Captures list.
- **Transmit** (where KAT can encode): re-send, send-next-rolling-code, and the
  protocol's named buttons (Lock / Unlock / Trunk / Panic, from KAT's info
  table). 116 protocols have working encoders.
- **Freq Scan** — RSSI sweep across the common bands to find a remote's band.
- **Auto AM/FM** — carrier-aware modulation sweep so a held remote is caught
  whatever its modulation (one CC1101 can only demodulate one scheme at a time).
- KAT-style UI: cyan selection highlight, a Captures list + detail panel, a
  Status bar, and modal overlays — driven by the Cardputer keyboard.

## Hardware

- **M5Stack Cardputer-ADV** (ESP32-S3).
- A **CC1101** Sub-GHz radio. The firmware **auto-detects** two boards at boot
  (they share the SPI bus SCK `GPIO40` / MOSI `GPIO14` / MISO `GPIO39`):

  | Board | CC1101 CS | GDO0 | Band switch |
  |---|---|---|---|
  | **Hydra RF module** | `GPIO13` | `GPIO5` | — |
  | **M5Stack "CAP CC1101 & NFC"** (SKU U219) | `GPIO5` | `GPIO15` | `RF_SW0` = `GPIO13` |

  The detected board is shown on the boot splash (`Hydra` / `M5CAP` / `none`).

  **M5 CAP HAT notes:** it's driven on the **433 MHz** band (`RF_SW0`=high); its
  `RF_SW1` isn't wired to an MCU GPIO, so other bands (315/868) aren't guaranteed.
  The HAT's ST25R3916 **NFC** chip is not used (KAT is Sub-GHz only). If the HAT
  isn't detected, its undocumented `POWER_EN` line may need asserting — open an
  issue and we'll trace it from the schematic.
- ST7789 LCD on SPI2, TCA8418 keyboard on I2C0.

## Flash it (ready-to-flash image)

A merged 4 MB image is in the repo: **[`kat-adv-esp32s3.bin`](kat-adv-esp32s3.bin)**
(bootloader + partition table + app, written at `0x0`). SHA-256 in
[`kat-adv-esp32s3.bin.sha256`](kat-adv-esp32s3.bin.sha256).

With [esptool](https://github.com/espressif/esptool):

```sh
esptool --chip esp32s3 -p <PORT> -b 460800 \
  --before default_reset --after hard_reset \
  write_flash 0x0 kat-adv-esp32s3.bin
```

(`<PORT>` is e.g. `COM14` on Windows or `/dev/ttyACM0` on Linux.)

## Controls

`j` / `k` move · `Enter` actions (Transmit / details) · `a` details ·
`r` receive on/off · `f` frequency scan · `/` filter · `s` sort ·
`Tab` radio settings · `t` TX test tone · `` ` `` = Esc / back · `?` help.

## Build from source

The firmware builds with the Espressif Rust (`esp`) toolchain on Linux/WSL
(needs a host C toolchain for `-Zbuild-std`):

```sh
# in kat-adv/  (target + build-std + linker come from .cargo/config.toml)
cargo +esp build --release
espflash save-image --chip esp32s3 --merge --flash-size 4mb \
  target/xtensa-esp32s3-none-elf/release/kat-adv kat-adv-esp32s3.bin
```

- `kat-core/` — KAT's decoder/encoder engine, lifted to `no_std` + `alloc`.
- `kat-adv/`  — the ESP32-S3 firmware (CC1101 driver, ST7789 UI, TCA8418 keyboard).

## Legal / authorized use only

Inherited from KAT, and it matters:

> **Use only on systems and vehicles you own or have explicit, written
> permission to test.** Capturing, decoding or transmitting keyfob and
> vehicle-access signals without authorization may be illegal in your
> jurisdiction (computer-misuse, unauthorized-access or radio regulations). You
> are solely responsible for complying with all applicable laws. This is for
> security research, authorized testing and education. No warranty; the authors
> and contributors assume no liability for misuse or damage.

Transmitting also has to respect your local radio regulations (frequencies,
power, duty cycle).

## License

**BSD-3-Clause**, the same as upstream KAT — see [`LICENSE`](LICENSE). Original
work © 2026 .kara (KaraZajac); this port retains that notice.
