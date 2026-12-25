# NoDroneID

**Receive-only, modemless DJI OcuSync / DroneID 2.4 GHz OFDM + 3GPP LTE Turbo receiver on a bare ESP32-S3.**

No external SDR, no DJI hardware, no transmit code linked (`no_tx.cmake` post-build symbol guard).

## Why This Matters

Prior lightweight DJI DroneID decoders (including NDSS 2023 `RUB-SysSec/DroneSecurity`'s `qpsk.py`) extract only the systematic bits and discard the parity streams. **NoDroneID** implements the complete verified 3GPP TS 36.212 Rate-1/3 LTE Turbo pipeline on a bare ESP32-S3 with zero heap in the DSP path and **208 B max Xtensa stack frame**.

## Verified DJI OcuSync / DroneID PHY + LTE Turbo Parameters

Verified **7,200 / 7,200 (100.000% bit-for-bit)** against the real over-the-air DJI Mini 2 capture (`samples/mini2_sm`, burst 7) from `RUB-SysSec/DroneSecurity`:

| Parameter | Value |
|---|---|
| Air Sample Rate | 15.36 MS/s (on-the-fly `25/24` resampler from ESP32-S3 16.0 MS/s) |
| FFT / Subcarriers | `NFFT = 1024`, `NCARRIERS = 601` (DC nulled → 600 data subcarriers) |
| Symbols | 9 OFDM symbols, `CP = [80, 72, 72, 72, 72, 72, 72, 72, 80]` (~0.64 ms) |
| Sync & Reference | Sym 0: LTE Gold (`seed=0x12345678`); Sym 3: `ZC(u=600)`; Sym 5: `ZC(u=147)` (freq-domain) |
| Coded Payload | Syms `{1,2,4,6,7,8}` → `7,200` bits scrambled by `gold(1600, 7200, 0x12345678)` |
| LTE Turbo Code | `K = 1408`, `D = 1412`, `K_pi = 1440` (`R=45, C=32, N_D=28`), RSC `(13, 15)_8` |
| QPP Interleaver | `f1 = 43`, `f2 = 88` (`pi(i) = (43*i + 88*i^2) mod 1408`) |
| Rate Matching | `v0/v1` standard, `v2` `+1 mod K_pi` shift, `<NULL>` dropped → `N_cb = 4236`, `k0 = 88` |
| Integrity | DJI CRC-16 (`poly=0x1021`, `init=0x3692`, reflected) over 89-byte DUML payload |

## Architecture (Zero Heap, Zero `.bss`, `< 210 B` Stack)

- `main/droneid/droneid_tables.{h,c}`: ZC `u=600/147`, constant-space LTE Gold PRNG, QPP interleaver, 3GPP sub-block permuter, DJI CRC-16, 91-byte DUML parser & model table.
- `main/droneid/droneid_phy.{h,c}`:
  - Multi-symbol CP autocorrelation burst detector + FFO estimator.
  - 1024-pt IFFT ZC `u=600` matched filter (**+27.8 dB timing gain**, `< 0.05`-sample parabolic precision).
  - 9-tap frequency-domain `H[k]` smoother + residual FFO derotation around midpoint symbol 4.
  - MRC QPSK soft-LLR demapping + Symbol-0 Gold 4-quadrant phase ranking.
  - 1.70× circular-buffer soft Chase combining + fast systematic CRC-16 path.
  - Fallback sliding-window (`W=64, L=32`) **Max-Log-MAP BCJR** iterative LTE Turbo decoder (max 6 iterations, early exit on CRC-16 pass).
  - Workspace (`droneid_compact_ws_t`): `42,208 B` with union-shared OFDM / FEC buffers.
- Host-only RF synthesizer (`#ifndef DRONEID_RX_ONLY`) verified absent from Xtensa object files.

## Verification Results

### Host Test Suite (`cc -std=c11 -O2 -Wall -Wextra -Werror`)
- Unit tests: **PASS** (DUML unpack, QPP bijection, 4,236-bit circular-buffer map, 1024-pt FFT round-trip).
- Synthetic RF E2E (16 MS/s 11-bit IQ, CFO, phase rotation, off-DC IF):
  - `clean_dc` (20.8 dB): `ok=1`, Chase, `g0err=0`, `zc3=0.99`, `zc5=0.99`
  - `20dB_cfo_ph` (+3.2 kHz CFO): `ok=1`, Chase, `g0err=0`, `ffo=3198 Hz`
  - `10dB_rot90` (−4.1 kHz CFO): `ok=1`, Chase, `g0err=11`, `zc3=0.93`
  - `5dB_rot180` (+2.5 kHz CFO): `ok=1`, Turbo `it=1`, `zc3=0.83`
  - `2dB_turbo_rot` (−1.8 kHz CFO): `ok=1`, Turbo `it=1`, `zc3=0.73`
  - `0dB_turbo` (+1.5 kHz CFO): `ok=1`, Turbo `it=2`, `zc3=0.65`
  - `if2m_10dB` (+2.0 MHz IF): `ok=1`, Turbo `it=1`, `zc3=0.92`
  - Turbo FEC rescue @ ~−1.5 dB: **11/20 rescued** where Chase-only failed.
- **Real Over-the-Air DJI Mini 2 Capture (`mini2_sm`, resampled to 16.0 MS/s, 11-bit signed int IQ)**:
  - DC-centered: `ok=1`, `zc3=0.992`, `zc5=0.992`, `g0err=0/1200`, `snr=21.5 dB`, `serial="SysSecWasHere "`, `type=Mini 2`, `seq=804`
  - `+2.0 MHz` IF offset: `ok=1`, `zc3=0.981`, `zc5=0.981`, `g0err=0/1200`, `seq=804`
  - + AWGN (`sigma=225`): **Chase-only `0/20` → Turbo BCJR `18/20` (18/20 real OTA packets rescued!)**
- Delta #27 fault injections: **5/5 PASS** (corrupt CRC, NULL/truncated, zeros, pure noise, clipping garbage).

### Xtensa ESP32-S3 Audit (`-Os -DDRONEID_RX_ONLY -Wall -Wextra -Werror -fstack-usage`)
- Max stack frame: **`208 B`** (`bcjr_siso_sliding`), `192 B` (`droneid_rx_decode_16m`), `128 B` (`droneid_turbo_decode`).
- Forbidden symbols (`synth` / `encode` / `malloc` / `calloc` / `free`): **NONE**.
- Standalone ESP-IDF v6.1.1 build: `nodroneid.bin` **`0x37760` (`227,168 B`)**, `94%` free in 4 MB app partition, `no_tx.cmake` **PASS** (zero TX symbols).

## Build & Run

```bash
source /path/to/esp-idf-v6.1.1/export.sh
idf.py set-target esp32s3
idf.py build
```

Serial CLI commands: `scan`, `freq <2400..2484> [bursts]`, `stats`, `help`.

## License

AGPL-3.0-or-later (matching `esp_sdr` / `NoLoRa-2.4`).
