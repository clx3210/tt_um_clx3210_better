<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

This project is a deterministic hardware **Covert DSSS/FHSS Baseband Scrambler, Sliding Correlator, and Autonomous SX1262 SPI Frequency-Hopping Controller** targeting a single `1x1` Tiny Tapeout GF180MCU tile at **25 MHz**.

Commercial LoRa transceivers (SX1262 / SX1276) produce unmistakable diagonal chirp signatures on an SDR waterfall. By placing the radio into **Continuous Direct FSK Mode** (`DIO2` direct modulation), this ASIC replaces predictable chirps with cryptographically non-linear Direct-Sequence Spread Spectrum (DSSS) + fast Frequency-Hopping Spread Spectrum (FHSS):

1. **80-Bit Grain-Style NLFSR + LFSR Keystream Engine:**
   - Combines a 40-bit maximal-length LFSR (`x^40 + x^21 + x^19 + x^2 + 1`, with all-zero lockup guard) and a 40-bit Non-Linear Feedback Shift Register (quadratic & cubic feedback terms) through a non-linear output filter `h(x)` resistant to linear/Berlekamp-Massey recovery.
   - **Volatile Ephemeral Key Loader:** At boot, an external MCU shifts an 80-bit session key into `{nlfsr, lfsr}` using `KEY_LOAD`, `KEY_CLK`, and `KEY_DATA`. Once loaded, the key continuously mutates and is never readable externally.
2. **TX DSSS Scrambler (`MODE_RX = 0`):**
   - XORs slow payload bits (`DATA_IN`) with the high-speed non-linear chip stream (`RATE_SEL`: `/16`, `/32`, `/64`, or `/256` of `clk`) and outputs the spread bitstream on `DIO2_TX` (`uo_out[0]`).
   - Supports **128 chips/bit (21 dB processing gain)** (`SF_SEL = 0`) and **1024 chips/bit (30 dB processing gain)** (`SF_SEL = 1`), with a symbol strobe on `SYM_CLK` (`uo_out[3]`).
3. **RX 1-Bit Sliding Correlator & Auto-Acquisition (`MODE_RX = 1`):**
   - Integrates signed 1-bit correlation between the demodulated `DIO2` input (`DATA_IN`) and the local NLFSR sequence over each symbol window.
   - Outputs the recovered payload bit (`RX_DATA`) and lock flag (`RX_LOCK`) at each symbol boundary, tolerating heavy noise and narrowband jamming.
   - When unlocked and `AUTO_ACQ = 1`, automatically slips phase by 1 chip per symbol window until synchronized (or manually via `PHASE_SLIP`).
4. **Autonomous SX1262 SPI Frequency Hopper (`HOP_EN = 1`):**
   - On every symbol boundary (or manual trigger), autonomously transmits a 5-byte SPI Mode-0 `SetRfFrequency` (`0x86`) burst at `clk/4` (6.25 MHz) on `SPI_NSS`, `SPI_SCK`, `SPI_MOSI`.
   - Hops across **16 pseudo-random 915 MHz ISM channels** (`915.00`–`918.75 MHz` in exact 250 kHz steps: `0x39300000` + `hop_ch * 0x00040000`), exposing the active channel on `uo_out[7:4]`.

## How to test

1. Supply a **25 MHz** clock and release reset (`rst_n = 1`).
2. *(Optional)* Load an 80-bit ephemeral session key by holding `KEY_LOAD = 1` (`uio_in[0]`) and clocking 80 bits on `KEY_CLK` (`uio_in[1]`) / `KEY_DATA` (`uio_in[2]`), then set `KEY_LOAD = 0`.
3. **TX Mode:** Set `MODE_RX = 0`, `RUN_EN = 1`, `HOP_EN = 1`, feed payload bits on `DATA_IN` (`ui_in[0]`) synchronized to `SYM_CLK` (`uo_out[3]`), and observe the chipped bitstream on `DIO2_TX` (`uo_out[0]`) and 40-bit SX1262 SPI hop bursts on `uio_out[6:4]`.
4. **RX Mode:** Load the identical 80-bit key on a second tile, set `MODE_RX = 1`, `RUN_EN = 1`, `AUTO_ACQ = 1`, feed the demodulated bitstream into `DATA_IN`, and verify `RX_LOCK = 1` (`uo_out[2]`) and recovered payload on `RX_DATA` (`uo_out[1]`).

## External hardware

- Host MCU (e.g. RP2040 / ESP32) for ephemeral 80-bit key loading and payload framing
- Semtech **SX1262** (or SX1276) LoRa transceiver configured in Continuous Direct FSK mode, wired to `DIO2_TX` / `DATA_IN` and `SPI_NSS` / `SPI_SCK` / `SPI_MOSI`
