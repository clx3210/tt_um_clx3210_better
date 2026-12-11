<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

This project is an **NES-Class 4-Channel Stereo Chiptune Synthesizer** controlled over **UART** (with a built-in standalone demo song loop and live 7-segment VU meter) running at **25 MHz** on a `1x1` Tiny Tapeout tile.

- **4 Simultaneous Hardware Sound Channels:**
  - **Ch 0 (`Pulse 1`):** Variable duty cycle (`12.5%`, `25%`, `50%`, `75%`), 4-bit volume, and hardware auto-decay envelope (panned 75% Left in stereo mode).
  - **Ch 1 (`Pulse 2`):** Variable duty cycle, 4-bit volume, and auto-decay envelope (panned 75% Right in stereo mode).
  - **Ch 2 (`Triangle Bass`):** Smooth 4-bit triangle wave with shift-based volume attenuation and auto-decay (centered).
  - **Ch 3 (`LFSR Noise Drums`):** 15-bit white-noise / 7-bit metallic percussion generator with 16 rate settings and auto-decay (centered).
- **12-TET Musical Tuning:** A single time-multiplexed 12-semitone lookup table + octave shifter provides accurate equal-temperament tuning across 8 octaves (`C0`–`B7`).
- **True Stereo 1-Bit Delta-Sigma Audio DACs:** Oversampled at 25 MHz on `uio_out[7]` (**Left/Mono**, standard Tiny Tapeout Audio PMOD pin) and `uio_out[6]` (**Right**).
- **UART Control (`ui_in[0]`):** Standard 8N1 UART at **115,200 baud** (`ui_in[1]=0`) or **31,250 baud** (`ui_in[1]=1`), using a self-framing 2-byte register protocol (`0x80 | reg`, `0x00 | data`).
- **Dual-Mode Switch (`uio_in[0] = UART_MODE`):**
  - **`UART_MODE = 0` (Chiptune Synth Mode):** 4-channel stereo synth playable either via UART commands on `ui_in[0]` or via the built-in 16-step demo loop (`ui_in[2] = 1`); `uo_out[6:0]` displays a live volume VU meter.
  - **`UART_MODE = 1` (Standalone Bidirectional UART Transceiver):** Independent 8N1 UART `RX` (`ui_in[0]`) + `TX` (`uio_out[4]`) at 115,200 or 31,250 baud. Received bytes latch directly onto `uo_out[7:0]`. Set `ui_in[2] = 1` for automatic hardware echo (`RX → TX`), or pulse `uio_in[1]` (`TX_SEND`) to transmit `{3'b010, ui_in[7:3]}` (printable ASCII `0x40..0x5F`) without affecting synth registers.

## How to test

1. Supply a **25 MHz** clock and release reset (`rst_n = 1`).
2. **Quick Demo:** Set `ui_in[2] = 1` (`DEMO_EN`) and listen on `uio_out[7]` (Audio PMOD) while watching the VU meter on `uo_out[6:0]`. Toggle `ui_in[3..6]` to mute individual channels and `ui_in[7]` for stereo panning.
3. **UART Control:** Set `ui_in[2] = 0` and send 2-byte commands at `115,200` baud 8N1 to `ui_in[0]` (see `test/synth_ctrl.py` for register helpers):
   - Example — play **A4 (`0x49`)** on Pulse 1 at volume 15, 50% duty: send `[0x80, 0x49, 0x81, 0x4F]`.

## External hardware

- [Tiny Tapeout Audio PMOD](https://github.com/MichaelBell/tt-audio-pmod) connected to `uio_out[7]` (or a simple 1 kΩ + 100 nF RC low-pass filter to a 3.5 mm jack; add a second RC filter on `uio_out[6]` for stereo).
- Optional USB-to-UART adapter (or the demo board's onboard RP2040) connected to `ui_in[0]` for live PC/Python playback.
