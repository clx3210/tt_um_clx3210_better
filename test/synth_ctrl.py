"""
Python UART Controller & Note Helper for the 4-Channel Stereo Chiptune Synth.

Protocol (8N1 UART, 115,200 baud default or 31,250 baud when BAUD_SEL=1):
  - Byte 1: 0x80 | (reg_addr & 0x0F)   (command / register select)
  - Byte 2: data & 0x7F                (7-bit register value)

Register Map:
  0: Ch0 (Pulse 1) Note    {octave[2:0], semitone[3:0]} (0 = off)
  1: Ch0 (Pulse 1) Ctrl    {duty[1:0], decay_en, vol[3:0]}
  2: Ch1 (Pulse 2) Note
  3: Ch1 (Pulse 2) Ctrl    {duty[1:0], decay_en, vol[3:0]}
  4: Ch2 (Triangle) Note
  5: Ch2 (Triangle) Ctrl   {00, decay_en, vol[3:0]}
  6: Ch3 (Noise) Rate      {00, short_mode, rate[3:0]}
  7: Ch3 (Noise) Ctrl      {00, decay_en, vol[3:0]}
  8: Master Decay Speed    {0000, speed[2:0]} (0=fastest, 3=slowest)
"""

from typing import List

SEMITONES = {
    "C": 0, "C#": 1, "Db": 1, "D": 2, "D#": 3, "Eb": 3,
    "E": 4, "F": 5, "F#": 6, "Gb": 6, "G": 7, "G#": 8,
    "Ab": 8, "A": 9, "A#": 10, "Bb": 10, "B": 11,
}

REG_CH0_NOTE = 0
REG_CH0_CTRL = 1
REG_CH1_NOTE = 2
REG_CH1_CTRL = 3
REG_CH2_NOTE = 4
REG_CH2_CTRL = 5
REG_CH3_RATE = 6
REG_CH3_CTRL = 7
REG_DECAY_SPEED = 8

DUTY_12_5 = 0
DUTY_25 = 1
DUTY_50 = 2
DUTY_75 = 3


def note_code(name: str) -> int:
    """Convert a note name like 'A4', 'C#5', 'G3', or 'OFF' to 7-bit chip code."""
    if name.upper() in ("OFF", "REST", ""):
        return 0
    octave = int(name[-1])
    semi = SEMITONES[name[:-1]]
    assert 0 <= octave <= 7, f"Octave out of range: {octave}"
    return (octave << 4) | semi


def expected_freq_hz(code: int, clk_hz: float = 25_000_000.0) -> float:
    """Compute exact hardware output frequency (Hz) for a 7-bit note code."""
    if code == 0:
        return 0.0
    base = [702, 744, 788, 835, 885, 937, 993, 1052, 1115, 1181, 1251, 1326]
    oct_v = (code >> 4) & 0x7
    semi = code & 0xF
    if semi >= 12:
        return 0.0
    inc = base[semi] >> (7 - oct_v)
    fs = clk_hz / 1024.0
    return inc * fs / 8192.0


def reg_write_bytes(reg: int, val: int) -> List[int]:
    """Encode a 2-byte self-framing UART register write."""
    return [0x80 | (reg & 0x0F), val & 0x7F]


def pulse_ctrl(vol: int, duty: int = DUTY_50, decay: bool = False) -> int:
    return ((duty & 0x3) << 5) | ((1 if decay else 0) << 4) | (vol & 0xF)


def simple_ctrl(vol: int, decay: bool = False) -> int:
    return ((1 if decay else 0) << 4) | (vol & 0xF)


def noise_rate(rate: int, short_mode: bool = False) -> int:
    return ((1 if short_mode else 0) << 4) | (rate & 0xF)
