# SPDX-FileCopyrightText: © 2024 Tiny Tapeout
# SPDX-License-Identifier: Apache-2.0

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

from synth_ctrl import (
    DUTY_50,
    REG_CH0_CTRL,
    REG_CH0_NOTE,
    REG_CH1_CTRL,
    REG_CH1_NOTE,
    REG_CH2_CTRL,
    REG_CH2_NOTE,
    REG_CH3_CTRL,
    REG_CH3_RATE,
    REG_DECAY_SPEED,
    noise_rate,
    note_code,
    pulse_ctrl,
    reg_write_bytes,
    simple_ctrl,
)


def make_ui_in(
    uart_rx=1,
    baud_sel=0,
    demo_en=0,
    mute0=0,
    mute1=0,
    mute2=0,
    mute3=0,
    stereo_en=0,
):
    return (
        ((uart_rx & 1) << 0)
        | ((baud_sel & 1) << 1)
        | ((demo_en & 1) << 2)
        | ((mute0 & 1) << 3)
        | ((mute1 & 1) << 4)
        | ((mute2 & 1) << 5)
        | ((mute3 & 1) << 6)
        | ((stereo_en & 1) << 7)
    )


async def reset_chip(dut):
    dut.ena.value = 1
    dut.ui_in.value = make_ui_in(uart_rx=1)
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)


async def send_uart_byte(dut, byte, baud_sel=0, stereo_en=0):
    """Send 1 byte 8N1 on ui_in[0] (217 clks/bit @ 115200, 800 clks/bit @ 31250)."""
    bit_clks = 800 if baud_sel else 217
    # Start bit (0)
    dut.ui_in.value = make_ui_in(uart_rx=0, baud_sel=baud_sel, stereo_en=stereo_en)
    await ClockCycles(dut.clk, bit_clks)
    # 8 data bits LSB-first
    for i in range(8):
        b = (byte >> i) & 1
        dut.ui_in.value = make_ui_in(uart_rx=b, baud_sel=baud_sel, stereo_en=stereo_en)
        await ClockCycles(dut.clk, bit_clks)
    # Stop bit (1) + 1 idle bit
    dut.ui_in.value = make_ui_in(uart_rx=1, baud_sel=baud_sel, stereo_en=stereo_en)
    await ClockCycles(dut.clk, bit_clks * 2)


async def write_reg(dut, reg, val, baud_sel=0, stereo_en=0):
    for b in reg_write_bytes(reg, val):
        await send_uart_byte(dut, b, baud_sel=baud_sel, stereo_en=stereo_en)


async def measure_dac(dut, cycles=20000):
    """Measure average 1-bit Delta-Sigma density on AUDIO_L (uio[7]) and AUDIO_R (uio[6])."""
    ones_l = 0
    ones_r = 0
    max_vu = 0
    for _ in range(cycles):
        await RisingEdge(dut.clk)
        uio = int(dut.uio_out.value)
        ones_l += (uio >> 7) & 1
        ones_r += (uio >> 6) & 1
        vu = int(dut.uo_out.value) & 0x7F
        if vu > max_vu:
            max_vu = vu
    return ones_l / cycles, ones_r / cycles, max_vu


@cocotb.test()
async def test_reset_and_silence(dut):
    """Verify pin directions and silent output after reset."""
    clock = Clock(dut.clk, 40, unit="ns")  # 25 MHz
    cocotb.start_soon(clock.start())
    await reset_chip(dut)

    assert int(dut.uio_oe.value) == 0b1111_0000
    avg_l, avg_r, max_vu = await measure_dac(dut, cycles=1000)
    assert avg_l == 0.0 and avg_r == 0.0 and max_vu == 0


@cocotb.test()
async def test_uart_115200_pulse_mono_stereo_mute(dut):
    """Test 115,200 baud UART RX, Ch0 Pulse, mono/stereo panning, and mute."""
    clock = Clock(dut.clk, 40, unit="ns")
    cocotb.start_soon(clock.start())
    await reset_chip(dut)

    # Play C7 (2093 Hz) on Ch0, 50% duty, vol=15, no decay
    await write_reg(dut, REG_CH0_NOTE, note_code("C7"))
    await write_reg(dut, REG_CH0_CTRL, pulse_ctrl(15, duty=DUTY_50, decay=False))

    # UART_ACT LED (uio_out[5]) should be high immediately after UART bytes
    assert ((int(dut.uio_out.value) >> 5) & 1) == 1

    # Mono mode: L and R must be identical (~50% duty * 60/256 ≈ 0.117)
    avg_l, avg_r, max_vu = await measure_dac(dut, cycles=24000)
    assert abs(avg_l - avg_r) < 0.005, f"Mono L/R mismatch: {avg_l} vs {avg_r}"
    assert 0.08 < avg_l < 0.16, f"Unexpected mono pulse level: {avg_l}"
    assert max_vu > 0, "Expected VU meter activity"

    # Stereo mode: Ch0 is panned 6x Left vs 2x Right (~3:1 ratio!)
    dut.ui_in.value = make_ui_in(uart_rx=1, stereo_en=1)
    avg_l, avg_r, _ = await measure_dac(dut, cycles=24000)
    assert avg_l > avg_r * 2.5, f"Expected Ch0 panned Left (3:1), got L={avg_l}, R={avg_r}"

    # Mute Ch0 -> silence
    dut.ui_in.value = make_ui_in(uart_rx=1, mute0=1, stereo_en=1)
    await ClockCycles(dut.clk, 10)
    avg_l, avg_r, _ = await measure_dac(dut, cycles=2000)
    assert avg_l == 0.0 and avg_r == 0.0


@cocotb.test()
async def test_uart_31250_baud_and_ch1_right_pan(dut):
    """Test 31,250 baud UART mode and Ch1 Right-biased stereo panning."""
    clock = Clock(dut.clk, 40, unit="ns")
    cocotb.start_soon(clock.start())
    await reset_chip(dut)

    await write_reg(dut, REG_CH1_NOTE, note_code("E7"), baud_sel=1, stereo_en=1)
    await write_reg(dut, REG_CH1_CTRL, pulse_ctrl(15, duty=DUTY_50), baud_sel=1, stereo_en=1)

    avg_l, avg_r, _ = await measure_dac(dut, cycles=24000)
    assert avg_r > avg_l * 2.5, f"Expected Ch1 panned Right (1:3), got L={avg_l}, R={avg_r}"


@cocotb.test()
async def test_triangle_bass_and_lfsr_noise(dut):
    """Test Ch2 Triangle wave and Ch3 LFSR noise percussion via UART."""
    clock = Clock(dut.clk, 40, unit="ns")
    cocotb.start_soon(clock.start())
    await reset_chip(dut)

    # Triangle C7 at full volume (centered in stereo)
    await write_reg(dut, REG_CH2_NOTE, note_code("C7"), stereo_en=1)
    await write_reg(dut, REG_CH2_CTRL, simple_ctrl(15), stereo_en=1)
    avg_l, avg_r, max_vu = await measure_dac(dut, cycles=24000)
    assert abs(avg_l - avg_r) < 0.005, "Triangle bass should be centered"
    assert 0.08 < avg_l < 0.16, f"Unexpected triangle level: {avg_l}"
    assert max_vu > 0

    # Turn off Triangle, enable LFSR noise percussion (rate=0, vol=15)
    await write_reg(dut, REG_CH2_NOTE, 0, stereo_en=1)
    await write_reg(dut, REG_CH3_RATE, noise_rate(0, short_mode=False), stereo_en=1)
    await write_reg(dut, REG_CH3_CTRL, simple_ctrl(15), stereo_en=1)
    avg_l, avg_r, max_vu = await measure_dac(dut, cycles=24000)
    assert abs(avg_l - avg_r) < 0.005, "Noise drums should be centered"
    assert 0.06 < avg_l < 0.18, f"Unexpected noise level: {avg_l}"
    assert max_vu > 0


@cocotb.test()
async def test_auto_decay_envelope(dut):
    """Verify hardware auto-decay envelope reduces channel amplitude over time."""
    clock = Clock(dut.clk, 40, unit="ns")
    cocotb.start_soon(clock.start())
    await reset_chip(dut)

    # Set fastest decay speed (0) and trigger Ch0 with decay=1, vol=15
    await write_reg(dut, REG_DECAY_SPEED, 0)
    await write_reg(dut, REG_CH0_NOTE, note_code("C7"))
    await write_reg(dut, REG_CH0_CTRL, pulse_ctrl(15, duty=DUTY_50, decay=True))

    early_l, _, _ = await measure_dac(dut, cycles=24000)
    # Wait ~550k cycles (~4 envelope ticks at 190 Hz: vol drops 15 -> 11)
    await ClockCycles(dut.clk, 550000)
    later_l, _, _ = await measure_dac(dut, cycles=24000)
    assert later_l < early_l * 0.85, f"Expected decay: early={early_l}, later={later_l}"


@cocotb.test()
async def test_demo_mode_standalone(dut):
    """Verify standalone DEMO_EN switch immediately plays all channels & drives VU meter."""
    clock = Clock(dut.clk, 40, unit="ns")
    cocotb.start_soon(clock.start())
    await reset_chip(dut)

    dut.ui_in.value = make_ui_in(uart_rx=1, demo_en=1, stereo_en=1)
    avg_l, avg_r, max_vu = await measure_dac(dut, cycles=24000)
    assert avg_l > 0.15 and avg_r > 0.15, f"Demo audio too quiet: L={avg_l}, R={avg_r}"
    assert max_vu >= 0b0001111, f"Expected strong VU meter in demo mode, got {max_vu:07b}"


async def recv_uart_tx_byte(dut, baud_sel=0, timeout_clks=4000):
    """Capture 1 8N1 byte transmitted on uio_out[4] (UART_TX)."""
    bit_clks = 800 if baud_sel else 217
    # Wait for start bit (falling edge to 0)
    for _ in range(timeout_clks):
        await RisingEdge(dut.clk)
        if ((int(dut.uio_out.value) >> 4) & 1) == 0:
            break
    else:
        raise AssertionError("Timed out waiting for UART_TX start bit")

    # Sample at midpoint of each data bit
    await ClockCycles(dut.clk, bit_clks + bit_clks // 2)
    val = 0
    for i in range(8):
        bit = (int(dut.uio_out.value) >> 4) & 1
        val |= bit << i
        await ClockCycles(dut.clk, bit_clks)
    # Verify stop bit is high
    assert ((int(dut.uio_out.value) >> 4) & 1) == 1, "UART_TX stop bit was not high"
    return val


@cocotb.test()
async def test_standalone_uart_rx_and_echo_tx(dut):
    """Test UART_MODE=1 standalone RX -> uo_out latch and auto-echo UART_TX."""
    clock = Clock(dut.clk, 40, unit="ns")
    cocotb.start_soon(clock.start())
    await reset_chip(dut)

    # Enable UART_MODE=1 (uio_in[0]=1) + TX_ECHO=1 (ui_in[2]=1)
    dut.uio_in.value = 0b01
    dut.ui_in.value = make_ui_in(uart_rx=1, demo_en=1)
    await ClockCycles(dut.clk, 5)
    assert ((int(dut.uio_out.value) >> 4) & 1) == 1, "UART_TX must idle high"

    # Send 0x5A ('Z') on UART_RX and simultaneously capture echo on UART_TX
    test_byte = 0x5A
    bit_clks = 217
    dut.ui_in.value = make_ui_in(uart_rx=0, demo_en=1)
    await ClockCycles(dut.clk, bit_clks)
    for i in range(8):
        dut.ui_in.value = make_ui_in(uart_rx=(test_byte >> i) & 1, demo_en=1)
        await ClockCycles(dut.clk, bit_clks)
    dut.ui_in.value = make_ui_in(uart_rx=1, demo_en=1)

    echoed = await recv_uart_tx_byte(dut, baud_sel=0)
    assert echoed == test_byte, f"Echo mismatch: expected 0x{test_byte:02X}, got 0x{echoed:02X}"
    assert int(dut.uo_out.value) == test_byte, f"uo_out latch mismatch: 0x{int(dut.uo_out.value):02X}"


@cocotb.test()
async def test_standalone_uart_manual_tx_send(dut):
    """Test manual TX_SEND (uio_in[1]) transmits {3'b010, ui_in[7:3]} on UART_TX."""
    clock = Clock(dut.clk, 40, unit="ns")
    cocotb.start_soon(clock.start())
    await reset_chip(dut)

    # UART_MODE=1, TX_ECHO=0, ui_in[7:3] = 5'b01001 -> ASCII 0x49 ('I')
    dut.uio_in.value = 0b01
    dut.ui_in.value = (0b01001 << 3) | 1
    await ClockCycles(dut.clk, 4)

    # Rising edge on TX_SEND (uio_in[1]=1)
    dut.uio_in.value = 0b11
    tx_byte = await recv_uart_tx_byte(dut, baud_sel=0)
    dut.uio_in.value = 0b01
    assert tx_byte == 0x49, f"Expected manual TX 0x49 ('I'), got 0x{tx_byte:02X}"

