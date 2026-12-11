# SPDX-FileCopyrightText: © 2024 Tiny Tapeout
# SPDX-License-Identifier: Apache-2.0

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles


def make_ui(
    data_in=0,
    mode_rx=0,
    hop_en=0,
    rate_sel=0,
    sf_sel=0,
    auto_acq=0,
    run_en=0,
):
    return (
        ((run_en & 1) << 7)
        | ((auto_acq & 1) << 6)
        | ((sf_sel & 1) << 5)
        | ((rate_sel & 3) << 3)
        | ((hop_en & 1) << 2)
        | ((mode_rx & 1) << 1)
        | (data_in & 1)
    )


def make_uio(key_load=0, key_clk=0, key_data=0, phase_slip=0):
    return (
        ((phase_slip & 1) << 3)
        | ((key_data & 1) << 2)
        | ((key_clk & 1) << 1)
        | (key_load & 1)
    )


async def reset_dut(dut):
    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 6)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)


async def load_key(dut, key_80bit):
    """Shift an 80-bit ephemeral session key into {nlfsr, lfsr} via KEY_LOAD/KEY_CLK/KEY_DATA."""
    dut.uio_in.value = make_uio(key_load=1, key_clk=0, key_data=0)
    await ClockCycles(dut.clk, 2)
    for i in range(79, -1, -1):
        bit = (key_80bit >> i) & 1
        dut.uio_in.value = make_uio(key_load=1, key_clk=0, key_data=bit)
        await ClockCycles(dut.clk, 2)
        dut.uio_in.value = make_uio(key_load=1, key_clk=1, key_data=bit)
        await ClockCycles(dut.clk, 2)
    dut.uio_in.value = make_uio(key_load=0, key_clk=0, key_data=0)
    await ClockCycles(dut.clk, 2)


async def capture_chips(dut, num_chips, payload_bits, hop_en=0):
    """Run TX mode at rate_sel=0 (/16) and SF=128, returning chipped stream & SPI frames."""
    chips = []
    spi_frames = []
    in_spi = False
    prev_sck = 0
    cur_frame = 0
    bit_cnt = 0

    sym_idx = 0
    chip_idx = 0
    prev_chip_clk = 0

    while chip_idx < num_chips:
        cur_bit = payload_bits[sym_idx % len(payload_bits)]
        dut.ui_in.value = make_ui(
            data_in=cur_bit, mode_rx=0, hop_en=hop_en, rate_sel=0, sf_sel=0, run_en=1
        )
        await ClockCycles(dut.clk, 1)

        uo = int(dut.uo_out.value)
        uio = int(dut.uio_out.value)

        chip_clk = (uio >> 7) & 1
        if chip_clk == 1 and prev_chip_clk == 0:
            chips.append(uo & 1)
            chip_idx += 1
            if chip_idx % 128 == 0:
                sym_idx += 1
        prev_chip_clk = chip_clk

        # Capture SX1262 SPI Mode-0 bursts (NSS=uio[4], SCK=uio[5], MOSI=uio[6])
        nss = (uio >> 4) & 1
        sck = (uio >> 5) & 1
        mosi = (uio >> 6) & 1
        if nss == 0:
            if not in_spi:
                in_spi = True
                cur_frame = 0
                bit_cnt = 0
            if sck == 1 and prev_sck == 0:
                cur_frame = (cur_frame << 1) | mosi
                bit_cnt += 1
        else:
            if in_spi:
                spi_frames.append((bit_cnt, cur_frame, (uo >> 4) & 0xF))
                in_spi = False
        prev_sck = sck

    # Drain any in-flight SPI transaction
    for _ in range(200):
        await ClockCycles(dut.clk, 1)
        uo = int(dut.uo_out.value)
        uio = int(dut.uio_out.value)
        nss = (uio >> 4) & 1
        sck = (uio >> 5) & 1
        mosi = (uio >> 6) & 1
        if nss == 0 and in_spi and sck == 1 and prev_sck == 0:
            cur_frame = (cur_frame << 1) | mosi
            bit_cnt += 1
        elif nss == 1 and in_spi:
            spi_frames.append((bit_cnt, cur_frame, (uo >> 4) & 0xF))
            in_spi = False
            break
        prev_sck = sck

    return chips, spi_frames


@cocotb.test()
async def test_key_avalanche_and_dsss_tx_rx_and_spi_hop(dut):
    """Verify ephemeral 80-bit key loading, DSSS TX/RX under 20% jamming, and SX1262 SPI hopping."""
    clock = Clock(dut.clk, 40, unit="ns")  # 25 MHz
    cocotb.start_soon(clock.start())

    await reset_dut(dut)
    assert int(dut.uio_oe.value) == 0xF0, "uio_oe must be 0xF0 (upper nibble outputs)"

    # 1. Key avalanche check: flipping 1 bit of the 80-bit key changes the chip stream
    key_a = 0xCAFE_BABE_1234_5678_9ABC
    key_b = key_a ^ 1

    await load_key(dut, key_a)
    chips_a, _ = await capture_chips(dut, 128, [0], hop_en=0)

    await reset_dut(dut)
    await load_key(dut, key_b)
    chips_b, _ = await capture_chips(dut, 128, [0], hop_en=0)

    diffs = sum(1 for a, b in zip(chips_a, chips_b) if a != b)
    dut._log.info(f"1-bit key flip produced {diffs}/128 chip differences")
    assert 25 < diffs < 105, f"Poor key diffusion: {diffs}/128 diffs"

    # 2. TX DSSS + Autonomous SX1262 SPI Hopping over 4 payload bits [0, 1, 0, 1]
    payload = [0, 1, 0, 1]
    await reset_dut(dut)
    await load_key(dut, key_a)
    tx_chips, spi_frames = await capture_chips(dut, 128 * len(payload), payload, hop_en=1)

    dut._log.info(f"Captured {len(spi_frames)} SX1262 SPI hop bursts")
    assert len(spi_frames) >= 4, "Expected at least 4 autonomous SPI hop bursts"
    for bit_cnt, frame, hop_ch in spi_frames:
        assert bit_cnt == 40, f"Expected 40-bit SX1262 SetRfFrequency burst, got {bit_cnt}"
        b0 = (frame >> 32) & 0xFF
        b1 = (frame >> 24) & 0xFF
        b2 = (frame >> 16) & 0xFF
        b3 = (frame >> 8) & 0xFF
        b4 = frame & 0xFF
        assert b0 == 0x86, f"Expected opcode 0x86, got 0x{b0:02X}"
        assert b1 == 0x39, f"Expected freq MSB 0x39 (915 MHz), got 0x{b1:02X}"
        assert b2 == (0x30 + 4 * hop_ch), f"Freq byte 2 mismatch: 0x{b2:02X} for ch {hop_ch}"
        assert b3 == 0x00 and b4 == 0x00, f"Expected lower bytes 0x0000, got 0x{b3:02X}{b4:02X}"

    # 3. RX Despreading with 20% intentional jamming/noise bit flips!
    jammed_chips = [
        (c ^ 1) if (idx % 5 == 0) else c for idx, c in enumerate(tx_chips)
    ]

    await reset_dut(dut)
    await load_key(dut, key_a)

    recovered = []
    locks = []
    prev_sym = 0
    chip_idx = 0
    prev_chip_clk = 0

    # Align first chip into 2-FF RX synchronizer before enabling run
    dut.ui_in.value = make_ui(
        data_in=jammed_chips[0], mode_rx=1, hop_en=0, rate_sel=0, sf_sel=0, auto_acq=0, run_en=0
    )
    await ClockCycles(dut.clk, 3)

    for _ in range(128 * len(payload) * 16 + 32):
        cur_rx = jammed_chips[min(chip_idx, len(jammed_chips) - 1)]
        dut.ui_in.value = make_ui(
            data_in=cur_rx, mode_rx=1, hop_en=0, rate_sel=0, sf_sel=0, auto_acq=0, run_en=1
        )
        await ClockCycles(dut.clk, 1)

        uo = int(dut.uo_out.value)
        uio = int(dut.uio_out.value)
        chip_clk = (uio >> 7) & 1
        sym_clk = (uo >> 3) & 1

        if chip_clk == 1 and prev_chip_clk == 0:
            chip_idx += 1
        prev_chip_clk = chip_clk

        if sym_clk == 1 and prev_sym == 0:
            recovered.append((uo >> 1) & 1)
            locks.append((uo >> 2) & 1)
            if len(recovered) == len(payload):
                break
        prev_sym = sym_clk

    dut._log.info(f"RX recovered={recovered}, locks={locks} (expected={payload})")
    assert recovered == payload, f"RX despreading mismatch: {recovered} != {payload}"
    assert all(locks), f"RX failed to lock under 20% jamming: {locks}"
