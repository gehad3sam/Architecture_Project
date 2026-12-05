# SPDX-FileCopyrightText: © 2026 Computer Architecture Project
# SPDX-License-Identifier: Apache-2.0

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles


async def run_alu_op(dut, op, a, b):
    # Latch A
    dut.ui_in.value = a & 0xFF
    dut.uio_in.value = (op << 2) | 0b01
    await ClockCycles(dut.clk, 1)

    # Latch B
    dut.ui_in.value = b & 0xFF
    dut.uio_in.value = (op << 2) | 0b10
    await ClockCycles(dut.clk, 1)

    # Wait 1 cycle for registered ALU output (read low byte first: out_sel = 0)
    dut.uio_in.value = (op << 2) | 0b00
    await ClockCycles(dut.clk, 2)
    low_byte = int(dut.uo_out.value)

    # Read high byte (out_sel = 1)
    dut.uio_in.value = (1 << 5) | (op << 2)
    await ClockCycles(dut.clk, 1)
    high_byte = int(dut.uo_out.value)

    raw16 = (high_byte << 8) | low_byte
    signed16 = raw16 - 65536 if raw16 >= 32768 else raw16
    return signed16


@cocotb.test()
async def test_booth_qsd_alu(dut):
    dut._log.info("Start Radix-4 Booth QSD ALU verification")
    clock = Clock(dut.clk, 100, units="ns")  # 10 MHz
    cocotb.start_soon(clock.start())

    # Reset
    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)

    assert await run_alu_op(dut, 0b101, 6, -5) == -30       # MUL worked example
    assert await run_alu_op(dut, 0b101, -128, -128) == 16384 # MUL corner
    assert await run_alu_op(dut, 0b101, 127, 127) == 16129   # MUL max positive
    assert await run_alu_op(dut, 0b000, 25, -10) == 15       # ADD
    assert await run_alu_op(dut, 0b001, 10, 25) == -15       # SUB
    assert await run_alu_op(dut, 0b010, 127, 0) == 128       # INC
    assert await run_alu_op(dut, 0b011, -128, 0) == -129     # DEC
    assert await run_alu_op(dut, 0b100, -128, 0) == 128      # NEG
    dut._log.info("ALL Tiny Tapeout ALU tests PASSED!")
