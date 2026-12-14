# SPDX-FileCopyrightText: © 2026 Steven Xie & Johnny Chen
# SPDX-License-Identifier: Apache-2.0

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

CLK_NS = 100  # 10 MHz (matches info.yaml and config.json)

CORE_SEL_ACE  = 0x00  # ui_in[7] = 0 -> AceputerV2
CORE_SEL_DYNO = 0x80  # ui_in[7] = 1 -> DynoPuter

# ============================================================================
# AceputerV2 ISA & QSPI Helpers (core_sel = 0)
# ============================================================================
ACE_NOP, ACE_LDI, ACE_LOAD, ACE_STORE, ACE_BR, ACE_JAL, ACE_JALR, ACE_HALT_OP, ACE_OUT, ACE_MOV = range(10)
ACE_ADD, ACE_ADC, ACE_SUB, ACE_CMP, ACE_AND, ACE_OR, ACE_XOR, ACE_NOT, ACE_SHL, ACE_SHR, ACE_ASR = range(11)
CORDIC_SINCOS, CORDIC_ATAN, CORDIC_MAG, CORDIC_ROT, CORDIC_MUL, CORDIC_DIV = range(6)
CORDIC_ACCEL = 0
ACE_EQ, ACE_NE, ACE_MI, ACE_VS, ACE_LT = 0, 1, 4, 6, 10

ace_enc   = lambda op, sub, rd=0, rs1=0, rs2=0, imm=0: ((op & 3) << 30) | ((sub & 0xF) << 26) | ((rd & 0xF) << 22) | ((rs1 & 0xF) << 18) | ((rs2 & 0xF) << 14) | (imm & 0x3FFF)
ace_ctrl  = lambda sub, rd=0, rs1=0, rs2=0, imm=0: ace_enc(0, sub, rd, rs1, rs2, imm)
ace_alu   = lambda sub, rd=0, rs1=0, rs2=0:        ace_enc(1, sub, rd, rs1, rs2, 0)
ace_alui  = lambda sub, rd=0, rs1=0, imm=0:        ace_enc(2, sub, rd, rs1, 0, imm)
ace_accel = lambda sub, rd1=0, rs1=0, rs2=0, rd2=0, rs3=0, aid=CORDIC_ACCEL: ace_enc(
    3, sub, rd1, rs1, rs2, ((rd2 & 0xF) << 10) | ((rs3 & 0xF) << 6) | (aid & 0x3)
)
ACE_HALT = ace_ctrl(ACE_HALT_OP)

ACE_MAGIC    = 0x2856A7BC  # 676767676: start upload (IDLE -> PROGRAM)
ACE_END_PROG = 0x30000000  # end upload (PROGRAM -> ACTIVE)
ACE_CS_HIGH  = CORE_SEL_ACE | 0x02  # ui_in[1] = 1 (idle), ui_in[7] = 0


def ace_qspi_miso(dut):
    return int(dut.uo_out.value) & 0xF


async def reset_ace(dut, start_clk=True):
    if start_clk:
        cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())
    dut.ena.value = 1
    dut.uio_in.value = 0
    dut.ui_in.value = ACE_CS_HIGH
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)


async def ace_send_word(dut, word=0):
    rx = 0
    dut.ui_in.value = CORE_SEL_ACE | 0x00
    await ClockCycles(dut.clk, 4)
    for shift in range(28, -1, -4):
        nib = (word >> shift) & 0xF
        dut.ui_in.value = CORE_SEL_ACE | (nib << 2) | 0x00
        await ClockCycles(dut.clk, 4)
        rx = (rx << 4) | ace_qspi_miso(dut)
        dut.ui_in.value = CORE_SEL_ACE | (nib << 2) | 0x01
        await ClockCycles(dut.clk, 4)
    dut.ui_in.value = ACE_CS_HIGH
    await ClockCycles(dut.clk, 6)
    return rx


async def ace_run_program(dut, program, n_outputs, start_clk=True):
    await reset_ace(dut, start_clk=start_clk)
    seen = []

    for word in [ACE_MAGIC] + program + [ACE_END_PROG]:
        await ace_send_word(dut, word)

    for i in range(n_outputs):
        wait = (45 * len(program) + 200) if i == 0 else max(250, 45 * len(program))
        await ClockCycles(dut.clk, wait)
        seen.append(await ace_send_word(dut))

    await ClockCycles(dut.clk, 40)
    if seen:
        assert int(dut.uo_out.value) == (seen[-1] & 0xF)
    return seen


# ============================================================================
# DynoPuter ISA & SPI Helpers (core_sel = 1)
# ============================================================================
DYNO_NOP  = 0x00
DYNO_HALT = 0x01
DYNO_ADD  = 0x02
DYNO_SUB  = 0x03
DYNO_ADDI = 0x04
DYNO_MUL  = 0x05
DYNO_LI   = 0x11
DYNO_LUI  = 0x12
DYNO_LW   = 0x13
DYNO_SW   = 0x14
DYNO_PUSH = 0x17
DYNO_POP  = 0x18
DYNO_BEQ  = 0x1B
DYNO_BLT  = 0x1D
DYNO_CALL = 0x21
DYNO_RET  = 0x22
DYNO_IN   = 0x25
DYNO_OUT  = 0x26
DYNO_DIV  = 0x2B
DYNO_DIVU = 0x2C
DYNO_MOD  = 0x2D


def dyno_enc_r(op, ra=0, rb=0, rc=0):
    return ((op & 0x3F) << 26) | ((ra & 0x1F) << 21) | ((rb & 0x1F) << 16) | ((rc & 0x1F) << 11)


def dyno_enc_i(op, ra=0, rb=0, imm16=0):
    return ((op & 0x3F) << 26) | ((ra & 0x1F) << 21) | ((rb & 0x1F) << 16) | (imm16 & 0xFFFF)


def dyno_enc_j(op, addr26=0):
    return ((op & 0x3F) << 26) | (addr26 & 0x3FFFFFF)


def dyno_to_spi_bytes(start_addr, words):
    data = [start_addr & 0xFF]
    for w in words:
        data.extend([
            (w >> 24) & 0xFF,
            (w >> 16) & 0xFF,
            (w >> 8) & 0xFF,
            w & 0xFF,
        ])
    return data


async def reset_dyno(dut, start_clk=True, uio_in=0x20):
    # uio_in[5] is uart_rx (idle high = 1)
    if start_clk:
        cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())
    dut.ena.value = 1
    dut.rst_n.value = 0
    dut.uio_in.value = uio_in
    # ui_in[7]=1 (core_sel=DynoPuter), ui_in[3]=1 (cpu_en), ui_in[0]=1 (spi_cs_n idle high)
    dut.ui_in.value = CORE_SEL_DYNO | 0b00001001
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)


async def dyno_spi_write(dut, data_bytes):
    base_ui = int(dut.ui_in.value) & ~0x07  # preserve core_sel, cpu_en, byte_select, debug_select; clear cs_n/sclk/mosi
    dut.ui_in.value = base_ui               # spi_cs_n = 0
    await ClockCycles(dut.clk, 2)
    for byte in data_bytes:
        for bit in range(7, -1, -1):
            mosi = ((byte >> bit) & 1) << 2
            dut.ui_in.value = base_ui | mosi
            await ClockCycles(dut.clk, 2)
            dut.ui_in.value = base_ui | mosi | 0x02  # spi_sclk = 1
            await ClockCycles(dut.clk, 4)
            dut.ui_in.value = base_ui | mosi         # spi_sclk = 0
            await ClockCycles(dut.clk, 2)
    await ClockCycles(dut.clk, 2)
    dut.ui_in.value = base_ui | 0x01        # spi_cs_n = 1


# ============================================================================
# AceputerV2 Tests (core_sel = 0)
# ============================================================================
@cocotb.test()
async def test_ace_reset_idle(dut):
    await reset_ace(dut)
    await ClockCycles(dut.clk, 20)
    assert int(dut.uio_oe.value) == 0x00 and int(dut.uo_out.value) == 0x00


@cocotb.test()
async def test_ace_isa_and_memory(dut):
    prog = [
        ace_ctrl(ACE_LDI, 1, imm=8),
        ace_ctrl(ACE_LDI, 2, imm=3),
        ace_alu(ACE_ADD, 3, 1, 2),
        ace_alui(ACE_SUB, 4, 2, imm=15),
        ace_ctrl(ACE_OUT, rs1=3, rs2=4),
        ace_ctrl(ACE_LDI, 5, imm=0x0AA5),
        ace_ctrl(ACE_LDI, 6, imm=0x0F00),
        ace_alu(ACE_XOR, 7, 5, 6),
        ace_ctrl(ACE_MOV, 8, rs1=5),
        ace_alu(ACE_AND, 9, 8, 5),
        ace_alu(ACE_OR, 10, 7, 0),
        ace_ctrl(ACE_LDI, 11, imm=1),
        ace_alu(ACE_SHL, 10, 10, 11),
        ace_alu(ACE_SHR, 10, 10, 11),
        ace_ctrl(ACE_OUT, rs1=9, rs2=10),
        ace_ctrl(ACE_STORE, rs1=0, rs2=9, imm=0x080),
        ace_ctrl(ACE_STORE, rs1=0, rs2=10, imm=0x180),
        ace_ctrl(ACE_LOAD, 12, rs1=0, imm=0x080),
        ace_ctrl(ACE_LOAD, 13, rs1=0, imm=0x180),
        ace_ctrl(ACE_OUT, rs1=12, rs2=13),
        ACE_HALT,
    ]
    assert await ace_run_program(dut, prog, 3) == [0xFFF4000B, 0x05A50AA5, 0x05A50AA5]


@cocotb.test()
async def test_ace_branches_and_halt(dut):
    prog = [
        ace_ctrl(ACE_LDI, 1, imm=3),
        ace_ctrl(ACE_LDI, 2, imm=0),
        ace_alui(ACE_ADD, 2, 2, imm=10),
        ace_alui(ACE_SUB, 1, 1, imm=1),
        ace_ctrl(ACE_BR, rd=ACE_NE, imm=2),
        ace_alu(ACE_CMP, rs1=2, rs2=1),
        ace_ctrl(ACE_BR, rd=ACE_LT, imm=9),
        ace_ctrl(ACE_OUT, rs1=2, rs2=0),
        ACE_HALT,
        ace_ctrl(ACE_LDI, 2, imm=0xEE),
        ace_ctrl(ACE_OUT, rs1=2, rs2=0),
    ]
    assert await ace_run_program(dut, prog, 1) == [0x0000001E]


@cocotb.test()
async def test_ace_back_to_back_out(dut):
    prog = [
        ace_ctrl(ACE_LDI, 1, imm=0x1234),
        ace_ctrl(ACE_LDI, 2, imm=0x2BCD),
        ace_ctrl(ACE_LDI, 3, imm=0x0055),
        ace_ctrl(ACE_OUT, rs1=1, rs2=2),
        ace_ctrl(ACE_OUT, rs1=2, rs2=3),
        ace_ctrl(ACE_OUT, rs1=3, rs2=1),
        ACE_HALT,
    ]
    assert await ace_run_program(dut, prog, 3) == [0x2BCD1234, 0x00552BCD, 0x12340055]


@cocotb.test()
async def test_ace_max_program(dut):
    prog = [ace_ctrl(ACE_LDI, 1, imm=0x1234)] * 253 + [ace_ctrl(ACE_OUT, rs1=1, rs2=1), ACE_HALT]
    assert await ace_run_program(dut, prog, 1) == [0x12341234]


@cocotb.test()
async def test_ace_cordic_trig(dut):
    prog = [
        ace_ctrl(ACE_LDI, 1, imm=0x2000),
        ace_ctrl(ACE_LDI, 2, imm=0x1800),
        ace_alu(ACE_ADD, 3, 1, 1),
        ace_alu(ACE_ADD, 4, 1, 3),
        ace_alui(ACE_SUB, 5, 0, imm=0x2000),
        ace_accel(CORDIC_SINCOS, rd1=6, rs1=1, rd2=7),
        ace_ctrl(ACE_OUT, rs1=6, rs2=7),
        ace_accel(CORDIC_SINCOS, rd1=6, rs1=4, rd2=7),
        ace_ctrl(ACE_OUT, rs1=6, rs2=7),
        ace_accel(CORDIC_ATAN, rd1=6, rs1=5, rs2=1, rd2=7),
        ace_ctrl(ACE_OUT, rs1=6, rs2=7),
        ace_accel(CORDIC_MAG, rd1=6, rs1=2, rs2=1, rd2=7),
        ace_ctrl(ACE_OUT, rs1=6, rs2=7),
        ace_accel(CORDIC_ROT, rd1=6, rs1=1, rs2=0, rd2=7, rs3=3),
        ace_ctrl(ACE_OUT, rs1=6, rs2=7),
        ACE_HALT,
    ]
    assert await ace_run_program(dut, prog, 5) == [
        0x2D412D41,
        0x2D41D2BF,
        0x4A866000,
        0x25C82800,
        0x34B30000,
    ]


@cocotb.test()
async def test_ace_cordic_linear(dut):
    prog = [
        ace_ctrl(ACE_LDI, 1, imm=0x2000),
        ace_ctrl(ACE_LDI, 2, imm=0x3000),
        ace_alui(ACE_SUB, 3, 0, imm=0x2000),
        ace_alu(ACE_ADD, 4, 1, 1),
        ace_accel(CORDIC_MUL, rd1=5, rs1=1, rs2=2),
        ace_accel(CORDIC_MUL, rd1=6, rs1=3, rs2=1),
        ace_ctrl(ACE_BR, rd=ACE_MI, imm=8),
        ace_ctrl(ACE_LDI, 6, imm=0x0BAD),
        ace_ctrl(ACE_OUT, rs1=5, rs2=6),
        ace_accel(CORDIC_DIV, rd1=7, rs1=2, rs2=1),
        ace_accel(CORDIC_DIV, rd1=8, rs1=3, rs2=4),
        ace_ctrl(ACE_OUT, rs1=7, rs2=8),
        ace_accel(CORDIC_DIV, rd1=9, rs1=1, rs2=0),
        ace_ctrl(ACE_BR, rd=ACE_VS, imm=15),
        ace_ctrl(ACE_LDI, 9, imm=0x0BAD),
        ace_ctrl(ACE_OUT, rs1=9, rs2=0),
        ACE_HALT,
    ]
    assert await ace_run_program(dut, prog, 3) == [
        0xF0001800,
        0xE0016001,
        0x00000000,
    ]


@cocotb.test()
async def test_ace_jal_jalr(dut):
    prog = [
        ace_ctrl(ACE_JAL, rd=14, imm=4),          # 0: R14=1, PC=4
        ace_ctrl(ACE_OUT, rs1=1, rs2=2),          # 1: OUT {R2, R1}
        ACE_HALT,                                 # 2: HALT
        ace_ctrl(ACE_LDI, 2, imm=0x0BAD),         # 3: skipped
        ace_ctrl(ACE_LDI, 1, imm=0x1111),         # 4: R1=0x1111
        ace_ctrl(ACE_LDI, 2, imm=0x2222),         # 5: R2=0x2222
        ace_ctrl(ACE_JALR, rd=15, rs1=14, imm=0), # 6: R15=7, PC=R14=1
    ]
    assert await ace_run_program(dut, prog, 1) == [0x22221111]


# ============================================================================
# DynoPuter Tests (core_sel = 1)
# ============================================================================
@cocotb.test()
async def test_dyno_basic_add_halt(dut):
    await reset_dyno(dut)
    assert int(dut.uio_oe.value) == 0b00010111

    program = dyno_to_spi_bytes(0x00, [
        dyno_enc_i(DYNO_LI, ra=1, imm16=20),
        dyno_enc_i(DYNO_LI, ra=2, imm16=30),
        dyno_enc_r(DYNO_ADD, ra=3, rb=1, rc=2),
        dyno_enc_r(DYNO_OUT, rb=3),
        dyno_enc_r(DYNO_HALT),
    ])
    await dyno_spi_write(dut, program)
    await ClockCycles(dut.clk, 40)

    assert int(dut.uo_out.value) == 50, f"expect 50, got {int(dut.uo_out.value)}"
    assert (int(dut.uio_out.value) & 0x01) == 1, "DynoPuter did not halt"


@cocotb.test()
async def test_dyno_memory_and_mul_div_in(dut):
    # Drive uio_in[7:6]=2'b11, uio_in[3]=1'b1, uio_in[5]=1'b1 (uart_rx idle) -> in_data[3:0] = 4'b1110 = 14
    await reset_dyno(dut, uio_in=0b1110_1000)

    program = dyno_to_spi_bytes(0x00, [
        dyno_enc_i(DYNO_LI, ra=1, imm16=10),
        dyno_enc_i(DYNO_ADDI, ra=2, rb=1, imm16=15),       # R2 = 25
        dyno_enc_i(DYNO_SW, ra=2, rb=0, imm16=0x0080),     # mem[0x80] = 25
        dyno_enc_i(DYNO_LW, ra=3, rb=0, imm16=0x0080),     # R3 = 25
        dyno_enc_i(DYNO_LI, ra=4, imm16=0x0081),
        dyno_enc_i(DYNO_SW, ra=3, rb=4, imm16=0),          # mem[0x81] = 25
        dyno_enc_i(DYNO_LW, ra=5, rb=4, imm16=0),          # R5 = 25
        dyno_enc_r(DYNO_ADD, ra=6, rb=2, rc=5),            # R6 = 50
        dyno_enc_i(DYNO_LI, ra=7, imm16=3),                # R7 = 3
        dyno_enc_r(DYNO_MUL, ra=8, rb=6, rc=7),            # R8 = 150
        dyno_enc_r(DYNO_DIVU, ra=9, rb=8, rc=7),           # R9 = 50
        dyno_enc_r(DYNO_IN, ra=10),                        # R10 = 14 (bits [3:1]=111, bit 0=0)
        dyno_enc_r(DYNO_ADD, ra=11, rb=9, rc=10),          # R11 = 64
        dyno_enc_r(DYNO_OUT, rb=11),
        dyno_enc_r(DYNO_HALT),
    ])
    await dyno_spi_write(dut, program)
    await ClockCycles(dut.clk, 260)

    assert int(dut.uo_out.value) == 64, f"expect 64, got {int(dut.uo_out.value)}"
    assert (int(dut.uio_out.value) & 0x01) == 1, "DynoPuter did not halt"


# ============================================================================
# Cross-Core Switching & Shared-SRAM Isolation Test
# ============================================================================
@cocotb.test()
async def test_core_switching_and_isolation(dut):
    # 1. Run AceputerV2 (core_sel = 0)
    ace_prog = [
        ace_ctrl(ACE_LDI, 1, imm=0x0042),
        ace_ctrl(ACE_OUT, rs1=1, rs2=0),
        ACE_HALT,
    ]
    res_ace_1 = await ace_run_program(dut, ace_prog, 1, start_clk=True)
    assert res_ace_1 == [0x00000042]
    assert int(dut.uio_oe.value) == 0x00

    # 2. Switch to DynoPuter (core_sel = 1), reset, and run a DynoPuter program on the same shared SRAM
    await reset_dyno(dut, start_clk=False)
    assert int(dut.uio_oe.value) == 0b00010111
    dyno_prog = dyno_to_spi_bytes(0x00, [
        dyno_enc_i(DYNO_LI, ra=1, imm16=0x1234),
        dyno_enc_i(DYNO_LUI, ra=2, imm16=0xABCD),
        dyno_enc_r(DYNO_ADD, ra=3, rb=1, rc=2),
        dyno_enc_r(DYNO_OUT, rb=3),
        dyno_enc_r(DYNO_HALT),
    ])
    await dyno_spi_write(dut, dyno_prog)
    await ClockCycles(dut.clk, 40)

    # Check byte_select[1:0] across all 4 bytes of 0xABCD1234
    base_ui = int(dut.ui_in.value) & ~0x30
    assert int(dut.uo_out.value) == 0x34
    dut.ui_in.value = base_ui | 0x10
    await ClockCycles(dut.clk, 1)
    assert int(dut.uo_out.value) == 0x12
    dut.ui_in.value = base_ui | 0x20
    await ClockCycles(dut.clk, 1)
    assert int(dut.uo_out.value) == 0xCD
    dut.ui_in.value = base_ui | 0x30
    await ClockCycles(dut.clk, 1)
    assert int(dut.uo_out.value) == 0xAB
    assert (int(dut.uio_out.value) & 0x01) == 1

    # 3. Switch back to AceputerV2 (core_sel = 0), reset, and verify AceputerV2 still runs cleanly
    res_ace_2 = await ace_run_program(dut, [
        ace_ctrl(ACE_LDI, 1, imm=0x0099),
        ace_ctrl(ACE_OUT, rs1=1, rs2=1),
        ACE_HALT,
    ], 1, start_clk=False)
    assert res_ace_2 == [0x00990099]
    assert int(dut.uio_oe.value) == 0x00


@cocotb.test()
async def test_dyno_stack_call_div_and_debug_pc(dut):
    await reset_dyno(dut)

    program = dyno_to_spi_bytes(0x00, [
        dyno_enc_j(DYNO_CALL, addr26=3),                 # 0: CALL 3 (push PC=1)
        dyno_enc_r(DYNO_OUT, rb=6),                      # 1: OUT R6
        dyno_enc_r(DYNO_HALT),                           # 2: HALT at PC=2
        dyno_enc_i(DYNO_ADDI, ra=1, rb=0, imm16=0xFFF1), # 3: R1 = -15
        dyno_enc_i(DYNO_LI, ra=7, imm16=4),              # 4: R7 = 4 (keep R2=SP untouched)
        dyno_enc_r(DYNO_DIV, ra=3, rb=1, rc=7),          # 5: R3 = -3
        dyno_enc_r(DYNO_MOD, ra=4, rb=1, rc=7),          # 6: R4 = -3
        dyno_enc_r(DYNO_PUSH, rb=3),                     # 7: push -3
        dyno_enc_r(DYNO_POP, ra=5),                      # 8: R5 = -3
        dyno_enc_r(DYNO_ADD, ra=6, rb=4, rc=5),          # 9: R6 = -6
        dyno_enc_i(DYNO_ADDI, ra=6, rb=6, imm16=10),     # 10: R6 = 4
        dyno_enc_r(DYNO_RET),                            # 11: RET -> PC=1
    ])
    await dyno_spi_write(dut, program)
    await ClockCycles(dut.clk, 220)

    assert int(dut.uo_out.value) == 4, f"expect 4, got {int(dut.uo_out.value)}"
    assert (int(dut.uio_out.value) & 0x01) == 1, "DynoPuter did not halt"

    # Toggle debug_select (ui_in[6]=1) to inspect halted PC == 2
    base_ui = int(dut.ui_in.value)
    dut.ui_in.value = base_ui | 0x40
    await ClockCycles(dut.clk, 1)
    assert int(dut.uo_out.value) == 2, f"expect PC=2, got {int(dut.uo_out.value)}"


@cocotb.test()
async def test_dyno_uart_and_cycle_cnt(dut):
    await reset_dyno(dut)

    program = dyno_to_spi_bytes(0x00, [
        dyno_enc_i(DYNO_LW, ra=1, rb=0, imm16=0x1000),   # R1 = cycle_cnt (>0)
        dyno_enc_i(DYNO_LI, ra=4, imm16=4),              # baud_div = 4
        dyno_enc_i(DYNO_SW, ra=4, rb=0, imm16=0x1018),   # MMIO_UART_BAUD = 4
        dyno_enc_i(DYNO_LI, ra=3, imm16=0x5A),           # TX byte = 0x5A
        dyno_enc_i(DYNO_SW, ra=3, rb=0, imm16=0x1010),   # start UART_TX
        dyno_enc_r(DYNO_OUT, rb=1),
        dyno_enc_r(DYNO_HALT),
    ])
    await dyno_spi_write(dut, program)

    saw_tx_start_bit = False
    for _ in range(80):
        await ClockCycles(dut.clk, 1)
        if ((int(dut.uio_out.value) >> 4) & 1) == 0:
            saw_tx_start_bit = True
            break

    await ClockCycles(dut.clk, 60)
    assert saw_tx_start_bit, "UART TX (uio_out[4]) never transmitted start bit"
    assert (int(dut.uio_out.value) & 0x01) == 1, "DynoPuter did not halt"
    assert int(dut.uo_out.value) != 0, "MMIO_CYCLE_CNT returned 0"

