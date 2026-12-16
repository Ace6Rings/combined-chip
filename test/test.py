# SPDX-FileCopyrightText: © 2024 Tiny Tapeout
# SPDX-License-Identifier: Apache-2.0
#
# Comprehensive verification suite for tt_um_ace_dynoputer (AceputerV2 + DynoPuter)
# Incorporates pin-level X/Z safety checks, pin shadow RMW safety, AceAsm/DynoAsm
# assemblers, reference ALU/condition/flag models, OutMonitor pulse capture,
# UartTxRecorder baud-grid timing verification, hardware UART loopback, QSPI
# continuous streaming & aborts, and combined shared-SRAM / isolation tests.

import random
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, Timer

CLK_NS = 100  # 10 MHz clock; all waits are cycle-counted so 20 MHz also works.

# Loosened timing knobs (safely above RTL 2-3 cycle synchronizers & SRAM latency)
ACE_HALF = 5
ACE_SETTLE = 10
ACE_CYC_PER_INSTR = 70
ACE_WAIT_BASE = 600
DYNO_PHASES = (3, 5, 3)  # clk cycles: sclk low-before / high / low-after
DYNO_HALT_TIMEOUT = 150_000
RESET_CYCLES = 8

CORE_SEL_ACE = 0x00
CORE_SEL_DYNO = 0x80

M16 = 0xFFFF
M32 = 0xFFFFFFFF


def hx(v, w=8):
    return "None" if v is None else f"0x{v:0{w}X}"


class _Pins:
    ui = 0x02
    uio = 0x00


P = _Pins()


def drive_ui(dut, v):
    P.ui = v & 0xFF
    dut.ui_in.value = P.ui


def set_ui_bits(dut, mask, bits):
    drive_ui(dut, (P.ui & ~mask) | (bits & mask))


def drive_uio(dut, v):
    P.uio = v & 0xFF
    dut.uio_in.value = P.uio


def set_uio_bits(dut, mask, bits):
    drive_uio(dut, (P.uio & ~mask) | (bits & mask))


def rd(sig, name):
    v = sig.value
    assert v.is_resolvable, f"{name} contains X/Z: {v}"
    return int(v)


def uo(dut):
    return rd(dut.uo_out, "uo_out")


def uio_out(dut):
    return rd(dut.uio_out, "uio_out")


def uio_oe(dut):
    return rd(dut.uio_oe, "uio_oe")


async def settle(dut, ns=2):
    """Let combinational mux paths (byte_select / debug_select) settle without a clock edge."""
    await Timer(ns, unit="ns")



ACE_NOP, ACE_LDI, ACE_LOAD, ACE_STORE, ACE_BR, ACE_JAL, ACE_JALR, ACE_HALT_OP, ACE_OUT, ACE_MOV = range(10)
(ACE_ADD, ACE_ADC, ACE_SUB, ACE_CMP, ACE_AND, ACE_OR, ACE_XOR, ACE_NOT,
 ACE_SHL, ACE_SHR, ACE_ASR) = range(11)
(CORDIC_SINCOS, CORDIC_ATAN, CORDIC_MAG, CORDIC_ROT, CORDIC_MUL, CORDIC_DIV) = range(6)
CORDIC_ACCEL = 0

(C_EQ, C_NE, C_CS, C_CC, C_MI, C_PL, C_VS, C_VC,
 C_HI, C_LS, C_LT, C_GE, C_GT, C_LE, C_AL, C_NEVER) = range(16)

ACE_MAGIC = 0x2856A7BC      # 676767676: IDLE -> PROGRAM
ACE_END_PROG = 0x30000000   # PROGRAM -> ACTIVE
ACE_MAX_WORDS = 256
ACE_CS_HIGH = CORE_SEL_ACE | 0x02


def ace_enc(op, sub, rd=0, rs1=0, rs2=0, imm=0):
    return (((op & 3) << 30) | ((sub & 0xF) << 26) | ((rd & 0xF) << 22) |
            ((rs1 & 0xF) << 18) | ((rs2 & 0xF) << 14) | (imm & 0x3FFF))


def ace_ctrl(sub, rd=0, rs1=0, rs2=0, imm=0):
    return ace_enc(0, sub, rd, rs1, rs2, imm)


def ace_alu(sub, rd=0, rs1=0, rs2=0):
    return ace_enc(1, sub, rd, rs1, rs2, 0)


def ace_alui(sub, rd=0, rs1=0, imm=0):
    return ace_enc(2, sub, rd, rs1, 0, imm)


def ace_accel(sub, rd1=0, rs1=0, rs2=0, rd2=0, rs3=0, aid=CORDIC_ACCEL):
    return ace_enc(3, sub, rd1, rs1, rs2, ((rd2 & 0xF) << 10) | ((rs3 & 0xF) << 6) | (aid & 3))


ACE_HALT = ace_ctrl(ACE_HALT_OP)


def ace_ui(cs_n, nib, sclk, extra=0):
    return CORE_SEL_ACE | (extra & 0x40) | ((nib & 0xF) << 2) | ((cs_n & 1) << 1) | (sclk & 1)


def pair(lo, hi=0):
    return ((hi & M16) << 16) | (lo & M16)


class AceAsm:
    """Assembler for AceputerV2 with symbolic labels."""

    def __init__(self):
        self.items = []
        self.labels = {}

    @property
    def pc(self):
        return len(self.items)

    def label(self, name):
        assert name not in self.labels, f"duplicate label {name}"
        self.labels[name] = self.pc
        return self

    def raw(self, word):
        self.items.append(word & M32)
        return self

    def _late(self, fn):
        self.items.append(fn)
        return self

    def nop(self): return self.raw(ace_ctrl(ACE_NOP))
    def halt(self): return self.raw(ACE_HALT)
    def ldi(self, rd, imm): assert 0 <= imm < 0x4000; return self.raw(ace_ctrl(ACE_LDI, rd, imm=imm))
    def mov(self, rd, rs1): return self.raw(ace_ctrl(ACE_MOV, rd, rs1=rs1))
    def out(self, rs1, rs2=0): return self.raw(ace_ctrl(ACE_OUT, rs1=rs1, rs2=rs2))
    def load(self, rd, rs1, imm): return self.raw(ace_ctrl(ACE_LOAD, rd, rs1=rs1, imm=imm))
    def store(self, rs1, rs2, imm): return self.raw(ace_ctrl(ACE_STORE, rs1=rs1, rs2=rs2, imm=imm))

    def br(self, cond, target):
        if isinstance(target, int):
            return self.raw(ace_ctrl(ACE_BR, rd=cond, imm=target))
        return self._late(lambda pc, L, t=target: ace_ctrl(ACE_BR, rd=cond, imm=L[t]))

    def jal(self, rd, target):
        if isinstance(target, int):
            return self.raw(ace_ctrl(ACE_JAL, rd=rd, imm=target))
        return self._late(lambda pc, L, t=target: ace_ctrl(ACE_JAL, rd=rd, imm=L[t] - pc))

    def jalr(self, rd, rs1, imm=0): return self.raw(ace_ctrl(ACE_JALR, rd=rd, rs1=rs1, imm=imm))
    def alu(self, sub, rd, rs1, rs2=0): return self.raw(ace_alu(sub, rd, rs1, rs2))
    def alui(self, sub, rd, rs1, imm): assert 0 <= imm < 0x4000; return self.raw(ace_alui(sub, rd, rs1, imm))
    def accel(self, *a, **k): return self.raw(ace_accel(*a, **k))

    def ld16(self, rd, value):
        """Load any 16-bit constant. Note: clobbers flags when value >= 0x4000."""
        value &= M16
        if value < 0x4000:
            return self.ldi(rd, value)
        self.ldi(rd, value >> 2)
        self.alui(ACE_SHL, rd, rd, 2)
        if value & 3:
            self.alui(ACE_OR, rd, rd, value & 3)
        return self

    def assemble(self):
        return [(it(pc, self.labels) if callable(it) else it) & M32 for pc, it in enumerate(self.items)]


def s16(x):
    x &= M16
    return x - 0x10000 if x & 0x8000 else x


def ace_alu_model(op, a, b, cin=0):
    a &= M16
    b &= M16
    c = v = 0
    if op in (ACE_ADD, ACE_ADC):
        s = a + b + (cin if op == ACE_ADC else 0)
        r = s & M16
        c = s >> 16
        v = int((a >> 15) == (b >> 15) and (a >> 15) != (r >> 15))
    elif op in (ACE_SUB, ACE_CMP):
        s = a + ((~b) & M16) + 1
        r = s & M16
        c = s >> 16
        v = int((a >> 15) != (b >> 15) and (a >> 15) != (r >> 15))
    elif op == ACE_AND:
        r = a & b
    elif op == ACE_OR:
        r = a | b
    elif op == ACE_XOR:
        r = a ^ b
    elif op == ACE_NOT:
        r = (~a) & M16
    elif op == ACE_SHL:
        r = (a << b) & M16 if b < 16 else 0
    elif op == ACE_SHR:
        r = a >> b if b < 16 else 0
    elif op == ACE_ASR:
        r = (s16(a) >> min(b, 15)) & M16
    else:
        raise ValueError(op)
    return r, (int(r == 0), r >> 15, c, v)


def ace_cond_model(cond, a, b):
    a &= M16
    b &= M16
    r = (a - b) & M16
    n = r >> 15
    v = ((a ^ b) & (a ^ r)) >> 15 & 1
    return {
        C_EQ: a == b, C_NE: a != b,
        C_CS: a >= b, C_CC: a < b,
        C_MI: bool(n), C_PL: not n,
        C_VS: bool(v), C_VC: not v,
        C_HI: a > b, C_LS: a <= b,
        C_LT: s16(a) < s16(b), C_GE: s16(a) >= s16(b),
        C_GT: s16(a) > s16(b), C_LE: s16(a) <= s16(b),
        C_AL: True, C_NEVER: False,
    }[cond]


def ace_flag_capture(asm, tag, rz=10, rn=11, rc=12, rv=13):
    """Capture Z, N, C, V flags into rz as Z | (N<<1) | (C<<2) | (V<<3) using flag-neutral BR/LDI first."""
    for i, (cond, reg) in enumerate(((C_EQ, rz), (C_MI, rn), (C_CS, rc), (C_VS, rv))):
        t, e = f"{tag}_t{i}", f"{tag}_e{i}"
        asm.br(cond, t)
        asm.ldi(reg, 0)
        asm.br(C_AL, e)
        asm.label(t)
        asm.ldi(reg, 1)
        asm.label(e)
    asm.alu(ACE_ADD, rn, rn, rn)
    asm.alu(ACE_OR, rz, rz, rn)
    asm.alu(ACE_ADD, rc, rc, rc)
    asm.alu(ACE_ADD, rc, rc, rc)
    asm.alu(ACE_OR, rz, rz, rc)
    asm.alui(ACE_SHL, rv, rv, 3)
    asm.alu(ACE_OR, rz, rz, rv)


async def reset_ace(dut, start_clk=True, uio_in=0x00, cycles=RESET_CYCLES):
    if start_clk:
        cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())
    dut.ena.value = 1
    drive_uio(dut, uio_in)
    drive_ui(dut, ACE_CS_HIGH)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, cycles)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 8)


async def ace_send_word(dut, word=0, sclk_half_clks=ACE_HALF, cs_pad_clks=6, ui_extra=0, keep_cs=False):
    rx = 0
    extra = ui_extra & 0x40
    drive_ui(dut, ace_ui(0, 0, 0, extra))
    await ClockCycles(dut.clk, cs_pad_clks)
    for shift in range(28, -1, -4):
        nib = (word >> shift) & 0xF
        drive_ui(dut, ace_ui(0, nib, 0, extra))
        await ClockCycles(dut.clk, sclk_half_clks)
        rx = (rx << 4) | (uo(dut) & 0xF)
        drive_ui(dut, ace_ui(0, nib, 1, extra))
        await ClockCycles(dut.clk, sclk_half_clks)
    if not keep_cs:
        drive_ui(dut, ace_ui(1, 0, 0, extra))
        await ClockCycles(dut.clk, cs_pad_clks + 2)
    return rx


async def ace_stream(dut, words, sclk_half_clks=ACE_HALF):
    """Stream multiple 32-bit words continuously with CS held low."""
    drive_ui(dut, ace_ui(0, 0, 0))
    await ClockCycles(dut.clk, sclk_half_clks)
    for word in words:
        for shift in range(28, -1, -4):
            nib = (word >> shift) & 0xF
            drive_ui(dut, ace_ui(0, nib, 0))
            await ClockCycles(dut.clk, sclk_half_clks)
            drive_ui(dut, ace_ui(0, nib, 1))
            await ClockCycles(dut.clk, sclk_half_clks)
    drive_ui(dut, ACE_CS_HIGH)
    await ClockCycles(dut.clk, ACE_SETTLE)


async def ace_xfer_abort(dut, nibbles, word=0, sclk_half_clks=ACE_HALF):
    """Start a QSPI frame and abort by raising CS_N early after `nibbles` nibbles. Returns partial MISO."""
    rx = 0
    drive_ui(dut, ace_ui(0, 0, 0))
    await ClockCycles(dut.clk, sclk_half_clks)
    for idx in range(nibbles):
        nib = (word >> (28 - 4 * idx)) & 0xF
        drive_ui(dut, ace_ui(0, nib, 0))
        await ClockCycles(dut.clk, sclk_half_clks)
        rx = (rx << 4) | (uo(dut) & 0xF)
        drive_ui(dut, ace_ui(0, nib, 1))
        await ClockCycles(dut.clk, sclk_half_clks)
    drive_ui(dut, ACE_CS_HIGH)
    await ClockCycles(dut.clk, ACE_SETTLE)
    return rx


async def ace_run_program(
    dut,
    program,
    n_outputs,
    start_clk=True,
    send_end=True,
    extra_wait=0,
    sclk_half_clks=ACE_HALF,
    do_reset=True,
    stream=False,
):
    if do_reset:
        await reset_ace(dut, start_clk=start_clk)
    seen = []

    words = [ACE_MAGIC] + list(program) + ([ACE_END_PROG] if send_end else [])
    if stream:
        await ace_stream(dut, words, sclk_half_clks=sclk_half_clks)
    else:
        for word in words:
            await ace_send_word(dut, word, sclk_half_clks=sclk_half_clks)

    for i in range(n_outputs):
        wait = (
            max(400, 65 * len(program) + 250 + extra_wait)
            if i == 0
            else max(350, 65 * len(program) + extra_wait)
        )
        await ClockCycles(dut.clk, wait)
        seen.append(await ace_send_word(dut, 0, sclk_half_clks=sclk_half_clks))

    await ClockCycles(dut.clk, 50)
    if seen:
        assert uo(dut) == (seen[-1] & 0xF)
    return seen


# ============================================================================
# DynoPuter ISA, Assembler, Reference Models & Monitors (core_sel = 1)
# ============================================================================
(D_NOP, D_HALT, D_ADD, D_SUB, D_ADDI, D_MUL, D_XOR, D_AND, D_ANDI, D_OR, D_NOT,
 D_SHL, D_SHR, D_SRA, D_SHLI, D_SHRI, D_SRAI, D_LI, D_LUI, D_LW, D_SW, D_ORI,
 D_XORI, D_PUSH, D_POP, D_JMP, D_JMPR, D_BEQ, D_BNE, D_BLT, D_BGE, D_BLTU,
 D_BGEU, D_CALL, D_RET, D_MOV, D_CALLR, D_IN, D_OUT, D_SLT, D_SLTU, D_SLTI,
 D_SLTIU, D_DIV, D_DIVU, D_MOD, D_MODU) = range(0x2F)

DYNO_NOP, DYNO_HALT, DYNO_ADD, DYNO_SUB, DYNO_ADDI, DYNO_MUL = D_NOP, D_HALT, D_ADD, D_SUB, D_ADDI, D_MUL
DYNO_XOR, DYNO_AND, DYNO_AND_IMM, DYNO_OR, DYNO_NOT = D_XOR, D_AND, D_ANDI, D_OR, D_NOT
DYNO_SHL, DYNO_SHR, DYNO_SRA, DYNO_SHLI, DYNO_SHRI, DYNO_SRAI = D_SHL, D_SHR, D_SRA, D_SHLI, D_SHRI, D_SRAI
DYNO_LI, DYNO_LUI, DYNO_LW, DYNO_SW, DYNO_OR_IMM, DYNO_XOR_IMM = D_LI, D_LUI, D_LW, D_SW, D_ORI, D_XORI
DYNO_PUSH, DYNO_POP, DYNO_JMP, DYNO_JMP_PTR = D_PUSH, D_POP, D_JMP, D_JMPR
DYNO_BEQ, DYNO_BNE, DYNO_BLT, DYNO_BGE, DYNO_BLTU, DYNO_BGEU = D_BEQ, D_BNE, D_BLT, D_BGE, D_BLTU, D_BGEU
DYNO_CALL, DYNO_RET, DYNO_MOV, DYNO_CALL_PTR, DYNO_IN, DYNO_OUT = D_CALL, D_RET, D_MOV, D_CALLR, D_IN, D_OUT
DYNO_SLT, DYNO_SLTU, DYNO_SLTI, DYNO_SLTIU = D_SLT, D_SLTU, D_SLTI, D_SLTIU
DYNO_DIV, DYNO_DIVU, DYNO_MOD, DYNO_MODU = D_DIV, D_DIVU, D_MOD, D_MODU

MMIO_CYCLE = 0x1000
MMIO_UART_DATA = 0x1010
MMIO_UART_STATUS = 0x1014
MMIO_UART_BAUD = 0x1018
SP_START = 0x100


def dyno_enc_r(op, ra=0, rb=0, rc=0):
    return ((op & 0x3F) << 26) | ((ra & 0x1F) << 21) | ((rb & 0x1F) << 16) | ((rc & 0x1F) << 11)


def dyno_enc_i(op, ra=0, rb=0, imm16=0):
    return ((op & 0x3F) << 26) | ((ra & 0x1F) << 21) | ((rb & 0x1F) << 16) | (imm16 & 0xFFFF)


def dyno_enc_j(op, addr26=0):
    return ((op & 0x3F) << 26) | (addr26 & 0x3FFFFFF)


def dyno_enc_b(op, rb=0, imm16=0):
    return ((op & 0x3F) << 26) | ((rb & 0x1F) << 16) | (imm16 & 0xFFFF)


def dyno_li32(ra, val32):
    lo = val32 & 0xFFFF
    hi = (val32 >> 16) & 0xFFFF
    if hi == 0:
        return [dyno_enc_i(D_LI, ra=ra, imm16=lo)]
    if lo == 0:
        return [dyno_enc_i(D_LUI, ra=ra, imm16=hi)]
    return [
        dyno_enc_i(D_LUI, ra=ra, imm16=hi),
        dyno_enc_i(D_ORI, ra=ra, rb=ra, imm16=lo),
    ]


class DynoAsm:
    """Assembler for DynoPuter with hardware-safe branch encoding."""

    def __init__(self):
        self.items = []
        self.labels = {}

    @property
    def pc(self):
        return len(self.items)

    def label(self, name):
        assert name not in self.labels, f"duplicate label {name}"
        self.labels[name] = self.pc
        return self

    def raw(self, w):
        self.items.append(w & M32)
        return self

    def _late(self, fn):
        self.items.append(fn)
        return self

    def nop(self): return self.raw(dyno_enc_r(D_NOP))
    def halt(self): return self.raw(dyno_enc_r(D_HALT))
    def add(self, a, b, c): return self.raw(dyno_enc_r(D_ADD, a, b, c))
    def sub(self, a, b, c): return self.raw(dyno_enc_r(D_SUB, a, b, c))
    def mul(self, a, b, c): return self.raw(dyno_enc_r(D_MUL, a, b, c))
    def xor(self, a, b, c): return self.raw(dyno_enc_r(D_XOR, a, b, c))
    def and_(self, a, b, c): return self.raw(dyno_enc_r(D_AND, a, b, c))
    def or_(self, a, b, c): return self.raw(dyno_enc_r(D_OR, a, b, c))
    def not_(self, a, b): return self.raw(dyno_enc_r(D_NOT, a, b))
    def shl(self, a, b, c): return self.raw(dyno_enc_r(D_SHL, a, b, c))
    def shr(self, a, b, c): return self.raw(dyno_enc_r(D_SHR, a, b, c))
    def sra(self, a, b, c): return self.raw(dyno_enc_r(D_SRA, a, b, c))
    def mov(self, a, b): return self.raw(dyno_enc_r(D_MOV, a, b))
    def slt(self, a, b, c): return self.raw(dyno_enc_r(D_SLT, a, b, c))
    def sltu(self, a, b, c): return self.raw(dyno_enc_r(D_SLTU, a, b, c))
    def div(self, a, b, c): return self.raw(dyno_enc_r(D_DIV, a, b, c))
    def divu(self, a, b, c): return self.raw(dyno_enc_r(D_DIVU, a, b, c))
    def mod(self, a, b, c): return self.raw(dyno_enc_r(D_MOD, a, b, c))
    def modu(self, a, b, c): return self.raw(dyno_enc_r(D_MODU, a, b, c))
    def in_(self, a): return self.raw(dyno_enc_r(D_IN, a))
    def out(self, b): return self.raw(dyno_enc_r(D_OUT, 0, b))
    def push(self, b): return self.raw(dyno_enc_r(D_PUSH, 0, b))
    def pop(self, a): return self.raw(dyno_enc_r(D_POP, a))
    def ret(self): return self.raw(dyno_enc_r(D_RET))
    def jmpr(self, b): return self.raw(dyno_enc_r(D_JMPR, 0, b))
    def callr(self, b): return self.raw(dyno_enc_r(D_CALLR, 0, b))

    def addi(self, a, b, imm): return self.raw(dyno_enc_i(D_ADDI, a, b, imm))
    def andi(self, a, b, imm): return self.raw(dyno_enc_i(D_ANDI, a, b, imm))
    def ori(self, a, b, imm): return self.raw(dyno_enc_i(D_ORI, a, b, imm))
    def xori(self, a, b, imm): return self.raw(dyno_enc_i(D_XORI, a, b, imm))
    def shli(self, a, b, imm): return self.raw(dyno_enc_i(D_SHLI, a, b, imm))
    def shri(self, a, b, imm): return self.raw(dyno_enc_i(D_SHRI, a, b, imm))
    def srai(self, a, b, imm): return self.raw(dyno_enc_i(D_SRAI, a, b, imm))
    def slti(self, a, b, imm): return self.raw(dyno_enc_i(D_SLTI, a, b, imm))
    def sltiu(self, a, b, imm): return self.raw(dyno_enc_i(D_SLTIU, a, b, imm))
    def li(self, a, imm): return self.raw(dyno_enc_i(D_LI, a, 0, imm))
    def lui(self, a, imm): return self.raw(dyno_enc_i(D_LUI, a, 0, imm))
    def lw(self, a, b, imm=0): return self.raw(dyno_enc_i(D_LW, a, b, imm))
    def sw(self, a, b, imm=0): return self.raw(dyno_enc_i(D_SW, a, b, imm))

    def li32(self, a, value):
        for w in dyno_li32(a, value):
            self.raw(w)
        return self

    def jmp(self, target):
        if isinstance(target, int):
            return self.raw(dyno_enc_j(D_JMP, target))
        return self._late(lambda pc, L, t=target: dyno_enc_j(D_JMP, L[t]))

    def call(self, target):
        if isinstance(target, int):
            return self.raw(dyno_enc_j(D_CALL, target))
        return self._late(lambda pc, L, t=target: dyno_enc_j(D_CALL, L[t]))

    def _br(self, op, rb, rc, target):
        def enc(pc, L):
            off = (L[target] if isinstance(target, str) else target) - pc
            if off < 0:
                assert rc == 31, f"Backward branch requires rc=31 in DynoPuter (got rc={rc})"
                assert -2048 <= off < 0
                return ((op & 0x3F) << 26) | ((rb & 31) << 16) | (off & 0xFFFF)
            assert rc in (0, 1), f"Forward branch with rc={rc} jumps >=0x1000 into MMIO!"
            assert 0 <= off < 2048
            return ((op & 0x3F) << 26) | ((rb & 31) << 16) | ((rc & 31) << 11) | (off & 0x7FF)
        return self._late(enc)

    def beq(self, rb, rc, t): return self._br(D_BEQ, rb, rc, t)
    def bne(self, rb, rc, t): return self._br(D_BNE, rb, rc, t)
    def blt(self, rb, rc, t): return self._br(D_BLT, rb, rc, t)
    def bge(self, rb, rc, t): return self._br(D_BGE, rb, rc, t)
    def bltu(self, rb, rc, t): return self._br(D_BLTU, rb, rc, t)
    def bgeu(self, rb, rc, t): return self._br(D_BGEU, rb, rc, t)

    def assemble(self):
        return [(it(pc, self.labels) if callable(it) else it) & M32 for pc, it in enumerate(self.items)]


def s32(x):
    x &= M32
    return x - (1 << 32) if x & 0x80000000 else x


def sext16(x):
    x &= M16
    return (x | 0xFFFF0000) if x & 0x8000 else x


def _tdiv(a, b):
    q = abs(a) // abs(b)
    return -q if (a < 0) != (b < 0) else q


def dyno_rr_model(op, b, c):
    b &= M32
    c &= M32
    if op == D_ADD: return (b + c) & M32
    if op == D_SUB: return (b - c) & M32
    if op == D_MUL: return (b * c) & M32
    if op == D_XOR: return b ^ c
    if op == D_AND: return b & c
    if op == D_OR: return b | c
    if op == D_NOT: return (~b) & M32
    if op == D_SHL: return (b << (c & 31)) & M32
    if op == D_SHR: return b >> (c & 31)
    if op == D_SRA: return (s32(b) >> (c & 31)) & M32
    if op == D_MOV: return b
    if op == D_SLT: return int(s32(b) < s32(c))
    if op == D_SLTU: return int(b < c)
    if op == D_DIVU: return M32 if c == 0 else b // c
    if op == D_MODU: return b if c == 0 else b % c
    if op == D_DIV:
        if c == 0:
            return M32
        return _tdiv(s32(b), s32(c)) & M32
    if op == D_MOD:
        if c == 0:
            return b
        sb, sc = s32(b), s32(c)
        r = abs(sb) % abs(sc)
        return (-r if sb < 0 else r) & M32
    raise ValueError(op)


def dyno_ri_model(op, b, imm):
    b &= M32
    imm &= M16
    if op == D_ADDI: return (b + sext16(imm)) & M32
    if op == D_ANDI: return b & imm
    if op == D_ORI: return b | imm
    if op == D_XORI: return b ^ imm
    if op == D_SHLI: return (b << (imm & 31)) & M32
    if op == D_SHRI: return b >> (imm & 31)
    if op == D_SRAI: return (s32(b) >> (imm & 31)) & M32
    if op == D_SLTI: return int(s32(b) < s32(sext16(imm)))
    if op == D_SLTIU: return int(b < sext16(imm))
    raise ValueError(op)


def dyno_to_spi_bytes(start_addr, words):
    data = [start_addr & 0xFF]
    for w in words:
        data.extend([(w >> 24) & 0xFF, (w >> 16) & 0xFF, (w >> 8) & 0xFF, w & 0xFF])
    return data


def dyno_ui(cs_n=1, sclk=0, mosi=0, cpu_en=1, bsel=0, dbg=0):
    return (CORE_SEL_DYNO | (dbg << 6) | (bsel << 4) | (cpu_en << 3) | (mosi << 2) | (sclk << 1) | cs_n)


async def reset_dyno(dut, start_clk=True, uio_in=0x20, cpu_en=True, cycles=RESET_CYCLES):
    if start_clk:
        cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())
    dut.ena.value = 1
    dut.rst_n.value = 0
    drive_uio(dut, uio_in)
    drive_ui(dut, dyno_ui(cpu_en=int(cpu_en)))
    await ClockCycles(dut.clk, cycles)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 8)


async def dyno_spi_write(dut, data_bytes, phases=DYNO_PHASES, release=True, abort_after_bits=None, check_prog_active=False):
    lo_a, hi, lo_b = phases
    base_ui = P.ui & ~0x07
    drive_ui(dut, base_ui)  # spi_cs_n = 0
    await ClockCycles(dut.clk, lo_a)
    if check_prog_active:
        assert (uio_out(dut) & 0x04) == 0x04, "prog_active did not assert"
    sent = 0
    for byte in data_bytes:
        for bit in range(7, -1, -1):
            if abort_after_bits is not None and sent >= abort_after_bits:
                break
            mosi = ((byte >> bit) & 1) << 2
            drive_ui(dut, base_ui | mosi)
            await ClockCycles(dut.clk, lo_a)
            drive_ui(dut, base_ui | mosi | 0x02)
            await ClockCycles(dut.clk, hi)
            drive_ui(dut, base_ui | mosi)
            await ClockCycles(dut.clk, lo_b)
            sent += 1
        else:
            continue
        break
    await ClockCycles(dut.clk, lo_b + 4)
    if release:
        drive_ui(dut, base_ui | 0x01)
        await ClockCycles(dut.clk, 6)
        if check_prog_active:
            assert (uio_out(dut) & 0x04) == 0x00, "prog_active did not deassert"


async def dyno_read_out32(dut, debug_pc=False):
    """Combinational mux readout (byte_select + debug_select) via settle(), verifying X/Z-free outputs."""
    saved = P.ui
    dbg = 0x40 if debug_pc else 0x00
    val = 0
    for b in range(4):
        set_ui_bits(dut, 0x70, dbg | (b << 4))
        await settle(dut)
        val |= (uo(dut) & 0xFF) << (8 * b)
    drive_ui(dut, saved)
    await settle(dut)
    return val


async def dyno_wait_halt(dut, max_cycles=DYNO_HALT_TIMEOUT, step=2):
    waited = 0
    while waited < max_cycles:
        await ClockCycles(dut.clk, step)
        waited += step
        if (uio_out(dut) & 0x01) == 1:
            await ClockCycles(dut.clk, 4)
            return waited
    raise AssertionError(f"DynoPuter did not halt within {max_cycles} cycles (uio_out={uio_out(dut):#04x})")


class OutMonitor:
    """Background capture of every DynoPuter OUT instruction via out_sig (uio_out[1])."""

    def __init__(self, dut):
        self.dut = dut
        self.outs = []
        self.task = cocotb.start_soon(self._run())

    async def _run(self):
        dut = self.dut
        while True:
            await RisingEdge(dut.clk)
            v = dut.uio_out.value
            if v.is_resolvable and ((int(v) >> 1) & 1):
                await ClockCycles(dut.clk, 1)
                self.outs.append(await dyno_read_out32(dut))

    def stop(self):
        self.task.cancel()


async def dyno_run_monitored(dut, words, *, uio_in=0x20, timeout=DYNO_HALT_TIMEOUT, reset=True, start_addr=0):
    if reset:
        await reset_dyno(dut, start_clk=False, uio_in=uio_in)
    mon = OutMonitor(dut)
    await dyno_spi_write(dut, dyno_to_spi_bytes(start_addr, words))
    await dyno_wait_halt(dut, max_cycles=timeout)
    await ClockCycles(dut.clk, 6)
    outs = list(mon.outs)
    mon.stop()
    return outs


class UartTxRecorder:
    """Sample uio_out[4] every clk and verify full 8N1 framing + baud-grid bit boundaries."""

    def __init__(self, dut):
        self.dut = dut
        self.levels = []
        self.task = cocotb.start_soon(self._run())

    async def _run(self):
        while True:
            await RisingEdge(self.dut.clk)
            v = self.dut.uio_out.value
            self.levels.append((int(v) >> 4) & 1 if v.is_resolvable else None)

    def stop(self):
        self.task.cancel()

    def decode(self, baud):
        L = self.levels
        got, problems = [], []
        i = 1
        while i < len(L):
            if L[i] == 0 and L[i - 1] == 1:
                last = i + baud * 10
                if last > len(L):
                    problems.append(f"truncated frame at cycle {i}")
                    break
                bits = [L[i + baud * k + baud // 2] for k in range(10)]
                if bits[0] != 0:
                    problems.append(f"bad start bit at {i}")
                if bits[9] != 1:
                    problems.append(f"bad stop bit at {i}")
                got.append(sum(b << k for k, b in enumerate(bits[1:9])))
                run = 0
                while i + run < len(L) and L[i + run] == 0:
                    run += 1
                    if run > baud * 9:
                        break
                if bits[1] == 1 and abs(run - baud) > 1:
                    problems.append(f"start bit lasted {run} clk, expected {baud}")
                i = last
            else:
                i += 1
        return got, problems


async def uart_send_rx_byte(dut, byte_val, baud_div, stop_bit=1):
    """Drive 8N1 UART frame into uio_in[5]. When stop_bit=0, release after midpoint so STATE_IDLE doesn't see a new start bit."""
    set_uio_bits(dut, 0x20, 0)
    await ClockCycles(dut.clk, baud_div)
    for i in range(8):
        set_uio_bits(dut, 0x20, 0x20 if (byte_val >> i) & 1 else 0)
        await ClockCycles(dut.clk, baud_div)
    set_uio_bits(dut, 0x20, 0x20 if stop_bit else 0)
    await ClockCycles(dut.clk, (baud_div + 4) if stop_bit else max(2, baud_div // 2 + 1))
    set_uio_bits(dut, 0x20, 0x20)
    await ClockCycles(dut.clk, 6)


async def uart_recv_tx_byte(dut, baud_div, max_wait_cycles=300):
    for _ in range(max_wait_cycles):
        await ClockCycles(dut.clk, 1)
        if ((uio_out(dut) >> 4) & 1) == 0:
            break
    else:
        raise AssertionError("Timed out waiting for UART TX start bit")
    await ClockCycles(dut.clk, max(1, baud_div // 2))
    assert ((uio_out(dut) >> 4) & 1) == 0, "UART TX start bit glitch"
    rx = 0
    for i in range(8):
        await ClockCycles(dut.clk, baud_div)
        rx |= (((uio_out(dut) >> 4) & 1) << i)
    await ClockCycles(dut.clk, baud_div)
    assert ((uio_out(dut) >> 4) & 1) == 1, "UART TX stop bit was not 1"
    return rx


async def uart_loopback(dut):
    """Wire uio_out[4] (TX) -> uio_in[5] (RX) continuously with 1-clk delay."""
    while True:
        await RisingEdge(dut.clk)
        v = dut.uio_out.value
        if v.is_resolvable:
            set_uio_bits(dut, 0x20, 0x20 if ((int(v) >> 4) & 1) else 0)


# ============================================================================
# AceputerV2 Tests
# ============================================================================

@cocotb.test()
async def test_ace_reset_idle(dut):
    await reset_ace(dut)
    await ClockCycles(dut.clk, 20)
    assert uio_oe(dut) == 0x00 and uo(dut) == 0x00

    for junk in [0x00000000, 0x12345678, ACE_END_PROG, 0xFFFFFFFF]:
        rx = await ace_send_word(dut, junk)
        assert rx == 0
    await ClockCycles(dut.clk, 30)
    assert uio_oe(dut) == 0x00 and uo(dut) == 0x00

    prog = [
        ace_ctrl(ACE_LDI, 1, imm=0x00A5),
        ace_ctrl(ACE_OUT, rs1=1, rs2=0),
        ACE_HALT,
    ]
    assert await ace_run_program(dut, prog, 1, do_reset=False) == [0x000000A5]


@cocotb.test()
async def test_ace_r0_and_all_alu_ops(dut):
    prog = [
        ace_ctrl(ACE_LDI, 0, imm=0x1234),
        ace_ctrl(ACE_LDI, 1, imm=0x000F),
        ace_ctrl(ACE_MOV, 0, rs1=1),
        ace_alui(ACE_ADD, 0, 1, imm=0x0005),
        ace_alu(ACE_OR, 0, 1, 1),
        ace_ctrl(ACE_JAL, 0, imm=2),
        ace_ctrl(ACE_LDI, 2, imm=0x0BAD),
        ace_ctrl(ACE_LDI, 2, imm=0x3FFF),
        ace_alui(ACE_SHL, 2, 2, imm=2),
        ace_alui(ACE_ADD, 3, 2, imm=5),
        ace_alui(ACE_ADC, 4, 0, imm=0x0010),
        ace_alui(ACE_ADC, 5, 0, imm=0x0010),
        ace_ctrl(ACE_OUT, rs1=0, rs2=3),
        ace_ctrl(ACE_OUT, rs1=4, rs2=5),
        ace_alu(ACE_CMP, 5, 4, 3),
        ace_alu(ACE_NOT, 6, 0, 0),
        ace_alui(ACE_SHL, 7, 1, imm=12),
        ace_alui(ACE_ASR, 8, 7, imm=4),
        ace_alui(ACE_SHR, 9, 7, imm=4),
        ace_alui(ACE_SHL, 10, 7, imm=0),
        ace_alu(ACE_AND, 11, 8, 9),
        ace_alu(ACE_XOR, 12, 8, 9),
        ace_alu(0xF, 13, 1, 2),
        ace_ctrl(ACE_OUT, rs1=5, rs2=6),
        ace_ctrl(ACE_OUT, rs1=8, rs2=9),
        ace_ctrl(ACE_OUT, rs1=10, rs2=11),
        ace_ctrl(ACE_OUT, rs1=12, rs2=13),
        ACE_HALT,
    ]
    assert await ace_run_program(dut, prog, 6, extra_wait=400) == [
        0x00010000,
        0x00100011,
        0xFFFF0010,
        0x0F00FF00,
        0x0F00F000,
        0x0043F000,
    ]


@cocotb.test()
async def test_ace_all_branch_conditions(dut):
    prog = [
        ace_ctrl(ACE_LDI, 1, imm=1),
        ace_ctrl(ACE_LDI, 2, imm=2),
        ace_alui(ACE_SUB, 3, 0, imm=1),
        ace_ctrl(ACE_LDI, 4, imm=0x2000),
        ace_alu(ACE_SHL, 4, 4, 2),
        ace_ctrl(ACE_LDI, 10, imm=0),
        ace_alu(ACE_CMP, 0, 1, 1),
        ace_ctrl(ACE_BR, rd=C_EQ, imm=9),
        ACE_HALT,
        ace_ctrl(ACE_BR, rd=C_NE, imm=100),
        ace_ctrl(ACE_BR, rd=C_CS, imm=12),
        ACE_HALT,
        ace_ctrl(ACE_BR, rd=C_HI, imm=100),
        ace_ctrl(ACE_BR, rd=C_LS, imm=15),
        ACE_HALT,
        ace_ctrl(ACE_BR, rd=C_PL, imm=17),
        ACE_HALT,
        ace_ctrl(ACE_BR, rd=C_VC, imm=19),
        ACE_HALT,
        ace_ctrl(ACE_BR, rd=C_GE, imm=21),
        ACE_HALT,
        ace_ctrl(ACE_BR, rd=C_LE, imm=23),
        ACE_HALT,
        ace_alu(ACE_CMP, 0, 1, 2),
        ace_ctrl(ACE_BR, rd=C_CC, imm=26),
        ACE_HALT,
        ace_ctrl(ACE_BR, rd=C_NE, imm=28),
        ACE_HALT,
        ace_ctrl(ACE_BR, rd=C_MI, imm=30),
        ACE_HALT,
        ace_ctrl(ACE_BR, rd=C_LT, imm=32),
        ACE_HALT,
        ace_alu(ACE_CMP, 0, 2, 1),
        ace_ctrl(ACE_BR, rd=C_HI, imm=35),
        ACE_HALT,
        ace_ctrl(ACE_BR, rd=C_GT, imm=37),
        ACE_HALT,
        ace_ctrl(ACE_BR, rd=C_GE, imm=39),
        ACE_HALT,
        ace_alui(ACE_SUB, 0, 4, imm=1),
        ace_ctrl(ACE_BR, rd=C_VS, imm=42),
        ACE_HALT,
        ace_ctrl(ACE_BR, rd=C_NEVER, imm=100),
        ace_ctrl(ACE_BR, rd=C_AL, imm=45),
        ACE_HALT,
        ace_ctrl(ACE_BR, rd=15, imm=100),
        ace_ctrl(ACE_LDI, 10, imm=0x2ACE),
        ace_ctrl(ACE_OUT, rs1=10, rs2=0),
        ACE_HALT,
    ]
    assert await ace_run_program(dut, prog, 1, extra_wait=400) == [0x00002ACE]


@cocotb.test()
async def test_ace_flags_and_randomized_alu(dut):
    """Verify Z, N, C, V flag capture + 16-bit ALU results across edge & seeded random pairs."""
    rng = random.Random(2026)
    cases = [
        (ACE_ADD, 0x7FFF, 1),
        (ACE_SUB, 0x8000, 1),
        (ACE_ADD, 0xFFFF, 1),
        (ACE_SUB, 0x1234, 0x1234),
        (ACE_AND, 0xAAAA, 0x5555),
        (ACE_OR,  0x8000, 0x0001),
        (ACE_XOR, 0xFFFF, 0xFFFF),
        (ACE_NOT, 0x0000, 0),
        (ACE_SHL, 0x0001, 15),
        (ACE_SHR, 0x8000, 15),
        (ACE_ASR, 0x8000, 4),
    ]
    all_ops = [ACE_ADD, ACE_SUB, ACE_AND, ACE_OR, ACE_XOR, ACE_NOT, ACE_SHL, ACE_SHR, ACE_ASR]
    for op in all_ops:
        a = rng.randint(0, M16)
        b = rng.randint(0, 15) if op in (ACE_SHL, ACE_SHR, ACE_ASR) else rng.randint(0, M16)
        cases.append((op, a, b))

    for b_idx in range(0, len(cases), 6):
        batch = cases[b_idx:b_idx + 6]
        asm = AceAsm()
        expected = []
        for idx, (op, a, b) in enumerate(batch):
            asm.ld16(1, a)
            asm.ld16(2, b)
            asm.alu(op, 3, 1, 2)
            ace_flag_capture(asm, f"b{b_idx}_{idx}", rz=10, rn=11, rc=12, rv=13)
            asm.out(3, 10)
            r_exp, (z, n, c, v) = ace_alu_model(op, a, b)
            expected.append(pair(r_exp, z | (n << 1) | (c << 2) | (v << 3)))
        if b_idx == 0:
            asm.ld16(1, 0xFFFF)
            asm.ldi(2, 1)
            asm.alu(ACE_ADD, 3, 1, 2)
            asm.ldi(4, 0x0020)
            asm.alu(ACE_ADC, 5, 4, 2)
            asm.alu(ACE_ADC, 6, 4, 2)
            asm.out(5, 6)
            expected.append(pair(0x0022, 0x0021))
        asm.halt()
        prog = asm.assemble()
        assert len(prog) < ACE_MAX_WORDS
        assert await ace_run_program(dut, prog, len(expected), start_clk=(b_idx == 0), extra_wait=200) == expected


@cocotb.test()
async def test_ace_jal_jalr_and_auto_start_256(dut):
    prog = [
        ace_ctrl(ACE_JAL, 1, imm=4),
        ace_ctrl(ACE_LDI, 3, imm=0x1111),
        ace_alui(ACE_ADD, 4, 3, imm=0x0022),
        ace_ctrl(ACE_BR, rd=C_AL, imm=8),
        ace_ctrl(ACE_LDI, 2, imm=0x00AA),
        ace_ctrl(ACE_JALR, 5, rs1=1, imm=0),
        ace_ctrl(ACE_LDI, 2, imm=0x0BAD),
        ACE_HALT,
        ace_ctrl(ACE_OUT, rs1=4, rs2=5),
        ACE_HALT,
    ]
    assert await ace_run_program(dut, prog, 1, extra_wait=300) == [0x00061133]

    # 256-word auto-start without ACE_END_PROG
    await reset_ace(dut, start_clk=False)
    await ace_send_word(dut, ACE_MAGIC)
    full_prog = [ace_ctrl(ACE_NOP)] * 253 + [
        ace_ctrl(ACE_LDI, 1, imm=0x0256),
        ace_ctrl(ACE_OUT, rs1=1, rs2=0),
        ACE_HALT,
    ]
    assert len(full_prog) == 256
    for w in full_prog:
        await ace_send_word(dut, w, sclk_half_clks=4, cs_pad_clks=4)
    await ClockCycles(dut.clk, 16000)
    assert await ace_send_word(dut, 0) == 0x00000256


@cocotb.test()
async def test_ace_qspi_stream_and_aborts(dut):
    """Test continuous CS-low QSPI stream + partial-nibble aborts in IDLE, PROGRAM, and mid-TX."""
    await reset_ace(dut)

    # 1. Partial-nibble abort in IDLE (must not corrupt subsequent MAGIC word)
    await ace_xfer_abort(dut, nibbles=5, word=0x2856A7BC)
    await ace_xfer_abort(dut, nibbles=3, word=0xFFFFFFFF)

    # 2. Continuous stream upload (CS held low across MAGIC + program + END_PROG)
    # Also include 2 OUT instructions so we can test mid-TX CS abort on OUT #1!
    asm = AceAsm()
    asm.ldi(1, 0x1234)
    asm.ld16(2, 0x5678)
    asm.out(1, 2)
    asm.ldi(3, 0x0ABC)
    asm.out(3, 0)
    asm.halt()
    prog = asm.assemble()

    await ace_stream(dut, [ACE_MAGIC] + prog + [ACE_END_PROG])
    await ClockCycles(dut.clk, 600)

    # Abort after 3 nibbles of OUT #1 (expects top 3 nibbles 0x567 = (0x56781234 >> 20))
    partial_rx = await ace_xfer_abort(dut, nibbles=3, word=0)
    assert partial_rx == 0x567, f"Expected top 3 nibbles 0x567, got {partial_rx:#x}"
    # MISO must immediately return to 0 after CS_N abort
    await ClockCycles(dut.clk, 10)
    assert uo(dut) == 0x00

    # Wait for OUT #2 and read it completely
    await ClockCycles(dut.clk, 500)
    out2 = await ace_send_word(dut, 0)
    assert out2 == 0x00000ABC, f"Expected OUT #2=0x00000ABC after mid-TX abort, got {out2:#010x}"

    # 3. Partial-nibble abort inside PROGRAM phase between instructions
    await reset_ace(dut, start_clk=False)
    await ace_send_word(dut, ACE_MAGIC)
    await ace_send_word(dut, ace_ctrl(ACE_LDI, 1, imm=0x0077))
    await ace_xfer_abort(dut, nibbles=4, word=0xDEADBEEF)  # aborted half-word must be discarded
    await ace_send_word(dut, ace_ctrl(ACE_OUT, rs1=1, rs2=0))
    await ace_send_word(dut, ACE_END_PROG)
    await ClockCycles(dut.clk, 500)
    assert await ace_send_word(dut, 0) == 0x00000077


@cocotb.test()
async def test_ace_sram_load_store_edge_cases(dut):
    prog = [
        ace_ctrl(ACE_LDI, 1, imm=0x1055),
        ace_ctrl(ACE_LDI, 2, imm=0x2AAA),
        ace_ctrl(ACE_LDI, 3, imm=0x00A0),
        ace_ctrl(ACE_LDI, 4, imm=0x0100),
        ace_ctrl(ACE_STORE, rs1=3, rs2=1, imm=0x004),
        ace_ctrl(ACE_STORE, rs1=4, rs2=2, imm=0x0A4),
        ace_ctrl(ACE_LOAD, 5, rs1=3, imm=0x004),
        ace_ctrl(ACE_LOAD, 6, rs1=0, imm=0x1A4),
        ace_ctrl(ACE_OUT, rs1=5, rs2=6),
        ace_ctrl(ACE_LDI, 7, imm=0x3333),
        ace_ctrl(ACE_STORE, rs1=0, rs2=7, imm=0x0FF),
        ace_ctrl(ACE_LOAD, 8, rs1=0, imm=0x0FF),
        ace_ctrl(ACE_LDI, 9, imm=0x2222),
        ace_ctrl(ACE_STORE, rs1=0, rs2=9, imm=0x1FF),
        ace_ctrl(ACE_LOAD, 10, rs1=0, imm=0x1FF),
        ace_ctrl(ACE_OUT, rs1=8, rs2=10),
        ACE_HALT,
    ]
    assert await ace_run_program(dut, prog, 2, extra_wait=400) == [0x2AAA1055, 0x22223333]


@cocotb.test()
async def test_ace_cordic_all_modes_edge_cases(dut):
    prog = [
        ace_ctrl(ACE_LDI, 1, imm=0x0000),
        ace_ctrl(ACE_LDI, 2, imm=0x2000),
        ace_ctrl(ACE_LDI, 3, imm=0x1000),
        ace_alu(ACE_SUB, 4, 0, 2),
        ace_alui(ACE_SHL, 5, 2, imm=1),
        ace_alu(ACE_ADD, 6, 2, 5),
        ace_ctrl(ACE_LDI, 14, imm=0x1800),
        ace_accel(CORDIC_SINCOS, rd1=7, rs1=1, rd2=8),
        ace_ctrl(ACE_OUT, rs1=7, rs2=8),
        ace_accel(CORDIC_SINCOS, rd1=7, rs1=2, rd2=8),
        ace_ctrl(ACE_OUT, rs1=7, rs2=8),
        ace_accel(CORDIC_SINCOS, rd1=7, rs1=4, rd2=8),
        ace_ctrl(ACE_OUT, rs1=7, rs2=8),
        ace_accel(CORDIC_ATAN, rd1=7, rs1=2, rs2=2, rd2=8),
        ace_ctrl(ACE_OUT, rs1=7, rs2=8),
        ace_accel(CORDIC_ATAN, rd1=7, rs1=4, rs2=4, rd2=8),
        ace_ctrl(ACE_OUT, rs1=7, rs2=8),
        ace_accel(CORDIC_MAG, rd1=7, rs1=0, rs2=0, rd2=8),
        ace_ctrl(ACE_OUT, rs1=7, rs2=8),
        ace_accel(CORDIC_MAG, rd1=7, rs1=14, rs2=2, rd2=8),
        ace_ctrl(ACE_OUT, rs1=7, rs2=8),
        ace_accel(CORDIC_ROT, rd1=7, rs1=2, rs2=0, rd2=8, rs3=6),
        ace_ctrl(ACE_OUT, rs1=7, rs2=8),
        ace_accel(CORDIC_MUL, rd1=7, rs1=2, rs2=14, rd2=8, rs3=4),
        ace_ctrl(ACE_OUT, rs1=7, rs2=8),
        ace_accel(CORDIC_MUL, rd1=7, rs1=4, rs2=4, rd2=8, rs3=0),
        ace_ctrl(ACE_OUT, rs1=7, rs2=8),
        ace_accel(CORDIC_DIV, rd1=7, rs1=14, rs2=2, rd2=8, rs3=4, aid=CORDIC_ACCEL),
        ace_ctrl(ACE_OUT, rs1=7, rs2=8),
        ace_accel(CORDIC_DIV, rd1=7, rs1=4, rs2=4, rd2=8, rs3=2, aid=CORDIC_ACCEL),
        ace_ctrl(ACE_OUT, rs1=7, rs2=8),
        ace_accel(CORDIC_DIV, rd1=7, rs1=0, rs2=0, rd2=8, rs3=2, aid=CORDIC_ACCEL),
        ace_ctrl(ACE_OUT, rs1=7, rs2=8),
        ace_accel(CORDIC_MUL, rd1=0, rs1=2, rs2=2, rd2=0, rs3=2),
        ace_ctrl(ACE_OUT, rs1=0, rs2=0),
        ACE_HALT,
    ]
    res = await ace_run_program(dut, prog, 14, extra_wait=400)

    def u16_to_s(val):
        return val - 0x10000 if val >= 0x8000 else val

    assert abs(u16_to_s(res[0] & 0xFFFF) - 0x4000) <= 4 and abs(u16_to_s(res[0] >> 16)) <= 4
    assert res[1] == 0x2D412D41
    assert res[2] == 0xD2BF2D41
    assert abs((res[3] & 0xFFFF) - 0x2000) <= 4 and abs((res[3] >> 16) - 0x4A86) <= 4
    assert abs((res[4] & 0xFFFF) - 0xA000) <= 4 and abs((res[4] >> 16) - 0x4A86) <= 4
    assert (res[5] & 0xFFFF) == 0x0000
    assert res[6] == 0x25C82800
    rot_x = res[7] & 0xFFFF
    rot_y = (res[7] >> 16) & 0xFFFF
    assert abs(rot_x - 0xD2BF) <= 0x1800 and abs(rot_y - 0x2D41) <= 0x1800
    assert res[8] == 0x00000C00   # mul: 0.5 * 0.375 = 0.1875 (0x0C00), OUT_B = 0
    assert res[9] == 0x00001000   # mul: (-0.5) * (-0.5) = +0.25 (0x1000), OUT_B = 0
    assert res[10] == 0x00003001  # div: 0.375 / 0.5 = 0.75 (0x3001), OUT_B = 0
    assert res[11] == 0x00004001  # div: (-0.5) / (-0.5) = +1.0 (0x4001), OUT_B = 0
    assert res[12] == 0x00000000
    assert res[13] == 0x00000000


# ============================================================================
# DynoPuter Tests
# ============================================================================

@cocotb.test()
async def test_dyno_reset_r0_and_all_alu_shifts(dut):
    await reset_dyno(dut)
    assert uio_oe(dut) == 0b00010111

    prog = [
        dyno_enc_i(DYNO_LI, ra=0, imm16=0x1234),
        dyno_enc_i(DYNO_ADDI, ra=0, rb=0, imm16=0x0007),
        dyno_enc_r(DYNO_ADD, ra=0, rb=0, rc=0),
        dyno_enc_r(DYNO_OUT, rb=0),  # Monitored by OutMonitor -> must pulse 0!
        dyno_enc_i(DYNO_LI, ra=1, imm16=0x0010),
        dyno_enc_i(DYNO_ADDI, ra=3, rb=1, imm16=0xFFF6),
        dyno_enc_r(DYNO_SUB, ra=4, rb=3, rc=1),
        dyno_enc_r(DYNO_MOV, ra=5, rb=4),
        dyno_enc_r(DYNO_NOT, ra=6, rb=5),
        dyno_enc_i(DYNO_OR_IMM, ra=7, rb=6, imm16=0x00F0),
        dyno_enc_i(DYNO_AND_IMM, ra=8, rb=7, imm16=0x0055),
        dyno_enc_i(DYNO_XOR_IMM, ra=9, rb=8, imm16=0x00FF),
        dyno_enc_r(DYNO_AND, ra=10, rb=7, rc=8),
        dyno_enc_r(DYNO_OR, ra=11, rb=10, rc=9),
        dyno_enc_r(DYNO_XOR, ra=12, rb=11, rc=8),
        dyno_enc_i(DYNO_LUI, ra=13, imm16=0x8000),
        dyno_enc_i(DYNO_SRAI, ra=14, rb=13, imm16=4),
        dyno_enc_i(DYNO_SHRI, ra=15, rb=13, imm16=4),
        dyno_enc_i(DYNO_SHLI, ra=16, rb=15, imm16=1),
        dyno_enc_i(DYNO_LI, ra=17, imm16=31),
        dyno_enc_r(DYNO_SRA, ra=18, rb=13, rc=17),
        dyno_enc_r(DYNO_SHR, ra=19, rb=13, rc=17),
        dyno_enc_i(DYNO_LI, ra=20, imm16=4),
        dyno_enc_r(DYNO_SHL, ra=21, rb=19, rc=20),
        dyno_enc_r(DYNO_SLT, ra=22, rb=18, rc=19),
        dyno_enc_r(DYNO_SLTU, ra=23, rb=18, rc=19),
        dyno_enc_i(DYNO_SLTI, ra=24, rb=19, imm16=0xFFFF),
        dyno_enc_i(DYNO_SLTIU, ra=25, rb=19, imm16=0xFFFF),
        dyno_enc_r(DYNO_ADD, ra=26, rb=12, rc=21),
        dyno_enc_i(DYNO_SHLI, ra=22, rb=22, imm16=8),
        dyno_enc_i(DYNO_SHLI, ra=23, rb=23, imm16=9),
        dyno_enc_i(DYNO_SHLI, ra=24, rb=24, imm16=10),
        dyno_enc_i(DYNO_SHLI, ra=25, rb=25, imm16=11),
        dyno_enc_r(DYNO_OR, ra=26, rb=26, rc=22),
        dyno_enc_r(DYNO_OR, ra=26, rb=26, rc=23),
        dyno_enc_r(DYNO_OR, ra=26, rb=26, rc=24),
        dyno_enc_r(DYNO_OR, ra=26, rb=26, rc=25),
        dyno_enc_r(DYNO_XOR, ra=26, rb=26, rc=14),
        dyno_enc_r(DYNO_XOR, ra=26, rb=26, rc=16),
        dyno_enc_r(DYNO_OUT, rb=26),
        dyno_enc_r(DYNO_HALT),
    ]
    outs = await dyno_run_monitored(dut, prog, reset=False)
    assert outs == [0x00000000, 0xE80009BE], f"Expected [0, 0xE80009BE], got {[hx(x) for x in outs]}"


@cocotb.test()
async def test_dyno_all_branches_jumps_and_nested_stack(dut):
    await reset_dyno(dut)
    prog = [
        dyno_enc_i(DYNO_LI, ra=1, imm16=0),
        dyno_enc_i(DYNO_LI, ra=3, imm16=4),
        dyno_enc_i(DYNO_ADDI, ra=4, rb=0, imm16=0xFFFF),
        dyno_enc_i(DYNO_LI, ra=5, imm16=1),
        dyno_enc_i(DYNO_LI, ra=31, imm16=0),
        dyno_enc_r(DYNO_ADD, ra=1, rb=1, rc=3),
        dyno_enc_i(DYNO_ADDI, ra=3, rb=3, imm16=0xFFFF),
        dyno_enc_b(DYNO_BNE, rb=3, imm16=0xFFFE),
        dyno_enc_b(DYNO_BEQ, rb=1, imm16=20),
        dyno_enc_b(DYNO_BEQ, rb=3, imm16=2),
        dyno_enc_j(DYNO_JMP, addr26=32),
        dyno_enc_b(DYNO_BLT, rb=5, imm16=17),
        dyno_enc_b(DYNO_BLT, rb=4, imm16=2),
        dyno_enc_j(DYNO_JMP, addr26=32),
        dyno_enc_b(DYNO_BGE, rb=4, imm16=14),
        dyno_enc_b(DYNO_BGE, rb=5, imm16=2),
        dyno_enc_j(DYNO_JMP, addr26=32),
        dyno_enc_i(DYNO_LI, ra=31, imm16=2),
        dyno_enc_j(DYNO_JMP, addr26=21),
        dyno_enc_j(DYNO_JMP, addr26=22),
        dyno_enc_j(DYNO_JMP, addr26=32),
        dyno_enc_b(DYNO_BLTU, rb=5, imm16=0xFFFE),
        dyno_enc_b(DYNO_BLTU, rb=4, imm16=6),
        dyno_enc_b(DYNO_BGEU, rb=4, imm16=2),
        dyno_enc_j(DYNO_JMP, addr26=32),
        dyno_enc_b(DYNO_BGEU, rb=5, imm16=0xFFFB),
        dyno_enc_j(DYNO_CALL, addr26=35),
        dyno_enc_r(DYNO_ADD, ra=1, rb=1, rc=2),
        dyno_enc_i(DYNO_LI, ra=6, imm16=30),
        dyno_enc_r(DYNO_JMP_PTR, rb=6),
        dyno_enc_r(DYNO_OUT, rb=1),
        dyno_enc_r(DYNO_HALT),
        dyno_enc_i(DYNO_LI, ra=1, imm16=0xDEAD),
        dyno_enc_r(DYNO_OUT, rb=1),
        dyno_enc_r(DYNO_HALT),
        dyno_enc_r(DYNO_PUSH, rb=1),
        dyno_enc_i(DYNO_LI, ra=7, imm16=40),
        dyno_enc_r(DYNO_CALL_PTR, rb=7),
        dyno_enc_r(DYNO_POP, ra=8),
        dyno_enc_r(DYNO_RET),
        dyno_enc_i(DYNO_ADDI, ra=1, rb=1, imm16=32),
        dyno_enc_r(DYNO_RET),
    ]
    await dyno_spi_write(dut, dyno_to_spi_bytes(0x00, prog))
    await dyno_wait_halt(dut, max_cycles=1000)
    assert await dyno_read_out32(dut) == 298


@cocotb.test()
async def test_dyno_arbitrary_rc_branches_and_randomized_alu(dut):
    """Test all 6 branches with arbitrary (Rb, Rc) via mod-256 wrap + randomized ALU/RI model checks."""
    await reset_dyno(dut)

    # Part 1: All 6 branch opcodes comparing against nonzero Rc (R1=10 forward via mod-256 wrap <0x1000, R31=-2 backward)
    asm = DynoAsm()
    asm.li(1, 10)
    asm.li32(31, 0xFFFF_FFFE)
    asm.li(5, 0)
    asm.li(6, 10)
    asm.li(7, 3)
    asm.li32(8, 0xFFFF_FFFD)
    asm.li32(9, 0xFFFF_FFFF)

    fwd_checks = [
        ("beq_t",  lambda lbl: asm.beq(6, 1, lbl), True,  0),
        ("beq_f",  lambda lbl: asm.beq(7, 1, lbl), False, 1),
        ("bne_t",  lambda lbl: asm.bne(7, 1, lbl), True,  2),
        ("bne_f",  lambda lbl: asm.bne(6, 1, lbl), False, 3),
        ("blt_t",  lambda lbl: asm.blt(8, 1, lbl), True,  4),
        ("blt_f",  lambda lbl: asm.blt(6, 1, lbl), False, 5),
        ("bge_t",  lambda lbl: asm.bge(6, 1, lbl), True,  6),
        ("bge_f",  lambda lbl: asm.bge(8, 1, lbl), False, 7),
        ("bltu_t", lambda lbl: asm.bltu(7, 1, lbl), True, 8),
        ("bltu_f", lambda lbl: asm.bltu(8, 1, lbl), False, 9),
        ("bgeu_t", lambda lbl: asm.bgeu(8, 1, lbl), True, 10),
        ("bgeu_f", lambda lbl: asm.bgeu(7, 1, lbl), False, 11),
    ]
    for tag, br_fn, expect_taken, bit in fwd_checks:
        taken_lbl = f"{tag}_taken"
        done_lbl = f"{tag}_done"
        br_fn(taken_lbl)
        if not expect_taken:
            asm.ori(5, 5, 1 << bit)
        asm.jmp(done_lbl)
        asm.label(taken_lbl)
        if expect_taken:
            asm.ori(5, 5, 1 << bit)
        asm.jmp(done_lbl)
        asm.label(done_lbl)

    bwd_checks = [
        ("b_blt_t",  lambda lbl: asm.blt(8, 31, lbl),  12),
        ("b_bge_t",  lambda lbl: asm.bge(7, 31, lbl),  13),
        ("b_bltu_t", lambda lbl: asm.bltu(7, 31, lbl), 14),
        ("b_bgeu_t", lambda lbl: asm.bgeu(9, 31, lbl), 15),
    ]
    for tag, br_fn, bit in bwd_checks:
        b_ok = f"{tag}_ok"
        b_done = f"{tag}_done"
        asm.jmp(f"{tag}_test")
        asm.label(b_ok)
        asm.ori(5, 5, 1 << bit)
        asm.jmp(b_done)
        asm.label(f"{tag}_test")
        br_fn(b_ok)
        asm.label(b_done)

    asm.out(5)
    asm.halt()
    outs1 = await dyno_run_monitored(dut, asm.assemble(), reset=False)
    assert outs1 == [(1 << 16) - 1], f"Nonzero-Rc branch bitmask got {[hx(x) for x in outs1]}"

    # Part 2: Seeded random RR and RI instruction matrix checked against Python reference model
    rng = random.Random(3232)
    asm2 = DynoAsm()
    exp2 = []
    rr_ops = [D_ADD, D_SUB, D_MUL, D_XOR, D_AND, D_OR, D_NOT, D_SHL, D_SHR, D_SRA,
              D_SLT, D_SLTU, D_DIV, D_DIVU, D_MOD, D_MODU]
    ri_ops = [D_ADDI, D_ANDI, D_ORI, D_XORI, D_SHLI, D_SHRI, D_SRAI, D_SLTI, D_SLTIU]

    for op in rr_ops:
        b = rng.getrandbits(32)
        c = rng.randint(1, 31) if op in (D_SHL, D_SHR, D_SRA) else (rng.randint(-1000, 1000) & M32 or 7)
        asm2.li32(3, b)
        asm2.li32(4, c)
        asm2.raw(dyno_enc_r(op, 5, 3, 4))
        asm2.out(5)
        exp2.append(dyno_rr_model(op, b, c))

    for op in ri_ops:
        b = rng.getrandbits(32)
        imm = rng.randint(0, 31) if op in (D_SHLI, D_SHRI, D_SRAI) else rng.randint(0, 0xFFFF)
        asm2.li32(3, b)
        asm2.raw(dyno_enc_i(op, 5, 3, imm))
        asm2.out(5)
        exp2.append(dyno_ri_model(op, b, imm))

    asm2.halt()
    prog2 = asm2.assemble()
    assert len(prog2) < 256
    outs2 = await dyno_run_monitored(dut, prog2, reset=False)
    assert outs2 == exp2, f"Random ALU mismatch: got {[hx(x) for x in outs2]} vs {[hx(x) for x in exp2]}"


@cocotb.test()
async def test_dyno_mul_div_mod_edge_cases(dut):
    await reset_dyno(dut)
    prog = (
        dyno_li32(1, 0x0001_0000)
        + dyno_li32(2, 0xFFFF_FFF1)
        + dyno_li32(3, 0xFFFF_FFFC)
        + [
            dyno_enc_i(DYNO_LI, ra=4, imm16=4),
            dyno_enc_i(DYNO_LI, ra=5, imm16=7),
            dyno_enc_r(DYNO_MUL, ra=6, rb=1, rc=1),
            dyno_enc_r(DYNO_MUL, ra=7, rb=2, rc=4),
            dyno_enc_r(DYNO_MUL, ra=8, rb=0, rc=2),
            dyno_enc_r(DYNO_DIV, ra=9, rb=2, rc=4),
            dyno_enc_r(DYNO_MOD, ra=10, rb=2, rc=4),
            dyno_enc_r(DYNO_DIV, ra=11, rb=5, rc=3),
            dyno_enc_r(DYNO_MOD, ra=12, rb=5, rc=3),
            dyno_enc_r(DYNO_DIV, ra=13, rb=2, rc=3),
            dyno_enc_r(DYNO_MOD, ra=14, rb=2, rc=3),
        ]
        + dyno_li32(15, 0x8000_0003)
        + [
            dyno_enc_i(DYNO_LI, ra=16, imm16=2),
            dyno_enc_r(DYNO_DIVU, ra=17, rb=15, rc=16),
            dyno_enc_r(DYNO_MODU, ra=18, rb=15, rc=16),
            dyno_enc_r(DYNO_DIV, ra=19, rb=5, rc=0),
            dyno_enc_r(DYNO_DIVU, ra=20, rb=5, rc=0),
            dyno_enc_r(DYNO_MODU, ra=21, rb=5, rc=0),
            dyno_enc_r(DYNO_ADD, ra=22, rb=6, rc=7),
            dyno_enc_r(DYNO_ADD, ra=22, rb=22, rc=8),
            dyno_enc_r(DYNO_ADD, ra=22, rb=22, rc=9),
            dyno_enc_r(DYNO_ADD, ra=22, rb=22, rc=10),
            dyno_enc_r(DYNO_ADD, ra=22, rb=22, rc=11),
            dyno_enc_r(DYNO_ADD, ra=22, rb=22, rc=12),
            dyno_enc_r(DYNO_ADD, ra=22, rb=22, rc=13),
            dyno_enc_r(DYNO_ADD, ra=22, rb=22, rc=14),
            dyno_enc_r(DYNO_ADD, ra=22, rb=22, rc=17),
            dyno_enc_r(DYNO_ADD, ra=22, rb=22, rc=18),
            dyno_enc_r(DYNO_OUT, rb=22),
            dyno_enc_r(DYNO_HALT),
        ]
    )
    await dyno_spi_write(dut, dyno_to_spi_bytes(0x00, prog))
    await dyno_wait_halt(dut, max_cycles=1600)
    assert await dyno_read_out32(dut) == 0x3FFFFFC2


@cocotb.test()
async def test_dyno_memory_spi_abort_pause_and_debug_pc(dut):
    await reset_dyno(dut, cpu_en=False)
    await dyno_spi_write(dut, [0x00, 0xDE, 0xAD], check_prog_active=True)

    sub_prog = [
        dyno_enc_i(DYNO_LI, ra=1, imm16=0x0100),
        dyno_enc_i(DYNO_LI, ra=3, imm16=0x1234),
        dyno_enc_i(DYNO_SW, ra=3, rb=1, imm16=0xFFFF),
        dyno_enc_i(DYNO_LW, ra=4, rb=0, imm16=0x00FF),
        dyno_enc_r(DYNO_OUT, rb=4),
        dyno_enc_r(DYNO_HALT),
    ]
    await dyno_spi_write(dut, dyno_to_spi_bytes(0x40, sub_prog), check_prog_active=True)
    boot_prog = [dyno_enc_r(DYNO_NOP), dyno_enc_j(DYNO_JMP, addr26=0x40)]
    await dyno_spi_write(dut, dyno_to_spi_bytes(0x00, boot_prog), check_prog_active=True)

    await ClockCycles(dut.clk, 20)
    assert (uio_out(dut) & 0x01) == 0
    assert await dyno_read_out32(dut, debug_pc=True) == 0

    set_ui_bits(dut, 0x48, 0x08)  # cpu_en=1, dbg=0
    await dyno_wait_halt(dut, max_cycles=400)
    assert await dyno_read_out32(dut, debug_pc=False) == 0x00001234
    assert await dyno_read_out32(dut, debug_pc=True) == 0x00000045

    await dyno_spi_write(dut, dyno_to_spi_bytes(0x00, [dyno_enc_r(0x3F)]))
    await dyno_wait_halt(dut, max_cycles=100)
    assert await dyno_read_out32(dut, debug_pc=True) == 0


@cocotb.test()
async def test_dyno_in_pins_and_mmio_uart_full(dut):
    await reset_dyno(dut, uio_in=0b1010_1000)
    baud_div = 8
    prog = [
        dyno_enc_r(DYNO_IN, ra=1),
        dyno_enc_i(DYNO_LW, ra=3, rb=0, imm16=0x1018),
        dyno_enc_i(DYNO_LW, ra=4, rb=0, imm16=0x1000),
        dyno_enc_i(DYNO_LW, ra=5, rb=0, imm16=0x1000),
        dyno_enc_i(DYNO_LI, ra=6, imm16=baud_div),
        dyno_enc_i(DYNO_SW, ra=6, rb=0, imm16=0x1018),
        dyno_enc_i(DYNO_LI, ra=7, imm16=0x5A),
        dyno_enc_i(DYNO_SW, ra=7, rb=0, imm16=0x1010),
        dyno_enc_i(DYNO_LI, ra=8, imm16=0xFF),
        dyno_enc_i(DYNO_SW, ra=8, rb=0, imm16=0x1010),
        dyno_enc_i(DYNO_LW, ra=9, rb=0, imm16=0x1014),
        dyno_enc_i(DYNO_LI, ra=31, imm16=0),
        dyno_enc_i(DYNO_LW, ra=10, rb=0, imm16=0x1014),
        dyno_enc_i(DYNO_AND_IMM, ra=11, rb=10, imm16=0x0004),
        dyno_enc_b(DYNO_BEQ, rb=11, imm16=0xFFFE),
        dyno_enc_i(DYNO_LW, ra=12, rb=0, imm16=0x1010),
        dyno_enc_i(DYNO_LW, ra=13, rb=0, imm16=0x1014),
        dyno_enc_r(DYNO_SUB, ra=14, rb=5, rc=4),
        dyno_enc_r(DYNO_SLT, ra=14, rb=0, rc=14),
        dyno_enc_i(DYNO_AND_IMM, ra=9, rb=9, imm16=1),
        dyno_enc_i(DYNO_SHLI, ra=12, rb=12, imm16=8),
        dyno_enc_i(DYNO_AND_IMM, ra=13, rb=13, imm16=6),
        dyno_enc_r(DYNO_ADD, ra=15, rb=1, rc=3),
        dyno_enc_r(DYNO_ADD, ra=15, rb=15, rc=14),
        dyno_enc_r(DYNO_ADD, ra=15, rb=15, rc=9),
        dyno_enc_r(DYNO_OR, ra=15, rb=15, rc=12),
        dyno_enc_r(DYNO_OR, ra=15, rb=15, rc=13),
        dyno_enc_r(DYNO_OUT, rb=15),
        dyno_enc_r(DYNO_HALT),
    ]
    await dyno_spi_write(dut, dyno_to_spi_bytes(0x00, prog))
    tx_byte = await uart_recv_tx_byte(dut, baud_div=baud_div, max_wait_cycles=300)
    assert tx_byte == 0x5A, f"Expected UART TX 0x5A, got {tx_byte:#04x}"

    # Short start-bit glitch (< half_baud)
    set_uio_bits(dut, 0x20, 0)
    await ClockCycles(dut.clk, 2)
    set_uio_bits(dut, 0x20, 0x20)
    await ClockCycles(dut.clk, 20)

    # Framing error (stop=0)
    await uart_send_rx_byte(dut, 0xEE, baud_div=baud_div, stop_bit=0)
    await ClockCycles(dut.clk, 20)

    # Overrun + overwrite with second byte 0xA7
    await uart_send_rx_byte(dut, 0x3C, baud_div=baud_div, stop_bit=1)
    await uart_send_rx_byte(dut, 0xA7, baud_div=baud_div, stop_bit=1)
    await dyno_wait_halt(dut, max_cycles=600)
    assert await dyno_read_out32(dut) == 0x0000A763


@cocotb.test()
async def test_dyno_uart_loopback_multibyte_and_in_pins(dut):
    """Test asymmetric OP_IN pin weights, baud-grid UartTxRecorder, and hardware TX->RX loopback."""
    # 1. Asymmetric OP_IN pins (verifies {4'b0, uio_in[7], uio_in[6], uio_in[3], 1'b0})
    in_cases = [
        (0b1010_0000, 8),  # uio[7]=1 -> bit3 (8), uio[5]=1 (RX idle)
        (0b0110_0000, 4),  # uio[6]=1 -> bit2 (4)
        (0b0010_1000, 2),  # uio[3]=1 -> bit1 (2)
        (0b0010_0000, 0),  # all IN bits 0
    ]
    await reset_dyno(dut, uio_in=0x20)
    in_prog = [dyno_enc_r(DYNO_IN, ra=1), dyno_enc_r(DYNO_OUT, rb=1), dyno_enc_r(DYNO_HALT)]
    for uio_val, exp in in_cases:
        drive_uio(dut, uio_val)
        await dyno_spi_write(dut, dyno_to_spi_bytes(0x00, in_prog))
        await dyno_wait_halt(dut, max_cycles=150)
        assert await dyno_read_out32(dut) == exp, f"uio_in={uio_val:#04x} expected IN={exp}"

    # 2. Multi-byte UART TX->RX hardware loopback + UartTxRecorder baud-grid check
    baud = 8
    tx_bytes = [0x55, 0xAA, 0xC3, 0x0D]
    asm = DynoAsm()
    asm.li(31, 0)  # R31 = 0 for backward BEQ
    asm.li(1, baud)
    asm.sw(1, 0, MMIO_UART_BAUD)
    asm.li(5, 0)
    for idx, b in enumerate(tx_bytes):
        asm.li(2, b)
        asm.sw(2, 0, MMIO_UART_DATA)
        asm.label(f"wait_rx_{idx}")
        asm.lw(3, 0, MMIO_UART_STATUS)
        asm.andi(4, 3, 0x02)
        asm.beq(4, 31, f"wait_rx_{idx}")
        asm.lw(6, 0, MMIO_UART_DATA)
        asm.shli(5, 5, 8)
        asm.or_(5, 5, 6)
    asm.out(5)
    asm.halt()

    await reset_dyno(dut, start_clk=False, uio_in=0x20)
    rec = UartTxRecorder(dut)
    loop_task = cocotb.start_soon(uart_loopback(dut))
    await dyno_spi_write(dut, dyno_to_spi_bytes(0x00, asm.assemble()))
    await dyno_wait_halt(dut, max_cycles=3000)
    await ClockCycles(dut.clk, 20)
    loop_task.cancel()
    rec.stop()

    decoded, probs = rec.decode(baud)
    assert not probs, f"UART baud/framing problems: {probs}"
    assert decoded == tx_bytes, f"UART TX decoded {decoded} != {tx_bytes}"
    assert await dyno_read_out32(dut) == 0x55AAC30D


# ============================================================================
# Combined-Chip Integration & Logical Sharing / Isolation Tests
# ============================================================================

@cocotb.test()
async def test_combined_shared_sram_ace_to_dyno(dut):
    ace_prog = [
        ace_ctrl(ACE_LDI, 1, imm=0x2EEF),
        ace_ctrl(ACE_LDI, 2, imm=0x1AFE),
        ace_ctrl(ACE_LDI, 3, imm=0x1234),
        ace_ctrl(ACE_LDI, 4, imm=0x0678),
        ace_ctrl(ACE_STORE, rs1=0, rs2=1, imm=0x080),
        ace_ctrl(ACE_STORE, rs1=0, rs2=2, imm=0x180),
        ace_ctrl(ACE_STORE, rs1=0, rs2=3, imm=0x081),
        ace_ctrl(ACE_STORE, rs1=0, rs2=4, imm=0x181),
        ace_ctrl(ACE_OUT, rs1=1, rs2=2),
        ACE_HALT,
    ]
    assert await ace_run_program(dut, ace_prog, 1, start_clk=True, extra_wait=200) == [0x1AFE2EEF]

    drive_uio(dut, 0x20)
    drive_ui(dut, dyno_ui(cpu_en=1))
    await ClockCycles(dut.clk, 6)
    assert uio_oe(dut) == 0b00010111

    dyno_prog = [
        dyno_enc_i(DYNO_LW, ra=1, rb=0, imm16=0x0080),
        dyno_enc_i(DYNO_LW, ra=3, rb=0, imm16=0x0081),
        dyno_enc_r(DYNO_XOR, ra=4, rb=1, rc=3),
        dyno_enc_r(DYNO_OUT, rb=4),
        dyno_enc_r(DYNO_HALT),
    ]
    await dyno_spi_write(dut, dyno_to_spi_bytes(0x00, dyno_prog))
    await dyno_wait_halt(dut, max_cycles=200)
    assert await dyno_read_out32(dut) == (0x1AFE2EEF ^ 0x06781234)


@cocotb.test()
async def test_combined_shared_sram_dyno_to_ace(dut):
    await reset_dyno(dut, start_clk=True)
    dyno_prog = (
        dyno_li32(1, 0xDEAD_BEEF)
        + dyno_li32(3, 0xCAFE_BABE)
        + [
            dyno_enc_i(DYNO_SW, ra=1, rb=0, imm16=0x0090),
            dyno_enc_i(DYNO_SW, ra=3, rb=0, imm16=0x0091),
            dyno_enc_r(DYNO_OUT, rb=1),
            dyno_enc_r(DYNO_HALT),
        ]
    )
    await dyno_spi_write(dut, dyno_to_spi_bytes(0x00, dyno_prog))
    await dyno_wait_halt(dut, max_cycles=200)
    assert await dyno_read_out32(dut) == 0xDEADBEEF

    ace_prog = [
        ace_ctrl(ACE_LOAD, 1, rs1=0, imm=0x090),
        ace_ctrl(ACE_LOAD, 2, rs1=0, imm=0x190),
        ace_ctrl(ACE_LOAD, 3, rs1=0, imm=0x091),
        ace_ctrl(ACE_LOAD, 4, rs1=0, imm=0x191),
        ace_ctrl(ACE_OUT, rs1=1, rs2=2),
        ace_ctrl(ACE_OUT, rs1=3, rs2=4),
        ACE_HALT,
    ]
    assert await ace_run_program(dut, ace_prog, 2, start_clk=False, extra_wait=200) == [
        0xDEADBEEF,
        0xCAFEBABE,
    ]


@cocotb.test()
async def test_combined_cross_core_isolation_and_crosstalk(dut):
    await reset_ace(dut, start_clk=True, uio_in=0x00)
    assert uio_oe(dut) == 0x00 and uo(dut) == 0x00

    ace_prog = [
        ace_ctrl(ACE_LDI, 1, imm=0x0055),
        ace_ctrl(ACE_OUT, rs1=1, rs2=1),
        ACE_HALT,
    ]
    for idx, w in enumerate([ACE_MAGIC] + ace_prog + [ACE_END_PROG]):
        drive_uio(dut, 0x00 if (idx % 2 == 0) else 0xFF)
        await ace_send_word(dut, w, ui_extra=(0x40 if idx % 2 else 0x00))
        assert uio_oe(dut) == 0x00 and uo(dut) == 0x00

    await ClockCycles(dut.clk, 400)
    assert await ace_send_word(dut, 0) == 0x00550055
    assert uio_oe(dut) == 0x00

    drive_uio(dut, 0x20)
    drive_ui(dut, dyno_ui(cpu_en=1))
    await ClockCycles(dut.clk, 6)
    assert uio_oe(dut) == 0b00010111

    dyno_prog = [
        dyno_enc_i(DYNO_LW, ra=1, rb=0, imm16=0x1014),
        dyno_enc_r(DYNO_OUT, rb=1),
        dyno_enc_r(DYNO_HALT),
    ]
    await dyno_spi_write(dut, dyno_to_spi_bytes(0x00, dyno_prog))
    await dyno_wait_halt(dut, max_cycles=150)
    assert (await dyno_read_out32(dut) & 0x06) == 0

    await reset_ace(dut, start_clk=False)
    drive_uio(dut, 0x20)
    drive_ui(dut, dyno_ui(cpu_en=1))
    await ClockCycles(dut.clk, 4)
    for word in [ACE_MAGIC, ace_ctrl(ACE_LDI, 1, imm=0x0BAD), ace_ctrl(ACE_OUT, rs1=1, rs2=0), ACE_END_PROG]:
        drive_ui(dut, dyno_ui(cpu_en=1))
        await ClockCycles(dut.clk, 4)
        for shift in range(28, -1, -4):
            nib = (word >> shift) & 0xF
            drive_ui(dut, CORE_SEL_DYNO | (nib << 2) | 0x01)
            await ClockCycles(dut.clk, 4)
            drive_ui(dut, CORE_SEL_DYNO | (nib << 2) | 0x03)
            await ClockCycles(dut.clk, 4)

    drive_ui(dut, ACE_CS_HIGH)
    await ClockCycles(dut.clk, 10)
    assert uio_oe(dut) == 0x00 and uo(dut) == 0x00
    assert await ace_run_program(dut, [
        ace_ctrl(ACE_LDI, 1, imm=0x007E),
        ace_ctrl(ACE_OUT, rs1=1, rs2=0),
        ACE_HALT,
    ], 1, start_clk=False, do_reset=False) == [0x0000007E]


@cocotb.test()
async def test_combined_hot_switch_pause_resume_and_ena_gating(dut):
    assert await ace_run_program(dut, [
        ace_ctrl(ACE_LDI, 1, imm=0x0011),
        ace_ctrl(ACE_OUT, rs1=1, rs2=1),
        ACE_HALT,
    ], 1, start_clk=True) == [0x00110011]

    drive_uio(dut, 0x20)
    drive_ui(dut, dyno_ui(cpu_en=1))
    await ClockCycles(dut.clk, 6)

    loop_prog = [
        dyno_enc_i(DYNO_LI, ra=31, imm16=0),
        dyno_enc_i(DYNO_LI, ra=1, imm16=12),
        dyno_enc_i(DYNO_LI, ra=3, imm16=0),
        dyno_enc_r(DYNO_ADD, ra=3, rb=3, rc=1),
        dyno_enc_i(DYNO_ADDI, ra=1, rb=1, imm16=0xFFFF),
        dyno_enc_b(DYNO_BNE, rb=1, imm16=0xFFFE),
        dyno_enc_r(DYNO_OUT, rb=3),
        dyno_enc_r(DYNO_HALT),
    ]
    await dyno_spi_write(dut, dyno_to_spi_bytes(0x00, loop_prog))

    await ClockCycles(dut.clk, 25)
    dut.ena.value = 0
    await ClockCycles(dut.clk, 4)
    pc_at_ena0 = await dyno_read_out32(dut, debug_pc=True)
    await ClockCycles(dut.clk, 20)
    assert await dyno_read_out32(dut, debug_pc=True) == pc_at_ena0, "DynoPuter advanced while ena=0"

    dut.ena.value = 1
    drive_ui(dut, dyno_ui(cpu_en=0))
    await ClockCycles(dut.clk, 10)
    pc_paused = await dyno_read_out32(dut, debug_pc=True)
    await ClockCycles(dut.clk, 12)
    assert await dyno_read_out32(dut, debug_pc=True) == pc_paused, "DynoPuter advanced while cpu_en=0"

    drive_ui(dut, ACE_CS_HIGH)
    await ClockCycles(dut.clk, 20)
    assert uio_oe(dut) == 0x00

    drive_ui(dut, dyno_ui(cpu_en=1))
    await ClockCycles(dut.clk, 7)
    drive_ui(dut, ACE_CS_HIGH)
    await ClockCycles(dut.clk, 5)
    assert uio_oe(dut) == 0x00
    drive_ui(dut, dyno_ui(cpu_en=1))
    await dyno_wait_halt(dut, max_cycles=400)
    assert await dyno_read_out32(dut, debug_pc=False) == 78
    assert await dyno_read_out32(dut, debug_pc=True) == 7

    drive_ui(dut, ACE_CS_HIGH)
    await ClockCycles(dut.clk, 10)
    assert uio_oe(dut) == 0x00
    drive_ui(dut, dyno_ui(cpu_en=1))
    await ClockCycles(dut.clk, 4)
    assert uio_oe(dut) == 0b00010111
    assert (uio_out(dut) & 0x01) == 1
    assert await dyno_read_out32(dut, debug_pc=False) == 78
    assert await dyno_read_out32(dut, debug_pc=True) == 7