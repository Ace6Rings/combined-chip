from ttboard.demoboard import DemoBoard
from ttboard.mode import RPMode

tt = DemoBoard.get()
tt.mode = RPMode.ASIC_RP_CONTROL
tt.clock_project_stop()

CORE_SEL_ACE = 0x00   # ui_in[7] = 0 -> AceputerV2
CORE_SEL_DYNO = 0x80  # ui_in[7] = 1 -> DynoPuter

# ============================================================================
# DynoPuter Helpers (core_sel = 1)
# ============================================================================
OP_NOP = 0x00
OP_HALT = 0x01
OP_ADD = 0x02
OP_SUB = 0x03
OP_ADDI = 0x04
OP_LI = 0x11
OP_LUI = 0x12
OP_LW = 0x13
OP_SW = 0x14
OP_OUT = 0x26


def enc_r(op, ra=0, rb=0, rc=0):
    return ((op & 0x3F) << 26) | ((ra & 0x1F) << 21) | ((rb & 0x1F) << 16) | ((rc & 0x1F) << 11)


def enc_i(op, ra=0, rb=0, imm16=0):
    return ((op & 0x3F) << 26) | ((ra & 0x1F) << 21) | ((rb & 0x1F) << 16) | (imm16 & 0xFFFF)


def to_spi_bytes(start_addr, words):
    data = [start_addr & 0xFF]  # start 0x00
    for w in words:
        data.extend([
            (w >> 24) & 0xFF,
            (w >> 16) & 0xFF,
            (w >> 8) & 0xFF,
            w & 0xFF,
        ])
    return data


def clock_cycles(n):
    for _ in range(n):
        tt.clock_project_once()


def dyno_spi_write(data_bytes):
    # ui_in[7] = 1 (DynoPuter), ui_in[0] = CS (active low), ui_in[1] = SCK, ui_in[2] = MOSI
    base_ui = (int(tt.ui_in) & ~0x07) | CORE_SEL_DYNO
    tt.ui_in = base_ui & ~0x01  # low CS
    clock_cycles(2)

    for byte in data_bytes:
        for bit in range(7, -1, -1):
            mosi = (byte >> bit) & 1
            ui = (base_ui & ~0x07) | (mosi << 2)
            tt.ui_in = ui
            clock_cycles(2)
            tt.ui_in = ui | 0x02  # SCK high
            clock_cycles(4)
            tt.ui_in = ui & ~0x02  # SCK low
            clock_cycles(2)

    clock_cycles(2)
    tt.ui_in = (int(tt.ui_in) & ~0x07) | 0x01


def test_dyno_project():
    print("Start DynoPuter basic test (core_sel=1)")
    tt.uio_in = 0x20  # uart_rx idle high
    tt.ui_in = CORE_SEL_DYNO | 0b00001001  # cpu_en=1, spi_cs_n=1
    tt.reset_project(True)
    clock_cycles(5)
    tt.reset_project(False)
    clock_cycles(5)

    program = to_spi_bytes(0x00, [
        enc_i(OP_LI, ra=1, imm16=20),       # LI R1, 20
        enc_i(OP_LI, ra=2, imm16=30),       # LI R2, 30
        enc_r(OP_ADD, ra=3, rb=1, rc=2),    # ADD R3, R1, R2
        enc_r(OP_OUT, rb=3),                # OUT R3
        enc_r(OP_HALT),                     # HALT
    ])

    dyno_spi_write(program)
    clock_cycles(40)

    uo = int(tt.uo_out)
    uio = int(tt.uio_out)
    print("DynoPuter Output Data:", uo, "uio:", bin(uio))
    assert uo == 50, "expect:50, got {}".format(uo)
    assert (uio & 0x01) == 1, "DynoPuter did not halt"
    print("DynoPuter basic test passed")


def test_dyno_memory():
    print("Start DynoPuter memory test (core_sel=1)")
    tt.uio_in = 0x20
    tt.ui_in = CORE_SEL_DYNO | 0b00001001
    tt.reset_project(True)
    clock_cycles(5)
    tt.reset_project(False)
    clock_cycles(5)

    program = to_spi_bytes(0x00, [
        enc_i(OP_LI, ra=1, imm16=10),
        enc_i(OP_ADDI, ra=2, rb=1, imm16=15),
        enc_i(OP_SW, ra=2, rb=0, imm16=0x0080),
        enc_i(OP_LW, ra=3, rb=0, imm16=0x0080),
        enc_i(OP_LI, ra=4, imm16=0x0081),
        enc_i(OP_SW, ra=3, rb=4, imm16=0),
        enc_i(OP_LW, ra=5, rb=4, imm16=0),
        enc_r(OP_ADD, ra=6, rb=2, rc=5),
        enc_r(OP_OUT, rb=6),
        enc_r(OP_HALT),
    ])

    dyno_spi_write(program)
    clock_cycles(80)

    uo = int(tt.uo_out)
    uio = int(tt.uio_out)
    print("DynoPuter Memory Output Data:", uo)
    assert uo == 50, "expect:50, got {}".format(uo)
    assert (uio & 0x01) == 1, "DynoPuter did not halt"
    print("DynoPuter memory test passed")


# ============================================================================
# AceputerV2 Helpers (core_sel = 0)
# ============================================================================
ACE_LDI, ACE_HALT_OP, ACE_OUT = 1, 7, 8
ACE_ADD = 0
ACE_MAGIC = 0x2856A7BC
ACE_END_PROG = 0x30000000


def ace_enc(op, sub, rd=0, rs1=0, rs2=0, imm=0):
    return ((op & 3) << 30) | ((sub & 0xF) << 26) | ((rd & 0xF) << 22) | ((rs1 & 0xF) << 18) | ((rs2 & 0xF) << 14) | (imm & 0x3FFF)


def ace_send_word(word=0):
    rx = 0
    tt.ui_in = CORE_SEL_ACE | 0x00
    clock_cycles(4)
    for shift in range(28, -1, -4):
        nib = (word >> shift) & 0xF
        tt.ui_in = CORE_SEL_ACE | (nib << 2) | 0x00
        clock_cycles(4)
        rx = (rx << 4) | (int(tt.uo_out) & 0xF)
        tt.ui_in = CORE_SEL_ACE | (nib << 2) | 0x01
        clock_cycles(4)
    tt.ui_in = CORE_SEL_ACE | 0x02
    clock_cycles(6)
    return rx


def test_ace_project():
    print("Start AceputerV2 test (core_sel=0)")
    tt.uio_in = 0
    tt.ui_in = CORE_SEL_ACE | 0x02  # cs_n = 1
    tt.reset_project(True)
    clock_cycles(5)
    tt.reset_project(False)
    clock_cycles(5)

    prog = [
        ace_enc(0, ACE_LDI, rd=1, imm=8),
        ace_enc(0, ACE_LDI, rd=2, imm=3),
        ace_enc(1, ACE_ADD, rd=3, rs1=1, rs2=2),
        ace_enc(0, ACE_OUT, rs1=3, rs2=1),
        ace_enc(0, ACE_HALT_OP),
    ]
    for w in [ACE_MAGIC] + prog + [ACE_END_PROG]:
        ace_send_word(w)

    clock_cycles(45 * len(prog) + 200)
    out_word = ace_send_word(0)
    print("AceputerV2 Output Word:", hex(out_word))
    assert out_word == 0x0008000B, "expect:0x0008000B, got {}".format(hex(out_word))
    print("AceputerV2 test passed")


test_dyno_project()
test_dyno_memory()
test_ace_project()