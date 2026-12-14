![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg) ![](../../workflows/fpga/badge.svg)

# Dynoputer - 32-Bit RISC-Inspiried CPU

### WHAT IS THIS PROJECT?
**Dynoputer** is a 32-bit CPU with 32-bit instruction, a 32-bit datapath, 32 registers (32-bits each), 256 x 32 bit internal SRAM, memory-mapped peripherals (32-bit cycle counter & UART TX/RX), and programable using SPI.

I pursued this project as a follow up to one of my previous projetcs, being a Chip-8 Emulator. From the Chip-8 emulator I already had an understanding of registers, opcodes, pointers, the stack, etc. With this, I gained a deeper understanding of how everything is actually implemented within hardware and a HDL. It is written in Verilog for the GlobalFoundries 180nm (GF180MCU) process via Tiny Tapeout.

This project is sponsored by Hack Club ASIC (a program helping high school students fabricate their own custom silicon chips).

<img width="10758" height="7370" alt="gds_render" src="https://github.com/user-attachments/assets/6be2cef8-77ad-4356-ae0f-35df62c1305e" />



# ARCHITECTURE 

* **Architecture**: 32-bit word width + 32-bit instructions + Multi-cycle State Machine (including sequential 32-bit `MUL` and `DIV`/`DIVU`/`MOD`/`MODU`)
* **Registers**: 32 general-purpose registers (32-bit each) with `R0` acting as a hardwired zero register and `R2` aliased as the Stack Pointer (`SP`)
* **Stack**: Stack Pointer (`R2`) initialized at `0x0100` (grows down) + Push, Pop, Call, Call_Ptr, and Ret Instructions
* **Comparisons & Branching**: Direct-compare branch instructions (`BEQ`–`BGEU`) and `SLT`/`SLTU`/`SLTI`/`SLTIU` set-less-than instructions
* **On-Chip Memory**: Quad 256×8 SRAM macros to form a total of 256x32 SRAM for the CPU
* **Peripherals (MMIO)**: 32-bit free-running cycle counter (`0x1000`) and programmable-baud UART transceiver (`TX`/`RX`, `0x1010`–`0x1018`)
* **Programming Interface**: SPI Slave Loader to write directly to SRAM with an external programmer
* **Target Frequency**: 10 MHz (100 ns clock period)


# INSTRUCTION SET ARCHITECTURE (ISA)

Dynoputer uses fixed-length 32-bit instructions categorized into three encoding formats:
* **R-Type (Register)**: `[31:26] Opcode` | `[25:21] RA` | `[20:16] RB` | `[15:11] RC` | `[10:0] Unused`
* **I-Type (Immediate)**: `[31:26] Opcode` | `[25:21] RA` | `[20:16] RB` | `[15:0] Immediate`
* **J-Type (Jump)**: `[31:26] Opcode` | `[25:0] Address`

### Opcodes (`0x00` – `0x2E`)

| Opcode | Hex | Operands | Description |
| :--- | :---: | :--- | :--- |
| **NOP** | `0x00` | None | No operation |
| **HALT** | `0x01` | None | Halts the CPU |
| **ADD** | `0x02` | `RA, RB, RC` | `R[RA] = R[RB] + R[RC]` |
| **SUB** | `0x03` | `RA, RB, RC` | `R[RA] = R[RB] - R[RC]` |
| **ADDI** | `0x04` | `RA, RB, Imm16` | `R[RA] = R[RB] + sign_ext(Imm16)` |
| **MUL** | `0x05` | `RA, RB, RC` | `R[RA] = (R[RB] * R[RC])[31:0]` (multi-cycle shift-and-add) |
| **XOR** | `0x06` | `RA, RB, RC` | `R[RA] = R[RB] ^ R[RC]` |
| **AND** | `0x07` | `RA, RB, RC` | `R[RA] = R[RB] & R[RC]` |
| **ANDI** | `0x08` | `RA, RB, Imm16` | `R[RA] = R[RB] & {16'h0000, Imm16}` |
| **OR** | `0x09` | `RA, RB, RC` | `R[RA] = R[RB] \| R[RC]` |
| **NOT** | `0x0A` | `RA, RB` | `R[RA] = ~R[RB]` |
| **SHL** | `0x0B` | `RA, RB, RC` | `R[RA] = R[RB] << R[RC][4:0]` |
| **SHR** | `0x0C` | `RA, RB, RC` | `R[RA] = R[RB] >> R[RC][4:0]` |
| **SRA** | `0x0D` | `RA, RB, RC` | `R[RA] = $signed(R[RB]) >>> R[RC][4:0]` |
| **SHLI** | `0x0E` | `RA, RB, Imm16` | `R[RA] = R[RB] << Imm16[4:0]` |
| **SHRI** | `0x0F` | `RA, RB, Imm16` | `R[RA] = R[RB] >> Imm16[4:0]` |
| **SRAI** | `0x10` | `RA, RB, Imm16` | `R[RA] = $signed(R[RB]) >>> Imm16[4:0]` |
| **LI** | `0x11` | `RA, Imm16` | `R[RA] = {16'h0000, Imm16}` |
| **LUI** | `0x12` | `RA, Imm16` | `R[RA] = {Imm16, 16'h0000}` |
| **LW** | `0x13` | `RA, RB, Imm16` | `R[RA] = Memory[R[RB] + sign_ext(Imm16)]` |
| **SW** | `0x14` | `RA, RB, Imm16` | `Memory[R[RB] + sign_ext(Imm16)] = R[RA]` |
| **ORI** | `0x15` | `RA, RB, Imm16` | `R[RA] = R[RB] \| {16'h0000, Imm16}` |
| **XORI** | `0x16` | `RA, RB, Imm16` | `R[RA] = R[RB] ^ {16'h0000, Imm16}` |
| **PUSH** | `0x17` | `RB` | Pushes `R[RB]` to stack address `R2 - 1`, `R2 -= 1` |
| **POP** | `0x18` | `RA` | Pops value at `R2` into `R[RA]`, `R2 += 1` |
| **JMP** | `0x19` | `Addr26` | `PC = {6'd0, Addr26}` |
| **JMP_PTR** | `0x1A` | `RB` | `PC = R[RB]` |
| **BEQ** | `0x1B` | `RB, RC, Imm16` | Branch `PC += sign_ext(Imm16)` if `R[RB] == R[RC]` |
| **BNE** | `0x1C` | `RB, RC, Imm16` | Branch `PC += sign_ext(Imm16)` if `R[RB] != R[RC]` |
| **BLT** | `0x1D` | `RB, RC, Imm16` | Branch `PC += sign_ext(Imm16)` if `R[RB] < R[RC]` (signed) |
| **BGE** | `0x1E` | `RB, RC, Imm16` | Branch `PC += sign_ext(Imm16)` if `R[RB] >= R[RC]` (signed) |
| **BLTU** | `0x1F` | `RB, RC, Imm16` | Branch `PC += sign_ext(Imm16)` if `R[RB] < R[RC]` (unsigned) |
| **BGEU** | `0x20` | `RB, RC, Imm16` | Branch `PC += sign_ext(Imm16)` if `R[RB] >= R[RC]` (unsigned) |
| **CALL** | `0x21` | `Addr26` | Pushes `PC + 1` to stack (`R2 - 1`), `PC = {6'd0, Addr26}` |
| **RET** | `0x22` | None | Pops return address from stack (`R2`) into `PC` |
| **MOV** | `0x23` | `RA, RB` | `R[RA] = R[RB]` |
| **CALL_PTR** | `0x24` | `RB` | Pushes `PC + 1` to stack (`R2 - 1`), `PC = R[RB]` |
| **IN** | `0x25` | `RA` | Reads external input pins into `R[RA]` (`R[RA] = {24'd0, in_data}`) |
| **OUT** | `0x26` | `RB` | Outputs `R[RB]` to external output pins |
| **SLT** | `0x27` | `RA, RB, RC` | `R[RA] = ($signed(R[RB]) < $signed(R[RC])) ? 1 : 0` |
| **SLTU** | `0x28` | `RA, RB, RC` | `R[RA] = (R[RB] < R[RC]) ? 1 : 0` |
| **SLTI** | `0x29` | `RA, RB, Imm16` | `R[RA] = ($signed(R[RB]) < $signed(sign_ext(Imm16))) ? 1 : 0` |
| **SLTIU** | `0x2A` | `RA, RB, Imm16` | `R[RA] = (R[RB] < sign_ext(Imm16)) ? 1 : 0` |
| **DIV** | `0x2B` | `RA, RB, RC` | `R[RA] = $signed(R[RB]) / $signed(R[RC])` (multi-cycle restoring division) |
| **DIVU** | `0x2C` | `RA, RB, RC` | `R[RA] = R[RB] / R[RC]` (unsigned multi-cycle restoring division) |
| **MOD** | `0x2D` | `RA, RB, RC` | `R[RA] = $signed(R[RB]) % $signed(R[RC])` (multi-cycle signed remainder) |
| **MODU** | `0x2E` | `RA, RB, RC` | `R[RA] = R[RB] % R[RC]` (unsigned multi-cycle remainder) |

### Memory Map (Word-Addressed)

| Word Address | Hardware Target | Access | Description |
| :--- | :--- | :---: | :--- |
| `0x0000 – 0x00FF` | On-Chip SRAM | R/W | 256 × 32-bit word RAM (1 KB total) |
| `0x1000` | Cycle Counter | R | Free-running 32-bit clock cycle counter |
| `0x1010` | UART Data | R/W | Write `[7:0]` transmits byte on `uio[4]` (`8N1`); Read `[7:0]` returns received byte from `uio[5]` and clears `rx_valid`/`rx_overrun` |
| `0x1014` | UART Status | R | Bit `0`: `tx_busy` (`1` = transmitting); Bit `1`: `rx_valid` (`1` = unread RX byte); Bit `2`: `rx_overrun` (`1` = RX byte overwritten) |
| `0x1018` | UART Baud Divisor | R/W | `[15:0]` clocks per bit (default `87` ≈ 115,200 baud @ 10 MHz) |


# MODULE ARCHITECTURE


### 1. tt_um_Dynoputer (Top Module)
* Connects the design to IO. 
* Manages the connections between modules.
* Memory Bus Multiplexer for control of the SRAM between `SPI_Programmer` and `CPU32_Core`, plus an MMIO bus decoder (`>= 0x1000`) for the 32-bit cycle counter and `UART_TX` / `UART_RX`.
* Output Latch & Multiplexer: Allows toggling between all 4 bytes of the 32-bit `OUT` register or the Program Counter using `byte_select[1:0]` and `debug_select`.

### 2. CPU32_Core.v
The CPU is built around an explicit multi-cycle finite state machine:
* **STATE_FETCH_REQ**: Requests memory at `pc` 
* **STATE_FETCH_WAIT**: Awaits `mem_ready` handshake from SRAM Wrapper, pre-latches `R[RB]` into `mem_wdata`, and advances `pc` to `pc + 1` (preserving the original `pc` in `mem_addr`).
* **STATE_EXEC**: Decodes opcode, performs ALU operations, does branching, and queues memory, multiply, or divide operations.
* **STATE_MEM_WAIT**: Completes data load, store, push, pop, call, call_ptr, or ret operations with SRAM/MMIO.
* **STATE_MUL**: Executes sequential 32-cycle shift-and-add multiplication (with early exit when remaining multiplier bits are zero), reusing `mem_addr`, `mem_wdata`, the unified barrel shifter, and the shared 33-bit adder.
* **STATE_DIV**: Executes sequential 32-cycle restoring division/modulo (`DIV`, `DIVU`, `MOD`, `MODU`), reusing `mem_addr` (remainder), `mem_wdata` (quotient), and the shared 33-bit adder.
* **STATE_DIV_NEG**: Applies two's-complement negation (`0 - result`) when a signed `DIV`/`MOD` result is negative.
* **STATE_HALT**: Halts execution, restores `pc` to the halted instruction address, and raises `cpu_halt` pin.

* For area and routing congestion optimization on a 3×4 tile, it features a single-read, single-write (1R1W) register file (with async reset only on `R2`/`SP` and `R0` hardwired to 0), one shared 33-bit ALU adder/subtractor (reused for ALU ops, `PC + 1`, `SP +/- 1`, branch/SLT comparisons, `MUL`, and `DIV`), one unified bidirectional barrel shifter (reused by `SHL`/`SHR`/`SRA` and `MUL`), and reuses `mem_addr`/`mem_wdata` for `MUL` and `DIV` instead of separate 32-bit registers.
* The Stack Pointer is aliased to `R2`, starts at `0x0100`, and grows down (first push lands at `255` / `0xFF`).

### 3. SPI_Programmer.v
Allows programs into on-chip SRAM via SPI:
* Uses multi-flop synchronizers on external inputs (`spi_cs_n`, `spi_sclk`, `spi_mosi`) 
* Detects clock edges and deserializes bits into bytes using an 8-bit shift register.
* **Protocol**: The first byte received is the target SRAM address. The following bytes are assembled into 32-bit words (4 bytes, MSB to LSB: `BYTE_3`, `BYTE_2`, `BYTE_1`, `BYTE_0`) and then written into SRAM. Pulling `CS_n` HIGH releases the CPU to execute.

* It is also split into a state machine: `STATE_ADDR`, `STATE_BYTE_3`, `STATE_BYTE_2`, `STATE_BYTE_1`, `STATE_BYTE_0`, and `STATE_MEM_WAIT`.
- `STATE_ADDR` is for the SPI programmer to specify a start location in SRAM for the program
- `STATE_BYTE_3` through `STATE_BYTE_1` capture the upper 3 bytes of the 32-bit word
- `STATE_BYTE_0` captures the lowest byte. Once it is received, it will send a 32-bit memory write request through the SRAM wrapper
- `STATE_MEM_WAIT` is just waiting for the SRAM to send back the `mem_ready` handshake. 
  

### 4. SRAM_Wrapper.v
Interfaces with four open-source [GF180MCU 256×8 SRAM macros](https://github.com/RTimothyEdwards/gf180mcu_ocd_ip_sram):
* `sram_inst_0`: Stores Byte 0 (`D[7:0]`, LSB).
* `sram_inst_1`: Stores Byte 1 (`D[15:8]`).
* `sram_inst_2`: Stores Byte 2 (`D[23:16]`).
* `sram_inst_3`: Stores Byte 3 (`D[31:24]`, MSB).
* This allows for the CPU to address 32 bits with one address and prevents a multi-cycle instruction fetch 
* Generates a 1-cycle `mem_ready` handshake acknowledging reads and writes.

### 5. UART.v (`UART_TX` & `UART_RX`)
Provides full-duplex serial transmit and receive (`8N1`) mapped to MMIO (`0x1010`–`0x1018`):
* `UART_TX` drives `uio_out[4]` and exposes `tx_busy` on bit `0` of `0x1014`.
* `UART_RX` samples `uio_in[5]` through a 2-FF synchronizer, validates the start bit at mid-bit, latches received bytes into the RX buffer, and exposes `rx_valid` (bit `1`) and `rx_overrun` (bit `2`) on `0x1014` (cleared on read of `0x1010`).
* Both modules share the runtime-configurable baud divisor at `0x1018` (defaults to `87`, ~115,200 baud at 10 MHz).

---

# PINOUT CONFIGURATION

Dynoputer uses standard Tiny Tapeout pins as follows:

| Pin | Name | Direction | Description |
| :--- | :--- | :---: | :--- |
| **`ui_in[0]`** | `spi_cs_n` | Input | Active-low SPI Chip Select (Hold LOW to program) |
| **`ui_in[1]`** | `spi_sclk` | Input | SPI Clock from host (RP2040) |
| **`ui_in[2]`** | `spi_mosi` | Input | SPI Data input from host |
| **`ui_in[3]`** | `cpu_en` | Input | CPU Run Enable (1 = Run, 0 = Pause fetch) |
| **`ui_in[4]`** | `byte_select0` | Input | Output byte select bit 0 (`00`=[7:0], `01`=[15:8], `10`=[23:16], `11`=[31:24]) |
| **`ui_in[5]`** | `byte_select1` | Input | Output byte select bit 1 |
| **`ui_in[6]`** | `debug_select`| Input | 0 = Display `OUT` data register, 1 = Display `PC` |
| **`ui_in[7]`** | `in_d0` | Input | General-purpose data input bit 0 (used by `IN` instruction) |
| **`uo_out[7:0]`** | `out_d[7:0]` | Output | Full 8-bit data output bus (selected byte of latched `OUT` instruction data or `PC`) |
| **`uio[0]`** | `cpu_halt` | Output | High when CPU executes `HALT` (`0x04000000`) |
| **`uio[1]`** | `out_sig` | Output | Pulses high for 1 clock cycle when `OUT` executes |
| **`uio[2]`** | `prog_active`| Output | High while SPI programming is active |
| **`uio[3]`** | `in_d1` | Input | General-purpose data input bit 1 (used by `IN` instruction) |
| **`uio[4]`** | `uart_tx` | Output | UART TX serial output (`8N1`) |
| **`uio[5]`** | `uart_rx` | Input | UART RX serial input (`8N1`) |
| **`uio[6]`** | `in_d2` | Input | General-purpose data input bit 2 (used by `IN` instruction) |
| **`uio[7]`** | `in_d3` | Input | General-purpose data input bit 3 (used by `IN` instruction) |

---

# TESTING & VERIFICATION

Automated testing is performed using **Cocotb** in test.py:

1. **System Reset**: DUT is reset for 5 clock cycles.
2. **SPI Loading**: The testbench initiates an SPI transaction:
   * Starting Address: `0x00`
   * `0x44200014` = `LI  R1, 20` (Load 20 into R1)
   * `0x4440001E` = `LI  R2, 30` (Load 30 into R2)
   * `0x08611000` = `ADD R3, R1, R2` (R3 = 20 + 30 = 50)
   * `0x98030000` = `OUT R3` (Output R3 to external pins)
   * `0x04000000` = `HALT` (Halt CPU)
3. **Execution**: `CS_n` is brought HIGH. The CPU leaves reset, executes the loaded program from address `0x00`, outputs `50` (`0x32`) onto `uo_out`, and halts with `uio_out[0] == 1`.

**QSPI Programming**
This image is of the GTK wave that is the CPU being programmed by the test program over SPI.
<img width="1591" height="266" alt="qspi2" src="https://github.com/user-attachments/assets/4e61c534-c89a-4863-8101-b9664016a1f1" />

<img width="1582" height="226" alt="qspi1" src="https://github.com/user-attachments/assets/0c569a03-e3f1-4bb0-a986-d69cae940f0f" />

**Outputs**
Image of the CPU outputting 50 to it's pins and entering a halt state.

<img width="1600" height="249" alt="output2" src="https://github.com/user-attachments/assets/ba0d5496-d375-456a-914b-ec94e0b64845" />

<img width="1065" height="213" alt="output" src="https://github.com/user-attachments/assets/f6b54e63-2c4e-427f-9859-e9a1e0bea82b" />


# FPGA Verification
Using FPGAs.online by Tiny Tapeout I was able to get my CPU running on real hardware. I ran the FPGA_test.py program on it and it passed the test.
<img width="622" height="503" alt="fpga2" src="https://github.com/user-attachments/assets/ec4d0ca4-65f0-4e58-9523-004d771c6ea8" />

<img width="658" height="575" alt="fpga" src="https://github.com/user-attachments/assets/a6ee2ed7-c069-43d3-9f97-582d4a672d13" />


# Conclusion
I really enjoyed working on this project as it built on top of my Chip-8 emulator project and made me consider factors that go into actual hardware. I had to learn about clocks, logic, and the general workflow for getting a production file (through many hours with Librelane). For a future project I definitely want to work on a 32-bit CPU with more memory than what I have else since it feels a bit limiting. I also want to work on having it boot from a SPI Flash chip. Overall, I would say this is a project I'm really proud of.
