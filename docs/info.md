<!---
This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

This project combines two standalone CPUs onto a single 4x4 GF180MCU Tiny Tapeout tile (`tt_um_ace_dynoputer`) sharing a single 1 KB on-chip SRAM bank (`4 × 256×8` GF180MCU SRAM macros via `shared_sram_wrapper`):

- **AceputerV2 (`ui_in[7] = 0`)**: A 16-bit CPU (`Core16`) with 16 × 16-bit registers (`R0` hardwired to 0), 32-bit instructions, a multi-mode CORDIC accelerator (`SINCOS`, `ATAN`, `MAG`, `ROT`, `MUL`, `DIV`), and a QSPI host programming/output interface (`ui_in[0]` SCLK, `ui_in[1]` CS_N, `ui_in[5:2]` MOSI[3:0], `uo_out[3:0]` MISO[3:0]).
- **DynoPuter (`ui_in[7] = 1`)**: A 32-bit RISC-inspired CPU (`CPU32_Core`) with 32 × 32-bit registers (`R0` = 0, `R2` = SP), hardware stack (`PUSH`/`POP`/`CALL`/`RET`), sequential `MUL`/`DIV`/`MOD`, MMIO cycle counter (`0x1000`), full-duplex UART (`0x1010`–`0x1018` on `uio[4]`/`uio[5]`), and an SPI programmer (`ui_in[0]` CS_N, `ui_in[1]` SCLK, `ui_in[2]` MOSI).

The top-level module `tt_um_ace_dynoputer` multiplexes `ui_in`, `uio_in`, `uo_out`, `uio_out`, `uio_oe`, and the shared SRAM request/response bus based on `ui_in[7]` (`core_sel`), keeping the inactive core's inputs and SRAM handshakes cleanly gated so each core behaves as it does standalone (with `DynoPuter`'s `in_d0` bit tied to `0` because `ui_in[7]` is dedicated to `core_sel`).

## How to test

1. **AceputerV2 (`ui_in[7] = 0`)**:
   - Pull `rst_n` low for at least 5 clock cycles with `ui_in[7] = 0` and `ui_in[1] = 1` (`cs_n` idle high), then release `rst_n`.
   - Stream 32-bit words over QSPI (`ui_in[5:2]` nibble-wide MSB-first, clocked by `ui_in[0]`): send magic header `0x2856A7BC`, up to 255 instructions, and end marker `0x30000000`.
   - `Core16` begins executing from SRAM address `0` and streams `OUT` results (`{R[rs2], R[rs1]}`) back over `uo_out[3:0]` (`MISO[3:0]`).
2. **DynoPuter (`ui_in[7] = 1`)**:
   - Pull `rst_n` low with `ui_in[7] = 1`, `ui_in[3] = 1` (`cpu_en`), `ui_in[0] = 1` (`spi_cs_n` idle high), and `uio_in[5] = 1` (UART RX idle), then release `rst_n`.
   - Pull `ui_in[0]` low and shift the starting word address byte (`0x00`) followed by 32-bit big-endian instruction words over `ui_in[2]` (`spi_mosi`) using `ui_in[1]` (`spi_sclk`).
   - Raise `ui_in[0]` high to start execution; observe `OUT` or `PC` bytes on `uo_out[7:0]` selected by `ui_in[5:4]` (`byte_select`) and `ui_in[6]` (`debug_select`), and status pins on `uio[2:0]` (`prog_active`, `out_sig`, `cpu_halt`).

## External hardware

Optional UART serial adapter on `uio[4]` (TX) / `uio[5]` (RX) for DynoPuter UART communication, or an RP2040 / host microcontroller driving QSPI/SPI on `ui_in[5:0]`.
