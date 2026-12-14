![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg) ![](../../workflows/fpga/badge.svg)

# AceputerV2 + DynoPuter (Combined GF180MCU Chip)

A Tiny Tapeout `4x4` GF180MCU (`gf180mcuD`) ASIC combining **AceputerV2** (16-bit CORDIC CPU by Steven Xie) and **DynoPuter** (32-bit RISC-inspired CPU by Johnny Chen) under a top-level multiplexer (`tt_um_ace_dynoputer`) sharing a single **1 KB (256 × 32-bit)** SRAM wrapper (`4 × gf180mcu_ocd_ip_sram__sram256x8m8wm1`).

## Architecture Overview

- **`tt_um_ace_dynoputer` (`src/project.v`)**: Selects between `ace_top` (`ui_in[7] = 0`) and `dyno_top` (`ui_in[7] = 1`), gates idle control inputs and SRAM handshakes for the inactive core, and multiplexes `uo_out`, `uio_out`, and `uio_oe`.
- **`shared_sram_wrapper` (`src/shared_sram_wrapper.v`)**: Hosts the 4 × 256×8 GF180 SRAM macros and implements both the AceputerV2 16/32-bit multi-state SRAM FSM and the DynoPuter 32-bit 1-cycle `mem_ready` handshake.
- **`ace_top` (`core_sel = 0`)**: Standalone AceputerV2 (`Core16`, `Control_Unit`, `ALU`, `cordic_accelerator`, `QSPI`).
- **`dyno_top` (`core_sel = 1`)**: Standalone DynoPuter (`CPU32_Core`, `SPI_Programmer`, `UART_TX`, `UART_RX`, MMIO cycle counter). Because `ui_in[7]` is dedicated to `core_sel`, `in_data[0]` is tied to `0` while `in_data[3:1]` remain on `uio_in[7,6,3]`.

## Pinout (`ui_in[7]` = `core_sel`)

| Pin | `core_sel = 0` (AceputerV2) | `core_sel = 1` (DynoPuter) |
| :--- | :--- | :--- |
| `ui_in[0]` | `spi_sclk` | `spi_cs_n` |
| `ui_in[1]` | `spi_cs_n` | `spi_sclk` |
| `ui_in[2]` | `qspi_mosi[0]` | `spi_mosi` |
| `ui_in[3]` | `qspi_mosi[1]` | `cpu_en` |
| `ui_in[4]` | `qspi_mosi[2]` | `byte_select[0]` |
| `ui_in[5]` | `qspi_mosi[3]` | `byte_select[1]` |
| `ui_in[6]` | Unused | `debug_select` (`0`=OUT, `1`=PC) |
| `ui_in[7]` | `core_sel` (`0`) | `core_sel` (`1`) |
| `uo_out[3:0]` | `qspi_miso[3:0]` | `out_d[3:0]` |
| `uo_out[7:4]` | `4'b0000` | `out_d[7:4]` |
| `uio[0]` | Unused (`0`) | `cpu_halt` (out) |
| `uio[1]` | Unused (`0`) | `out_sig` (out) |
| `uio[2]` | Unused (`0`) | `prog_active` (out) |
| `uio[3]` | Unused (`0`) | `in_d[1]` (in) |
| `uio[4]` | Unused (`0`) | `uart_tx` (out) |
| `uio[5]` | Unused (`0`) | `uart_rx` (in) |
| `uio[6]` | Unused (`0`) | `in_d[2]` (in) |
| `uio[7]` | Unused (`0`) | `in_d[3]` (in) |

## Repository Setup & Simulation

Make sure submodules are initialized after cloning:

```bash
git submodule update --init --recursive
```

Run Cocotb + Icarus Verilog RTL tests:

```bash
cd test
make -B
```
