/*
 * Copyright (c) 2026 Johnny Chen
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none
`include "defines.vh"

module dyno_top (
    input  wire [7:0]            ui_in,      // Dedicated inputs
    output wire [7:0]            uo_out,     // Dedicated outputs
    input  wire [7:0]            uio_in,     // IOs: Input path
    output wire [7:0]            uio_out,    // IOs: Output path
    output wire [7:0]            uio_oe,     // IOs: Enable path (active high: 0=input, 1=output)
    input  wire                  ena,        // always 1 when the design is powered, so you can ignore it
    input  wire                  clk,        // clock
    input  wire                  rst_n,      // reset_n - low to reset

    // Shared SRAM interface (connected to shared_sram_wrapper in tt_um_ace_dynoputer)
    output wire                  mem_req,
    output wire                  mem_wq,
    output wire [7:0]            mem_addr,
    output wire [WORD_WIDTH-1:0] mem_wdata,
    input  wire [WORD_WIDTH-1:0] sram_rdata,
    input  wire                  sram_ready
);

  wire spi_cs_n = ui_in[0];
  wire spi_sclk = ui_in[1];
  wire spi_mosi = ui_in[2];
  wire cpu_en_input = ui_in[3];
  wire [1:0] byte_select = ui_in[5:4]; // switch between the total 32 bits
  wire debug_select = ui_in[6]; // 1 for pc on the out

  wire cpu_run_en = ena && cpu_en_input;

  assign uio_oe = 8'b00010111; // uio[4], uio[2:0] outputs; uio[7:5], uio[3] inputs

  // SPI Programming
  wire prog_active;
  wire prog_mem_req;
  wire prog_mem_wq;
  wire [ADDR_WIDTH-1:0] prog_mem_addr;
  wire [WORD_WIDTH-1:0] prog_mem_wdata;

  // CPU memory wires
  wire cpu_mem_req;
  wire cpu_mem_wq;
  wire [WORD_WIDTH-1:0] cpu_mem_addr;
  wire [WORD_WIDTH-1:0] cpu_mem_wdata;

  // CPU outputs
  wire cpu_halt;
  wire cpu_out_sig;
  wire [WORD_WIDTH-1:0] cpu_out_data;
  wire [WORD_WIDTH-1:0] cpu_pc;

  wire cpu_rst_n = rst_n && !prog_active; // resets when programmer active
  // ui_in[7] is dedicated to core_sel in tt_um_ace_dynoputer, so in_d[3:1] keep positions [3:1] and bit 0 is tied low
  wire [7:0] cpu_inputs = {4'b0000, uio_in[7:6], uio_in[3], 1'b0};

  // MMIO decode (>= 0x1000)
  wire cpu_is_mmio = !prog_active && cpu_mem_req && (cpu_mem_addr >= MMIO_BASE_ADDR);

  // switching between who has control over sram (programmer vs cpu, gated during MMIO)
  assign mem_req   = prog_active ? prog_mem_req : (cpu_is_mmio ? 1'b0 : cpu_mem_req);
  assign mem_wq    = prog_active ? prog_mem_wq  : cpu_mem_wq;
  assign mem_addr  = prog_active ? prog_mem_addr : cpu_mem_addr[7:0];
  assign mem_wdata = prog_active ? prog_mem_wdata : cpu_mem_wdata;

  // Free-running 32-bit cycle counter (0x1000) & UART MMIO (0x1010..0x1018)
  reg [WORD_WIDTH-1:0] cycle_cnt;
  reg [WORD_WIDTH-1:0] mmio_rdata;
  reg mmio_ready;

  reg uart_tx_start;
  reg [7:0] uart_tx_data;
  reg [15:0] uart_baud_div;
  wire uart_tx_pin;
  wire uart_tx_busy;

  wire uart_rx_pin = uio_in[5];
  wire [7:0] uart_rx_byte;
  wire uart_rx_done;
  reg [7:0] uart_rx_buf;
  reg uart_rx_valid;
  reg uart_rx_overrun;

  wire mmio_rx_read = cpu_is_mmio && !mmio_ready && !cpu_mem_wq && (cpu_mem_addr == MMIO_UART_DATA);

  always @(posedge clk or negedge cpu_rst_n) begin
    if (!cpu_rst_n) begin
      cycle_cnt <= 32'd0;
      mmio_rdata <= 32'd0;
      mmio_ready <= 1'b0;
      uart_tx_start <= 1'b0;
      uart_tx_data <= 8'd0;
      uart_baud_div <= 16'd87; //~115200 baud at 10 MHz
      uart_rx_buf <= 8'd0;
      uart_rx_valid <= 1'b0;
      uart_rx_overrun <= 1'b0;
    end else begin
      cycle_cnt <= cycle_cnt + 32'd1;
      uart_tx_start <= 1'b0;

      if (cpu_is_mmio && !mmio_ready) begin
        mmio_ready <= 1'b1;

        if (cpu_mem_wq) begin
          case (cpu_mem_addr)
            MMIO_UART_DATA: begin
              if (!uart_tx_busy) begin
                uart_tx_data <= cpu_mem_wdata[7:0];
                uart_tx_start <= 1'b1;
              end
            end
            MMIO_UART_BAUD: uart_baud_div <= cpu_mem_wdata[15:0];
            default: ;
          endcase
        end else begin
          case (cpu_mem_addr)
            MMIO_CYCLE_CNT: mmio_rdata <= cycle_cnt;
            MMIO_UART_DATA: begin
              mmio_rdata <= {24'd0, uart_rx_buf};
              uart_rx_valid <= 1'b0;
              uart_rx_overrun <= 1'b0;
            end
            MMIO_UART_STATUS: mmio_rdata <= {29'd0, uart_rx_overrun, uart_rx_valid, uart_tx_busy};
            MMIO_UART_BAUD: mmio_rdata <= {16'd0, uart_baud_div};
            default: mmio_rdata <= 32'd0;
          endcase
        end
      end else begin
        mmio_ready <= 1'b0;
      end

      if (uart_rx_done) begin
        if (uart_rx_valid && !mmio_rx_read) begin
          uart_rx_overrun <= 1'b1;
        end
        uart_rx_buf <= uart_rx_byte;
        uart_rx_valid <= 1'b1;
      end
    end
  end

  UART_TX u_uart_tx (
    .clk (clk),
    .rst_n (cpu_rst_n),
    .tx_start (uart_tx_start),
    .tx_data (uart_tx_data),
    .baud_div (uart_baud_div),
    .tx (uart_tx_pin),
    .tx_busy (uart_tx_busy)
  );

  UART_RX u_uart_rx (
    .clk (clk),
    .rst_n (cpu_rst_n),
    .rx (uart_rx_pin),
    .baud_div (uart_baud_div),
    .rx_data (uart_rx_byte),
    .rx_valid_pulse (uart_rx_done)
  );

  wire [WORD_WIDTH-1:0] cpu_mem_rdata = cpu_is_mmio ? mmio_rdata : sram_rdata;
  wire cpu_mem_ready = cpu_is_mmio ? mmio_ready : sram_ready;

  SPI_Programmer spi_programmer(
    .clk(clk),
    .rst_n(rst_n),
    .spi_cs_n(spi_cs_n),
    .spi_sclk(spi_sclk),
    .spi_mosi(spi_mosi),
    .prog_active(prog_active),
    .mem_req(prog_mem_req),
    .mem_wq(prog_mem_wq),
    .mem_addr(prog_mem_addr),
    .mem_wdata(prog_mem_wdata),
    .mem_ready(sram_ready)
  );

  CPU32_Core cpu_main(
    .clk(clk),
    .rst_n(cpu_rst_n),
    .en(cpu_run_en),
    .mem_req(cpu_mem_req),
    .mem_wq(cpu_mem_wq),
    .mem_addr(cpu_mem_addr),
    .mem_wdata(cpu_mem_wdata),
    .mem_rdata(cpu_mem_rdata),
    .mem_ready(cpu_mem_ready),
    .halt(cpu_halt),
    .out_sig(cpu_out_sig),
    .out_data(cpu_out_data),
    .in_data(cpu_inputs),
    .pc(cpu_pc)
  );

  reg [WORD_WIDTH-1:0] latched_out_data;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      latched_out_data <= 32'd0;
    end else if (cpu_out_sig) begin
      latched_out_data <= cpu_out_data;
    end
  end

  reg [7:0] selected_out_byte;
  reg [7:0] selected_pc_byte;

  always @(*) begin
    case (byte_select)
      2'b00: selected_out_byte = latched_out_data[7:0];
      2'b01: selected_out_byte = latched_out_data[15:8];
      2'b10: selected_out_byte = latched_out_data[23:16];
      2'b11: selected_out_byte = latched_out_data[31:24];
    endcase
    case (byte_select)
      2'b00: selected_pc_byte = cpu_pc[7:0];
      2'b01: selected_pc_byte = cpu_pc[15:8];
      2'b10: selected_pc_byte = cpu_pc[23:16];
      2'b11: selected_pc_byte = cpu_pc[31:24];
    endcase
  end

  assign uo_out = debug_select ? selected_pc_byte : selected_out_byte;

  assign uio_out[0] = cpu_halt;
  assign uio_out[1] = cpu_out_sig;
  assign uio_out[2] = prog_active;
  assign uio_out[3] = 1'b0;
  assign uio_out[4] = uart_tx_pin;
  assign uio_out[7:5] = 3'b000;

  // List all unused inputs to prevent warnings
  wire _unused = &{ui_in[7], uio_in[4], uio_in[2:0], 1'b0};

endmodule

`default_nettype wire
