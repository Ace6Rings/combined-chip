/*
 * Combined TinyTapeout Top Module: AceputerV2 + DynoPuter
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module tt_um_ace_dynoputer (
    input  wire [7:0] ui_in,    // Dedicated inputs (ui_in[7] = core_sel: 0=AceputerV2, 1=DynoPuter)
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset (kept clean, un-gated)
);

    wire core_sel = ui_in[7]; // 0 = AceputerV2, 1 = DynoPuter

    // Input gating when inactive (keeps rst_n clean without combinational reset gating)
    wire [7:0] ace_ui_in   = core_sel ? 8'b0000_0010 : {2'b00, ui_in[5:0]}; // idle cs_n=1, sclk=0, mosi=0
    wire       ace_ena     = ena & ~core_sel;
    wire [7:0] ace_uio_in  = 8'b0000_0000;

    wire [7:0] dyno_ui_in  = core_sel ? {1'b0, ui_in[6:0]} : 8'b0000_0001; // idle spi_cs_n=1, sclk=0, mosi=0, cpu_en=0
    wire       dyno_ena    = ena & core_sel;
    wire [7:0] dyno_uio_in = core_sel ? uio_in : 8'b0010_0000;             // idle uart_rx (uio_in[5]) = 1

    // Core outputs
    wire [7:0] ace_uo_out,  ace_uio_out,  ace_uio_oe;
    wire [7:0] dyno_uo_out, dyno_uio_out, dyno_uio_oe;

    // Shared SRAM buses
    wire        ace_sram_req;
    wire [8:0]  ace_sram_addr;
    wire [1:0]  ace_sram_req_type;
    wire [31:0] ace_sram_w_data;
    wire [31:0] ace_sram_out;
    wire        ace_sram_rdy;
    wire        ace_sram_dat_rdy;

    wire        dyno_mem_req;
    wire        dyno_mem_wq;
    wire [7:0]  dyno_mem_addr;
    wire [31:0] dyno_mem_wdata;
    wire [31:0] dyno_sram_rdata;
    wire        dyno_sram_ready;

    ace_top u_aceputer (
        .ui_in         (ace_ui_in),
        .uo_out        (ace_uo_out),
        .uio_in        (ace_uio_in),
        .uio_out       (ace_uio_out),
        .uio_oe        (ace_uio_oe),
        .ena           (ace_ena),
        .clk           (clk),
        .rst_n         (rst_n),
        .sram_req      (ace_sram_req),
        .sram_addr     (ace_sram_addr),
        .sram_req_type (ace_sram_req_type),
        .sram_w_data   (ace_sram_w_data),
        .sram_out      (ace_sram_out),
        .sram_rdy      (ace_sram_rdy & ~core_sel),
        .sram_dat_rdy  (ace_sram_dat_rdy & ~core_sel)
    );

    dyno_top u_dynoputer (
        .ui_in         (dyno_ui_in),
        .uo_out        (dyno_uo_out),
        .uio_in        (dyno_uio_in),
        .uio_out       (dyno_uio_out),
        .uio_oe        (dyno_uio_oe),
        .ena           (dyno_ena),
        .clk           (clk),
        .rst_n         (rst_n),
        .mem_req       (dyno_mem_req),
        .mem_wq        (dyno_mem_wq),
        .mem_addr      (dyno_mem_addr),
        .mem_wdata     (dyno_mem_wdata),
        .sram_rdata    (dyno_sram_rdata),
        .sram_ready    (dyno_sram_ready & core_sel)
    );

    shared_sram_wrapper u_shared_sram (
        .clk           (clk),
        .rst_n         (rst_n),
        .core_sel      (core_sel),
        .sram_req      (ace_sram_req & ~core_sel),
        .req_sram_addr (ace_sram_addr),
        .sram_w_data   (ace_sram_w_data),
        .sram_req_type (ace_sram_req_type),
        .sram_rdy      (ace_sram_rdy),
        .sram_dat_rdy  (ace_sram_dat_rdy),
        .sram_out      (ace_sram_out),
        .mem_req       (dyno_mem_req & core_sel),
        .mem_wq        (dyno_mem_wq),
        .mem_addr      (dyno_mem_addr),
        .mem_wdata     (dyno_mem_wdata),
        .mem_rdata     (dyno_sram_rdata),
        .mem_ready     (dyno_sram_ready)
    );

    // Output & tri-state multiplexers
    assign uo_out  = core_sel ? dyno_uo_out  : ace_uo_out;
    assign uio_out = core_sel ? dyno_uio_out : ace_uio_out;
    assign uio_oe  = core_sel ? dyno_uio_oe  : ace_uio_oe;

endmodule

`default_nettype wire
