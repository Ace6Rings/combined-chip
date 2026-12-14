/*
 * Combined Shared SRAM Wrapper for AceputerV2 + DynoPuter
 * SPDX-License-Identifier: Apache-2.0
 */

`include "ace_defines.vh"
`default_nettype none

module shared_sram_wrapper (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        core_sel,       // 0 = AceputerV2, 1 = DynoPuter

    // AceputerV2 interface (from sram_wrapper.v)
    input  wire        sram_req,
    input  wire [8:0]  req_sram_addr,
    input  wire [31:0] sram_w_data,
    input  wire [1:0]  sram_req_type,
    output wire        sram_rdy,
    output reg         sram_dat_rdy,
    output reg  [31:0] sram_out,

    // DynoPuter interface (from SRAM_Wrapper.v)
    input  wire        mem_req,
    input  wire        mem_wq,         // 1 for write, 0 for read
    input  wire [7:0]  mem_addr,
    input  wire [31:0] mem_wdata,
    output wire [31:0] mem_rdata,
    output reg         mem_ready
);

    // ------------------------------------------------------------------------
    // AceputerV2 SRAM FSM (unchanged except IDLE gated by !core_sel)
    // ------------------------------------------------------------------------
    reg  [2:0] state;
    localparam [2:0] IDLE         = 3'd0,
                     READ_ACTIVE  = 3'd1,
                     READ_CAPTURE = 3'd2,
                     WRITE_ACTIVE = 3'd3,
                     WRITE_HOLD   = 3'd4;

    reg        sram_addr_latch;
    reg  [3:0] sram_read;
    reg  [3:0] sram_str;
    reg  [7:0] sram_addr;
    reg  [1:0] saved_req;
    reg  [7:0] sram_din [3:0];

    assign sram_rdy = (state == IDLE);

    // ------------------------------------------------------------------------
    // DynoPuter SRAM handshake (unchanged except gated by core_sel)
    // ------------------------------------------------------------------------
    wire       dyno_cen  = ~mem_req;
    wire       dyno_gwen = ~(mem_req & mem_wq);
    wire [7:0] dyno_wen  = (mem_req && mem_wq) ? 8'h00 : 8'hFF;
    reg        req_seen;

    // ------------------------------------------------------------------------
    // Shared 4x 256x8 GF180 SRAM macros
    // ------------------------------------------------------------------------
    wire [7:0] sram_dout [3:0];

    wire [7:0] macro_addr = core_sel ? mem_addr         : sram_addr;
    wire [7:0] macro_d0   = core_sel ? mem_wdata[7:0]   : sram_din[0];
    wire [7:0] macro_d1   = core_sel ? mem_wdata[15:8]  : sram_din[1];
    wire [7:0] macro_d2   = core_sel ? mem_wdata[23:16] : sram_din[2];
    wire [7:0] macro_d3   = core_sel ? mem_wdata[31:24] : sram_din[3];
    wire [3:0] macro_cen  = core_sel ? {4{dyno_cen}}    : ~(sram_str | sram_read);
    wire [3:0] macro_gwen = core_sel ? {4{dyno_gwen}}   : ~sram_str;
    wire [7:0] macro_wen  = core_sel ? dyno_wen         : 8'h00;

    gf180mcu_ocd_ip_sram__sram256x8m8wm1 sram_inst_0 (
        .CLK  (clk),
        .A    (macro_addr),
        .D    (macro_d0),
        .Q    (sram_dout[0]),
        .CEN  (macro_cen[0]),
        .GWEN (macro_gwen[0]),
        .WEN  (macro_wen)
    );

    gf180mcu_ocd_ip_sram__sram256x8m8wm1 sram_inst_1 (
        .CLK  (clk),
        .A    (macro_addr),
        .D    (macro_d1),
        .Q    (sram_dout[1]),
        .CEN  (macro_cen[1]),
        .GWEN (macro_gwen[1]),
        .WEN  (macro_wen)
    );

    gf180mcu_ocd_ip_sram__sram256x8m8wm1 sram_inst_2 (
        .CLK  (clk),
        .A    (macro_addr),
        .D    (macro_d2),
        .Q    (sram_dout[2]),
        .CEN  (macro_cen[2]),
        .GWEN (macro_gwen[2]),
        .WEN  (macro_wen)
    );

    gf180mcu_ocd_ip_sram__sram256x8m8wm1 sram_inst_3 (
        .CLK  (clk),
        .A    (macro_addr),
        .D    (macro_d3),
        .Q    (sram_dout[3]),
        .CEN  (macro_cen[3]),
        .GWEN (macro_gwen[3]),
        .WEN  (macro_wen)
    );

    assign mem_rdata = {sram_dout[3], sram_dout[2], sram_dout[1], sram_dout[0]};

    // ------------------------------------------------------------------------
    // AceputerV2 sequential logic
    // ------------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            state           <= IDLE;
            sram_dat_rdy    <= 1'b0;
            sram_out        <= 32'd0;
            saved_req       <= `SRAM_READ_32;
            sram_addr_latch <= 1'b0;
            sram_read       <= 4'b0000;
            sram_str        <= 4'b0000;
            sram_addr       <= 8'h00;
            sram_din[0]     <= 8'd0;
            sram_din[1]     <= 8'd0;
            sram_din[2]     <= 8'd0;
            sram_din[3]     <= 8'd0;
        end else begin
            sram_dat_rdy <= 1'b0;

            case (state)
                IDLE: begin
                    sram_read <= 4'b0000;
                    sram_str  <= 4'b0000;
                    if (!core_sel && (sram_req == 1'b1)) begin
                        saved_req       <= sram_req_type;
                        sram_addr_latch <= req_sram_addr[8];
                        sram_addr       <= req_sram_addr[7:0];
                        case (sram_req_type)
                            `SRAM_READ_32: begin
                                sram_read <= 4'b1111;
                                state     <= READ_ACTIVE;
                            end
                            `SRAM_READ_16: begin
                                sram_read <= req_sram_addr[8] ? 4'b1100 : 4'b0011;
                                state     <= READ_ACTIVE;
                            end
                            `SRAM_WRITE_32: begin
                                sram_str    <= 4'b1111;
                                sram_din[3] <= sram_w_data[31:24];
                                sram_din[2] <= sram_w_data[23:16];
                                sram_din[1] <= sram_w_data[15:8];
                                sram_din[0] <= sram_w_data[7:0];
                                state       <= WRITE_ACTIVE;
                            end
                            `SRAM_WRITE_16: begin
                                if (req_sram_addr[8] == 1'b0) begin
                                    sram_str    <= 4'b0011;
                                    sram_din[1] <= sram_w_data[15:8];
                                    sram_din[0] <= sram_w_data[7:0];
                                end else begin
                                    sram_str    <= 4'b1100;
                                    sram_din[3] <= sram_w_data[15:8];
                                    sram_din[2] <= sram_w_data[7:0];
                                end
                                state <= WRITE_ACTIVE;
                            end
                        endcase
                    end
                end
                READ_ACTIVE: begin
                    state <= READ_CAPTURE;
                end
                READ_CAPTURE: begin
                    case (saved_req)
                        `SRAM_READ_16: begin
                            case (sram_addr_latch)
                                1'b0: sram_out <= {16'd0, sram_dout[1], sram_dout[0]};
                                1'b1: sram_out <= {16'd0, sram_dout[3], sram_dout[2]};
                            endcase
                        end
                        `SRAM_READ_32: begin
                            sram_out <= {sram_dout[3], sram_dout[2], sram_dout[1], sram_dout[0]};
                        end
                    endcase
                    sram_read    <= 4'b0000;
                    sram_dat_rdy <= 1'b1;
                    state        <= IDLE;
                end
                WRITE_ACTIVE: begin
                    state <= WRITE_HOLD;
                end
                WRITE_HOLD: begin
                    sram_str <= 4'b0000;
                    state    <= IDLE;
                end
                default: begin
                    sram_read <= 4'b0000;
                    sram_str  <= 4'b0000;
                    state     <= IDLE;
                end
            endcase
        end
    end

    // ------------------------------------------------------------------------
    // DynoPuter sequential logic
    // ------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mem_ready <= 1'b0;
            req_seen  <= 1'b0;
        end else begin
            mem_ready <= 1'b0;
            if (!core_sel || !mem_req) begin
                req_seen <= 1'b0;
            end
            if (core_sel && mem_req && !req_seen) begin
                req_seen  <= 1'b1;
                mem_ready <= 1'b1;
            end
        end
    end

endmodule

`default_nettype wire
