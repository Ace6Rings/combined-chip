/*
 * Copyright (c) 2026 Johnny Chen
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module UART_TX (
    input  wire clk,
    input  wire rst_n,
    input  wire tx_start,
    input  wire [7:0] tx_data,
    input  wire [15:0] baud_div,
    output reg tx,
    output wire tx_busy
);

    reg busy_reg;
    reg [8:0] shift_reg; // {stop_bit(1), data[7:0]}
    reg [3:0] bit_cnt;
    reg [15:0] baud_cnt;

    assign tx_busy = busy_reg | tx_start;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx <= 1'b1; // idle is high
            busy_reg <= 1'b0;
            shift_reg <= 9'h1FF;
            bit_cnt <= 4'd0;
            baud_cnt <= 16'd0;

        end else if (!busy_reg) begin
            tx <= 1'b1;
            if (tx_start) begin
                busy_reg <= 1'b1;
                tx <= 1'b0; // start bit
                shift_reg <= {1'b1, tx_data};
                bit_cnt <= 4'd9; // 8 data bits + 1 stop bit
                baud_cnt <= 16'd0;
            end
        end else begin
            if ((baud_cnt + 16'd1) >= baud_div) begin
                baud_cnt <= 16'd0;
                if (bit_cnt == 4'd0) begin
                    busy_reg <= 1'b0;
                    tx <= 1'b1;
                end else begin
                    tx <= shift_reg[0];
                    shift_reg <= {1'b1, shift_reg[8:1]};
                    bit_cnt <= bit_cnt - 4'd1;
                end
            end else begin
                baud_cnt <= baud_cnt + 16'd1;
            end
        end
    end

endmodule




module UART_RX (
    input  wire clk,
    input  wire rst_n,
    input  wire rx,
    input  wire [15:0] baud_div,
    output reg [7:0] rx_data,
    output reg rx_valid_pulse
);

    localparam [1:0]
    STATE_IDLE = 2'd0,
    STATE_START = 2'd1,
    STATE_DATA = 2'd2,
    STATE_STOP = 2'd3;

    reg [1:0] state;
    reg [1:0] rx_sync;
    reg [15:0] baud_cnt;
    reg [2:0] bit_cnt;
    reg [7:0] shift_reg;

    wire rx_bit = rx_sync[1];
    wire [15:0] half_baud = {1'b0, baud_div[15:1]};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_sync <= 2'b11;
            state <= STATE_IDLE;
            baud_cnt <= 16'd0;
            bit_cnt <= 3'd0;
            shift_reg <= 8'd0;
            rx_data <= 8'd0;
            rx_valid_pulse <= 1'b0;
        end else begin
            rx_sync <= {rx_sync[0], rx};
            rx_valid_pulse <= 1'b0;

            case (state)
                STATE_IDLE: begin
                    baud_cnt <= 16'd0;
                    bit_cnt <= 3'd0;
                    if (!rx_bit) begin
                        state <= STATE_START; //if possible state bit go to start
                    end
                end

                STATE_START: begin
                    if ((baud_cnt + 16'd1) >= half_baud) begin //checks in the middle of the baud for best reading
                        baud_cnt <= 16'd0;
                        if (!rx_bit) begin
                            state <= STATE_DATA; //if good, read data
                        end else begin
                            state <= STATE_IDLE;
                        end
                    end else begin
                        baud_cnt <= baud_cnt + 16'd1; //iincrements to wait for the baud middle
                    end
                end


                STATE_DATA: begin
                    if ((baud_cnt + 16'd1) >= baud_div) begin
                        baud_cnt  <= 16'd0;
                        shift_reg <= {rx_bit, shift_reg[7:1]}; //shifts in data
                        if (bit_cnt == 3'd7) begin
                            state <= STATE_STOP; //reaches byte = stop
                        end else begin
                            bit_cnt <= bit_cnt + 3'd1;
                        end
                    end else begin
                        baud_cnt <= baud_cnt + 16'd1;
                    end
                end

                STATE_STOP: begin
                    if ((baud_cnt + 16'd1) >= baud_div) begin
                        baud_cnt <= 16'd0; //clears reg
                        if (rx_bit) begin
                            rx_data <= shift_reg; //sends data out
                            rx_valid_pulse <= 1'b1;
                        end
                        state <= STATE_IDLE;
                    end else begin
                        baud_cnt <= baud_cnt + 16'd1;
                    end
                end

                default: state <= STATE_IDLE;

            endcase
        end
    end
endmodule

`default_nettype wire