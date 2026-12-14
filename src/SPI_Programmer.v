/*
 * Copyright (c) 2026 Johnny Chen
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none
`include "defines.vh"

module SPI_Programmer(
    input wire clk,
    input wire rst_n,

    input wire spi_cs_n, // chip select
    input wire spi_sclk, //spi clock
    input wire spi_mosi, // data in

    output wire prog_active,

    //memory stuff
    output reg mem_req,
    output reg mem_wq,
    output reg [ADDR_WIDTH-1:0] mem_addr,
    output reg [WORD_WIDTH-1:0] mem_wdata,
    input wire mem_ready

);

// registers to store past states to detect edge
reg [2:0] cs_sync;
reg [2:0] sclk_sync;
reg [1:0] mosi_sync;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin //resets to base state
         cs_sync <= 3'b111; //all high aka nothing cuz its active low
         sclk_sync <= 3'b000;
         mosi_sync <= 2'b00;
    end else begin
        //stores the most recent result/signal in LSB
        cs_sync <= {cs_sync[1:0], spi_cs_n};
        sclk_sync <= {sclk_sync[1:0], spi_sclk};
        mosi_sync <= {mosi_sync[0], spi_mosi};
    end
end

wire cs_active = ~cs_sync[1]; // negative cuz enable low
wire sclk_rising = (sclk_sync[2:1] == 2'b01); // if it went from low to high then rising thingy
wire mosi_bit = mosi_sync[1];

assign prog_active = cs_active; // active so in control of sram


reg [2:0] bit_cnt; // counts the number of bits recieved up till a byte
reg [7:0] shift_reg;
reg [7:0] rx_byte; // full byte
reg byte_valid;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        bit_cnt <= 3'b000;
        shift_reg <= 8'h00;
        rx_byte <= 8'h00;
        byte_valid <= 1'b0;
    end else if (!cs_active) begin
        bit_cnt <= 3'b000; //set bit count to zero
        byte_valid <= 1'b0;
    end else begin 
        byte_valid <= 1'b0;
        if (sclk_rising) begin
            shift_reg <= {shift_reg[6:0], mosi_bit}; // shifts in read bit

            //if complete byte
            if (bit_cnt == 3'd7) begin
                bit_cnt <= 3'd0; // resets the bit counter
                rx_byte <= {shift_reg[6:0], mosi_bit};
                byte_valid <= 1'b1;
            end else begin
                bit_cnt <= bit_cnt + 3'b1; // increments bit count if not full bit
            end
        end

    end
end

//states for reading bytes or writing to mem, etc
localparam [2:0]
STATE_ADDR = 3'd0, //set target write address
STATE_BYTE_3 = 3'd1,//MSB byte
STATE_BYTE_2 = 3'd2, 
STATE_BYTE_1 = 3'd3, 
STATE_BYTE_0 = 3'd4, //low byte
STATE_MEM_WAIT = 3'd5; //write to SRAM

reg [2:0] state;
reg [7:0] byte_3_reg;
reg [7:0] byte_2_reg;
reg [7:0] byte_1_reg;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        state <= STATE_ADDR;
        mem_addr <= {ADDR_WIDTH{1'b0}};
        mem_req <= 1'b0;
        mem_wq <= 1'b0;
        mem_wdata <= {WORD_WIDTH{1'b0}};
        byte_3_reg <= 8'h00;
        byte_2_reg <= 8'h00;
        byte_1_reg <= 8'h00;
    end else if (!cs_active) begin
        state <= STATE_ADDR;
        mem_req <= 1'b0;
        mem_wq <= 1'b0;
    end else begin
        case (state)

            STATE_ADDR: begin
                mem_req <= 1'b0;
                mem_wq <= 1'b0;
                
                if (byte_valid) begin
                    mem_addr <= rx_byte;
                    state <= STATE_BYTE_3;
                end
            end

            STATE_BYTE_3: begin
                if (byte_valid) begin
                    byte_3_reg <= rx_byte;
                    state <= STATE_BYTE_2;
                end
            end

            STATE_BYTE_2: begin
                if (byte_valid) begin
                    byte_2_reg <= rx_byte;
                    state <= STATE_BYTE_1;
                end
            end

            STATE_BYTE_1: begin
                if (byte_valid) begin
                    byte_1_reg <= rx_byte;
                    state <= STATE_BYTE_0;
                end
            end


            STATE_BYTE_0: begin
                if (byte_valid) begin
                    // we have full byte so send request to write
                    mem_wdata <= {byte_3_reg, byte_2_reg, byte_1_reg, rx_byte};
                    mem_req <= 1'b1;
                    mem_wq <= 1'b1;
                    state <= STATE_MEM_WAIT;
                end
            end

            //wait for sram to confirm good write
            STATE_MEM_WAIT: begin
                if (mem_ready) begin
                    mem_req <= 1'b0;
                    mem_wq <= 1'b0;
                    mem_addr <= mem_addr + 1'd1; // move to next memory address

                    state <= STATE_BYTE_3;
                end
            end

            default: begin
                state <= STATE_ADDR;
            end
        endcase
    end
end
 
endmodule

`default_nettype wire