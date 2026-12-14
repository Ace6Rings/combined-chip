/*
 * Copyright (c) 2024 Steven Xie
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module QSPI (
    input wire                  clk,    // system clock
    input wire                 sclk,    // SPI CLOCK should be 4x-8x slower than clk
    input wire                 cs_n,    // SPI Chip Select (active low)
    //output wire          cs_n_out,    // for if this module wants to recieve something from another slave, so this chip would be the master. beyond the scope of current project
    input wire                rst_n,    // RESET (active low)
    input wire  [3:0]          mosi,    // SPI Master Out Slave In
    output reg  [3:0]          miso,    // SPI Master In Slave Out

    //input wire               rx_req,    // CPU wants to receive something via SPI
    //input wire             rx_ready,    //SPI is able to receive note: this is prolly useless ngl
    input wire               rx_ack,    //acknowledge signal to indicate that data has been received
    output reg             rx_valid,    //data valid signal to indicate that rx_data is valid
    output reg  [31:0]      rx_data,    //data to cpu from spi
    
    
    input  wire              tx_req,    // CPU wants to output something via SPI
    output reg               tx_ack,    //acknowledge to indicate that data has been sent
    output wire            tx_ready,    //SPI is able to transmit
    input  wire [31:0]      tx_data,    //data from cpu to spi
    output wire          spi_active     //!cs_n, indicate that SPI is active
);

// SYNC DECLARATIONS
// MISC SYNC
reg [2:0] sclk_sync;
reg [2:0] cs_n_sync;
// RX SYNC
reg [3:0] rx_sync [1:0]; //MOSI BUFFER


           


// SYNC LOGIC
always @(posedge clk) begin
    if (!rst_n) begin
        sclk_sync  <= 3'b000;
        rx_sync[0] <= 4'b0000;
        rx_sync[1] <= 4'b0000;
        cs_n_sync  <= 3'b111;
    end
    else begin
        sclk_sync[0] <= sclk;
        sclk_sync[1] <= sclk_sync[0];
        sclk_sync[2] <= sclk_sync[1];

        rx_sync[0] <= mosi;
        rx_sync[1] <= rx_sync[0];

        cs_n_sync[0] <= cs_n;
        cs_n_sync[1] <= cs_n_sync[0];
        cs_n_sync[2] <= cs_n_sync[1];
    end

end

// CS EDGE
reg  cs_n_negedge,
     cs_n_posedge;

always @(*) begin
    if (cs_n_sync[1] == 1'b1 && cs_n_sync[2] == 1'b0) begin
        cs_n_posedge = 1'b1;
        cs_n_negedge = 1'b0;
    end
    else if (cs_n_sync[1] == 1'b0 && cs_n_sync[2] == 1'b1) begin
        cs_n_posedge = 1'b0;
        cs_n_negedge = 1'b1;
    end
    else begin
        cs_n_posedge = 1'b0;
        cs_n_negedge = 1'b0;
    end
end

// SCLK EDGE
reg  sclk_negedge,
     sclk_posedge;


always @(*) begin
    if (sclk_sync[1] == 1'b1 && sclk_sync[2] == 1'b0) begin
        sclk_posedge = 1'b1;
        sclk_negedge = 1'b0;
    end
    else if (sclk_sync[1] == 1'b0 && sclk_sync[2] == 1'b1) begin
        sclk_posedge = 1'b0;
        sclk_negedge = 1'b1;
    end
    else begin
        sclk_posedge = 1'b0;
        sclk_negedge = 1'b0;
    end
end

//OUTPUTS
assign spi_active = !cs_n_sync[1];
assign tx_ready = (!rx_flag && !tx_ack && !tx_flag);


// REAL LOGIC
reg [31:0]  rx_shift_reg;
reg [31:0]  tx_shift_reg;
reg [2:0]  rx_counter;
reg [2:0]  tx_counter;
reg           tx_flag;
reg           rx_flag;
 
//sclk stuff
wire sclk_rising  = sclk_posedge;
wire sclk_falling = sclk_negedge;

always @(posedge clk) begin
    if (!rst_n) begin 
        miso         <= 4'b0000;
        rx_valid     <= 1'b0;
        rx_data      <= 32'h00000000;
        rx_shift_reg <= 32'h00000000;
        rx_counter   <= 3'd0;
        rx_flag      <= 1'b0;

        tx_ack       <= 1'b0;
        tx_shift_reg <= 32'h00000000;
        tx_counter   <= 3'd0;
        tx_flag      <= 1'b0;
    end
    else begin
        //RX
        if (rx_ack) begin
            rx_valid <= 1'b0; //reset rx_valid to false
        end
        if (cs_n_sync[2]) begin
            rx_counter <= 3'd0; //reset
            rx_flag    <= 1'd0;
        end
        else if (!rx_valid && !tx_req && sclk_rising) begin
            rx_shift_reg <= {rx_shift_reg[27:0], rx_sync[1]};
            rx_counter   <= rx_counter + 3'd1; //increment by 1
            rx_flag      <= 1'b1;

            if (rx_counter == 3'b111) begin
                rx_data  <= {rx_shift_reg[27:0], rx_sync[1]};
                rx_valid <= 1'b1; //set to true
                rx_flag  <= 1'b0;
            end
        end

        //TX

        if (!tx_req) begin //reset
            tx_counter <= 3'b000;
            tx_ack     <= 1'b0;
            tx_flag    <= 1'b0;
        end
        else if (cs_n_posedge && tx_flag && !tx_ack) begin
            miso         <= 4'b0000;
            tx_shift_reg <= 32'b0;
            tx_counter   <= 3'b000;
            tx_flag      <= 1'b0;
            tx_ack       <= 1'b1;
        end
        else if (!tx_flag && !tx_ack) begin
            miso         <= tx_data[31:28]; //preloads most significant nibble
            tx_shift_reg <= {tx_data [27:0], 4'b0000};
            tx_flag      <= 1'b1;
            tx_counter   <= 3'b000;
        end
        else if (spi_active && tx_flag) begin
            if (sclk_rising) begin
                if (tx_counter != 3'd7) begin
                   tx_counter <= tx_counter + 3'd1;
                end   
                else begin // stop transmitting here
                   tx_flag    <= 1'd0;
                   tx_counter <= 3'd0;
                   tx_ack     <= 1'd1;
                end
            end
            if (sclk_falling) begin
                miso <= tx_shift_reg [31:28];
                tx_shift_reg <= tx_shift_reg << 4;
            end
        end
    end
end
endmodule

`default_nettype wire