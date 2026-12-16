`default_nettype none
`include "ace_defines.vh"

module cordic_accelerator (
    //operands and outputs
    input wire         clk,
    input wire       rst_n,
    input wire   cordic_en,

    input wire [15:0] VAL1,
    input wire [15:0] VAL2,
    input wire [15:0] VAL3,

    output reg [15:0] OUT_A,
    output reg [15:0] OUT_B,

    //flags
    input wire         cordic_linear,
    input wire         cordic_vector,
    input wire        cordic_scale_k,
    input wire [1:0]    cordic_x_sel,
    input wire [1:0]    cordic_y_sel,
    input wire [1:0]    cordic_z_sel,
    input wire [1:0] cordic_res1_sel,
    input wire [1:0] cordic_res2_sel,

    output reg [3:0]    cordic_flags,
    output reg            cordic_rdy,
    output reg            cordic_out
);
//latches
reg lat_linear, lat_vector, lat_scale_k;
(* fsm_encoding = "none" *) reg [1:0] lat_res1_sel, lat_res2_sel;
//welcome to states brother
reg state;

localparam IDLE    = 1'b0,
           EXECUTE = 1'b1;

//general purpose registers
reg signed [19:0] OP_A, OP_B, OP_C, atan_val, z_step; //to calculate and stuff
reg signed [19:0] next_x, next_y, next_z, x_shift, y_shift, round_x, round_y, round_z;
reg dir_pos; //1 = positive, 0 = negative;
reg [15:0] in_x, in_y, in_z, saved_atan;
reg [4:0] counter; //for 32 total iterations, usually 16 tho
reg eff_linear, eff_vector;

//welcome to combinational logic brother
always @(*) begin
    in_x = 16'd0;
    in_y = 16'd0;
    in_z = 16'd0;

    case (cordic_x_sel)
        2'b00:   in_x = `CORDIC_K;
        2'b01:   in_x = VAL1;
        2'b10:   in_x = VAL2;
        default: in_x = 16'd0;
    endcase

    case (cordic_y_sel)
        2'b00:   in_y = 16'd0;
        2'b01:   in_y = VAL1;
        2'b10:   in_y = VAL2;
        default: in_y = 16'd0;
    endcase

    case (cordic_z_sel)
        2'b00:   in_z = 16'd0;
        2'b01:   in_z = VAL1;
        2'b10:   in_z = VAL2;
        2'b11:   in_z = VAL3;
        default: in_z = 16'd0;
    endcase

    case (counter[3:0])
        4'd0:    atan_val = 20'sh20000; // 45.000 deg
        4'd1:    atan_val = 20'sh12E40; // 26.565 deg
        4'd2:    atan_val = 20'sh09FB4; // 14.036 deg
        4'd3:    atan_val = 20'sh05111; //  7.125 deg
        4'd4:    atan_val = 20'sh028B1; //  3.576 deg
        4'd5:    atan_val = 20'sh0145D; //  1.790 deg
        4'd6:    atan_val = 20'sh00A2F; //  0.895 deg
        4'd7:    atan_val = 20'sh00518; //  0.448 deg
        4'd8:    atan_val = 20'sh0028C; //  0.224 deg
        4'd9:    atan_val = 20'sh00146; //  0.112 deg
        4'd10:   atan_val = 20'sh000A3; //  0.056 deg
        4'd11:   atan_val = 20'sh00051; //  0.028 deg
        4'd12:   atan_val = 20'sh00029; //  0.014 deg
        4'd13:   atan_val = 20'sh00014; //  0.007 deg
        4'd14:   atan_val = 20'sh0000A; //  0.003 deg
        4'd15:   atan_val = 20'sh00005; //  0.002 deg
        default: atan_val = 20'sh00000;
    endcase

    x_shift = OP_A >>> counter[3:0];
    y_shift = OP_B >>> counter[3:0];

    eff_linear = lat_linear | counter[4];
    eff_vector = counter[4] ? 1'b0 : lat_vector;

    dir_pos = (!eff_vector) ? ~OP_C[19] : OP_B[19];
    z_step  = eff_linear ? (20'sh40000 >>> counter[3:0]) : atan_val;

    if (dir_pos == 1'b1) begin
        next_x = eff_linear ? OP_A : (OP_A - y_shift);
        next_y = OP_B + x_shift;
        next_z = OP_C - z_step;
    end else begin
        next_x = eff_linear ? OP_A : (OP_A + y_shift);
        next_y = OP_B - x_shift;
        next_z = OP_C + z_step;
    end
    round_x = next_x + 20'sd8;
    round_y = next_y + 20'sd8;
    round_z = next_z + 20'sd8;
end





always @(posedge clk) begin
    if (!rst_n) begin
        state        <= IDLE;
        cordic_rdy   <= 1'b1;
        cordic_out   <= 1'b0;
        counter      <= 5'd0;
        OP_A         <= 20'd0;
        OP_B         <= 20'd0;
        OP_C         <= 20'd0;
        OUT_A        <= 16'd0;
        OUT_B        <= 16'd0;
        cordic_flags <= 4'b0000;
        saved_atan   <= 16'd0;
        lat_linear   <= 1'd0;
        lat_vector   <= 1'd0;
        lat_res1_sel <= 2'd0;
        lat_res2_sel <= 2'd0;
        lat_scale_k  <= 1'd0;

    end
    else begin
        cordic_out <= 1'b0;
        case (state)
            IDLE: begin
                //do nothing
                if (cordic_en == 1'b1) begin
                    lat_linear  <= cordic_linear;
                    lat_vector  <= cordic_vector;
                    lat_scale_k <= cordic_scale_k;
                    if (!cordic_linear) begin
                        if (!cordic_vector) begin
                            if ((in_z[15] ^ in_z[14]) == 1'b1) begin
                                OP_A <= -$signed({in_x, 4'b0000});
                                OP_B <= -$signed({in_y, 4'b0000});
                                OP_C <=  $signed({~in_z[15], in_z[14:0], 4'b0000});
                            end
                            else begin
                                OP_A <= $signed({in_x, 4'b0000});
                                OP_B <= $signed({in_y, 4'b0000});
                                OP_C <= $signed({in_z, 4'b0000});
                            end
                        end
                        else begin
                            if (in_x[15]) begin
                                OP_A <= -$signed({in_x, 4'b0000});
                                OP_B <= -$signed({in_y, 4'b0000});
                                OP_C <= 20'sh80000;
                            end
                            else begin
                                OP_A <= $signed({in_x, 4'b0000});
                                OP_B <= $signed({in_y, 4'b0000});
                                OP_C <= $signed({in_z, 4'b0000});
                            end
                        end
                    end
                    if (cordic_linear && !cordic_vector) begin
                        OP_A <= $signed({in_x, 4'b0000});
                        OP_B <= $signed({in_y, 4'b0000});
                        OP_C <= $signed({in_z, 4'b0000});
                    end
                    if (cordic_linear && cordic_vector) begin
                        if (in_x == 16'd0) begin
                            OUT_A <= 16'd0;
                            OUT_B <= 16'd0;
                            cordic_out <= 1'b1;
                            cordic_rdy <= 1'd1;
                            cordic_flags <= 4'b1001;
                        end
                        else if (in_x[15] == 1'b1) begin
                            OP_A <= -$signed({in_x, 4'b0000});
                            OP_B <= -$signed({in_y, 4'b0000});
                            OP_C <=  20'sd0;
                        end
                        else begin
                            OP_A <= $signed({in_x, 4'b0000});
                            OP_B <= $signed({in_y, 4'b0000});
                            OP_C <= $signed({in_z, 4'b0000});
                        end
                    end

                    if (!(cordic_linear && cordic_vector && (in_x == 16'd0))) begin
                        state <= EXECUTE;
                        lat_res1_sel <= cordic_res1_sel;
                        lat_res2_sel <= cordic_res2_sel;
                        counter <= 5'd0;
                        cordic_rdy <= 1'b0;
                    end
                end
            end

            EXECUTE: begin
                OP_A <= next_x;
                OP_B <= next_y;
                OP_C <= next_z;

                if (counter == 5'd15) begin
                    if (lat_scale_k) begin
                        saved_atan <= round_z[19:4];
                        OP_A <= next_x;
                        OP_B <= 20'sd0;
                        OP_C <= $signed({`CORDIC_K, 4'b0000});
                        counter <= 5'd16;
                    end
                    else begin
                        case (lat_res1_sel)
                            2'b00: OUT_A <= round_x[19:4];
                            2'b01: OUT_A <= round_y[19:4];
                            2'b10: OUT_A <= round_z[19:4];
                            2'b11: OUT_A <= 16'd0;
                        endcase
                        case (lat_res2_sel)
                            2'b00: OUT_B <= round_x[19:4];
                            2'b01: OUT_B <= round_y[19:4];
                            2'b10: OUT_B <= round_z[19:4];
                            2'b11: OUT_B <= 16'd0;
                        endcase
                        cordic_out <= 1'b1;
                        cordic_rdy <= 1'b1;
                        state      <= IDLE;

                        if (lat_linear) begin
                            if (lat_vector) begin
                                cordic_flags <= {2'b00, round_z[19], (round_z[19:4] == 16'd0)};
                            end else begin
                                cordic_flags <= {2'b00, round_y[19], (round_y[19:4] == 16'd0)};
                            end
                        end
                    end
                end
                else if (counter == 5'd31) begin
                    OUT_A <= round_y[19:4];
                    OUT_B <= saved_atan;
                    cordic_out <= 1'b1;
                    cordic_rdy <= 1'b1;
                    state <= IDLE;
                end
                else begin
                    counter <= counter + 5'd1;
                end
            end
        endcase
    end
end



endmodule

`default_nettype wire