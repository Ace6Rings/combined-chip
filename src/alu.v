`default_nettype none

`include "ace_defines.vh"

module ALU (
    input wire [3:0]      alu_op, //this will come from the control unit
    input wire [15:0]       val1,
    input wire [15:0]       val2,
    input wire [3:0]  curr_flags,

    output reg [15:0]     result,
    output reg [3:0]   next_flags
);


always @(*) begin
    result = 16'd0;
    next_flags = 4'b0000;

    case (alu_op)
        `ALU_ADD: begin
            {next_flags[`FLAG_C], result} = {1'b0, val1} + {1'b0, val2};
            next_flags[`FLAG_V] = (val1[15] == val2[15]) && (val1[15] != result[15]);
        end

        `ALU_ADC: begin
            {next_flags[`FLAG_C], result} = {1'b0, val1} + {1'b0, val2} + curr_flags[`FLAG_C];
            next_flags[`FLAG_V] = (val1[15] == val2[15]) && (val1[15] != result[15]);
        end

        `ALU_SUB, `ALU_CMP: begin
            {next_flags[`FLAG_C], result} = {1'b0, val1} + {1'b0, ~val2} + 17'd1;
            next_flags [`FLAG_V] = (val1[15] != val2[15]) && (val1[15] != result[15]);
        end

        `ALU_AND: begin
            result = val1 & val2;
        end

        `ALU_OR: begin
            result = val1 | val2;
        end

        `ALU_XOR: begin
            result = val1 ^ val2;
        end

        `ALU_NOT: begin
            result = ~val1; 
        end

        `ALU_SHL: begin
            result = val1 << val2;
        end

        `ALU_SHR: begin
            result = val1 >> val2;
        end

        `ALU_ASR: begin
            result = $signed(val1) >>> val2;
        end
        default: result = 16'd67;
    endcase
    next_flags[`FLAG_Z] = (result == 16'd0);
    next_flags[`FLAG_N] = result[15];

end


endmodule

`default_nettype wire