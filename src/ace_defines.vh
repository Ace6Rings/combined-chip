`ifndef defines_vh
`define defines_vh

//OPCODES

// [31:30] OPCODE, [29:26] SUB_OPCODE, [25:22] RD, [21:18] RS1, [17:14] RS2, [13:0] IMMEDIATES
//also [1:0] is the accelerator id 

// opcodes
`define OP_CTRL      2'b00
`define OP_ALU       2'b01
`define OP_ALUI      2'b10
`define OP_ACCEL     2'b11

// 4-bit sub-opcodes

//DATA
`define DATA_NOP    4'h0
`define DATA_LDI    4'h1
`define DATA_LOAD   4'h2
`define DATA_STORE  4'h3
`define DATA_BRANCH 4'h4
`define DATA_JAL    4'h5
`define DATA_JALR   4'h6
`define DATA_HALT   4'h7
`define DATA_OUT    4'h8
`define DATA_MOV    4'h9

// ALU 
`define ALU_ADD 4'h0
`define ALU_ADC 4'h1
`define ALU_SUB 4'h2
`define ALU_CMP 4'h3
`define ALU_AND 4'h4
`define ALU_OR  4'h5
`define ALU_XOR 4'h6
`define ALU_NOT 4'h7
`define ALU_SHL 4'h8
`define ALU_SHR 4'h9
`define ALU_ASR 4'hA

//ACCEL
`define CORDIC_ACCEL  2'b00
//2 bits reserved for id, but rn theres only one accelerator. [1:0]

//CORDIC
//circles n shi
`define CORDIC_SINCOS  4'h0
`define CORDIC_ATAN    4'h1
`define CORDIC_MAG     4'h2
`define CORDIC_ROT     4'h3

//multiply and divide
`define CORDIC_MUL  4'h4
`define CORDIC_DIV  4'h5

//welcome to K
`define CORDIC_K 16'h26DD


// Flags
`define FLAG_Z 2'b00
`define FLAG_N 2'b01
`define FLAG_C 2'b10
`define FLAG_V 2'b11

// Branch condition codes

// EQUALITY
`define COND_EQ 4'h0 //equal or zero
`define COND_NE 4'h1 //not equal or not zero

// UNSIGNED COMP
`define COND_CS 4'h2 // A >= B
`define COND_CC 4'h3 // A < B
`define COND_HI 4'h8 // A > B
`define COND_LS 4'h9 // A <= B

// SINGLE FLAG CHECKS
`define COND_MI 4'h4 //negative
`define COND_PL 4'h5 //positive
`define COND_VS 4'h6 //overflow
`define COND_VC 4'h7 //no overflow

// SIGNED COMP
`define COND_LT 4'hA // A <  B
`define COND_GE 4'hB // A >= B
`define COND_GT 4'hC // A >  B
`define COND_LE 4'hD // A <= B
`define COND_AL 4'hE //ALWAYS

// SRAM request types
`define SRAM_READ_32  2'b00
`define SRAM_WRITE_32 2'b01
`define SRAM_READ_16  2'b10
`define SRAM_WRITE_16 2'b11

//unused ig
`endif