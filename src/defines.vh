/*
 * Copyright (c) 2026 Johnny Chen
 * SPDX-License-Identifier: Apache-2.0
 */


`ifndef DEFINES_VH
`define DEFINES_VH

localparam WORD_WIDTH = 32;
localparam INSTRUCT_WIDTH = 32;
localparam ADDR_WIDTH = 8; //for sram

// 6 bits
localparam OPCODE_MSB = 31;
localparam OPCODE_LSB = 26;

//5 bits each
//destination
localparam RA_MSB = 25;
localparam RA_LSB = 21;

//target
localparam RB_MSB = 20;
localparam RB_LSB = 16;

//target
localparam RC_MSB = 15;
localparam RC_LSB = 11;

// 16 bit immediate
localparam IMM_MSB = 15;
localparam IMM_LSB = 0;

//26 bits for address
localparam ADDR_MSB = 25;
localparam ADDR_LSB = 0;

// Main Opcodes
//alu operatations
localparam OP_NOP = 6'h00;
localparam OP_HALT = 6'h01;

localparam OP_ADD = 6'h02;
localparam OP_SUB = 6'h03;
localparam OP_ADDI = 6'h04; // Ra = Rb + sext(imm16)
localparam OP_MUL = 6'h05; // possible multiplier if i have time


//bitwise operations
localparam OP_XOR = 6'h06;
localparam OP_AND = 6'h07;
localparam OP_AND_IMM = 6'h08;
localparam OP_OR = 6'h09;
localparam OP_NOT = 6'h0A;


//shifts
localparam OP_SHL = 6'h0B;
localparam OP_SHR = 6'h0C;
localparam OP_SRA = 6'h0D; //signed shift right, implement if i have time

// Immediate shifts
localparam OP_SHLI = 6'h0E; //Ra = Rb << imm16[4:0]
localparam OP_SHRI = 6'h0F; //Ra = Rb >> imm16[4:0]
localparam OP_SRAI = 6'h10; //Ra = $signed(Rb) >>> imm16[4:0]


//immediate loads
localparam OP_LI = 6'h11; //load lower 16
localparam OP_LUI = 6'h12; //load upper 16

//memory operations and stuff
localparam OP_LW = 6'h13; // Ra = mem[Rb + sextimm16]
localparam OP_SW = 6'h14; // mem[Rb + sextimm16] = Ra

localparam OP_OR_IMM = 6'h15; // Ra = Rb | {16'h0000, imm16}
localparam OP_XOR_IMM = 6'h16; //Ra = Rb ^ {16'h0000, imm16}

//Stack Operations
localparam OP_PUSH = 6'h17;
localparam OP_POP = 6'h18;


//branching conditonals
localparam OP_JMP = 6'h19;
localparam OP_JMP_PTR = 6'h1A; // pc = Rb
localparam OP_BEQ = 6'h1B; // if Rb == Rc branch, PC += imm16;
localparam OP_BNE = 6'h1C; // if Rb != Rc branch, PC += imm16;
localparam OP_BLT = 6'h1D; // if Rb < Rc branch, PC += imm16;
localparam OP_BGE = 6'h1E; // if Rb >= Rc branch, PC += imm16;

localparam OP_BLTU = 6'h1F; // if Rb < Rc branch, PC += imm16; unsigned version
localparam OP_BGEU = 6'h20; // if Rb >= Rc branch, PC += imm16; unsigned version


// subroutines we so back frfr 
localparam OP_CALL = 6'h21; //push pc + 1 to stack, pc == addr26
localparam OP_RET = 6'h22; // pop pc from stack


// Register operations
localparam OP_MOV = 6'h23;

localparam OP_CALL_PTR = 6'h24; // push pc + 1 to stack, pc = Rb

//IO
localparam OP_IN = 6'h25;
localparam OP_OUT = 6'h26; 

//Instruction saving set less instructions
localparam OP_SLT = 6'h27; //Ra = ($signed(Rb) < $signed(Rc))
localparam OP_SLTU = 6'h28; //Ra = (Rb < Rc)
localparam OP_SLTI = 6'h29; //Ra = Rb < $signed(imm16))
localparam OP_SLTIU = 6'h2A; //Ra = Rb < sext(imm16)

//divison things
localparam OP_DIV = 6'h2B; //Ra = $signed(Rb) / $signed(Rc)
localparam OP_DIVU = 6'h2C; //Ra = Rb / Rc
localparam OP_MOD = 6'h2D; //Ra = $signed(Rb) % $signed(Rc)
localparam OP_MODU = 6'h2E; //Ra = Rb % Rc

//stack pointer start
localparam SP_START = 32'h0100; //grows down starts 256 so when it decrements it actually starts at 255

//register stuff
localparam REG_SIZE = 32;
localparam REG_0 = 32'd0;

localparam REG_SP = 2;


//MMIO addresses
localparam [31:0] MMIO_BASE_ADDR = 32'h0000_1000;
localparam [31:0] MMIO_CYCLE_CNT = 32'h0000_1000;
localparam [31:0] MMIO_UART_DATA = 32'h0000_1010; //W: TX byte, R: RX byte
localparam [31:0] MMIO_UART_STATUS = 32'h0000_1014; //R: {rx_overrun, rx_valid, tx_busy}
localparam [31:0] MMIO_UART_BAUD = 32'h0000_1018; //R/W: baud_div[15:0]
`endif
