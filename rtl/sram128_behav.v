// =============================================================================
// Behavioral Verilog model for custom/SRAM128 (32 word x 4 bit 6T SRAM macro)
// Matches custom/SRAM128/SRAM128.lib:
//   - Access starts on posedge CE (WR=0: Read, WR=1: Write)
//   - Precharge on negedge CE
//   - On Write, DO retains previous Read value
//   - Pin names match custom/SRAM128/SRAM128.lef & SRAM128.spice
// =============================================================================
`timescale 1ns/1ps

module SRAM128 (
    input  wire       CE,
    input  wire       WR,
    input  wire       A0,
    input  wire       A1,
    input  wire       A2,
    input  wire       A3,
    input  wire       A4,
    input  wire [3:0] DIN,
    output reg  [3:0] DO
);
    reg [3:0] mem [0:31];
    wire [4:0] addr = {A4, A3, A2, A1, A0};

    integer i;
    initial begin
        DO = 4'h0;
        for (i = 0; i < 32; i = i + 1)
            mem[i] = 4'h0;
    end

    always @(posedge CE) begin
        if (WR) begin
            mem[addr] <= DIN;
        end else begin
            DO <= mem[addr];
        end
    end
endmodule

`ifndef GATE_LEVEL
module tr1um_os_sc_11t__BUFTH (
    input  wire A,
    output wire Y
);
    assign Y = A;
endmodule
`endif
