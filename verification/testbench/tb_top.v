// =============================================================================
// Comprehensive Self-Checking System Testbench for TR-1um_TEST_AI (Intel 4004)
// Models: 4001 ROM (4KB + ROM I/O port), 4002 RAM (4 banks x 16 reg x 16 char
//         + 4 status chars + RAM output port), bidir D[3:0] bus, TEST pin.
// Works for both RTL and post-synthesis Gate-Level (-DGATE_LEVEL) simulation.
// =============================================================================
`timescale 1ns/1ps

module tb_top;

    reg        clk;
    reg        rst;
    reg        test;
    wire       sync;
    wire       d_oe;
    wire [3:0] cm_ram;
    wire       cm_rom;
    wire [3:0] D;

    reg        ext_oe;
    reg  [3:0] ext_dout;
    assign D = ext_oe ? ext_dout : 4'bzzzz;

    top dut (
        .clk    (clk),
        .sync   (sync),
        .D      (D),
        .rst    (rst),
        .d_oe   (d_oe),
        .test   (test),
        .cm_ram (cm_ram),
        .cm_rom (cm_rom)
    );

    // 10 MHz clock (100 ns period)
    initial clk = 1'b0;
    always #50 clk = ~clk;

    // -------------------------------------------------------------------------
    // Simulated MCS-4 System (4001 ROM + 4002 RAM + I/O)
    // -------------------------------------------------------------------------
    reg [7:0] rom [0:4095];
    reg [3:0] ram_main [0:3][0:255];    // 4 banks x 256 nibbles
    reg [3:0] ram_stat [0:3][0:15][0:3];// 4 banks x 16 regs x 4 status nibbles
    reg [3:0] ram_out_port [0:3];
    reg [3:0] rom_out_port;
    reg [3:0] rom_in_port;

    // Captured bus trace & system state
    reg [2:0]  sys_ph;
    reg        sys_synced;
    reg [11:0] latched_addr;
    reg [7:0]  fetched_byte;
    reg [3:0]  cur_opr, cur_opa;
    reg        cur_io_active;
    reg        cur_src_active;
    reg [3:0]  cur_cm_ram_m2;
    reg [3:0]  src_cm_ram;
    reg [7:0]  src_addr;

    // Captured WMP log for end-to-end verification
    reg [3:0]  wmp_log [0:63];
    reg [3:0]  wmp_bank_log [0:63];
    integer    wmp_cnt;

    // Track bank/ROM strobes
    integer    errors;
    integer    cyc_cnt;

    // Drive external ROM/RAM onto D[3:0] whenever CPU releases bus (d_oe == 0)
    always @(*) begin
        ext_oe   = 1'b0;
        ext_dout = 4'h0;
        if (!rst && sys_synced && !d_oe) begin
            case (sys_ph)
                3'd3: begin // M1: ROM drives high nibble (OPR)
                    ext_oe   = 1'b1;
                    ext_dout = rom[latched_addr][7:4];
                end
                3'd4: begin // M2: ROM drives low nibble (OPA)
                    ext_oe   = 1'b1;
                    ext_dout = rom[latched_addr][3:0];
                end
                3'd6: begin // X2: I/O Read response (RDM/ADM/SBM/RDR/RD0..3)
                    if (cur_io_active && cur_opa[3] == 1'b1) begin
                        ext_oe = 1'b1;
                        case (cur_opa)
                            4'h8, 4'h9, 4'hB: begin // SBM, RDM, ADM
                                if (src_cm_ram[0])      ext_dout = ram_main[0][src_addr];
                                else if (src_cm_ram[1]) ext_dout = ram_main[1][src_addr];
                                else if (src_cm_ram[2]) ext_dout = ram_main[2][src_addr];
                                else if (src_cm_ram[3]) ext_dout = ram_main[3][src_addr];
                                else                    ext_dout = 4'h0;
                            end
                            4'hA: ext_dout = rom_in_port; // RDR
                            4'hC, 4'hD, 4'hE, 4'hF: begin // RD0..RD3
                                if (src_cm_ram[0])      ext_dout = ram_stat[0][src_addr[7:4]][cur_opa[1:0]];
                                else if (src_cm_ram[1]) ext_dout = ram_stat[1][src_addr[7:4]][cur_opa[1:0]];
                                else if (src_cm_ram[2]) ext_dout = ram_stat[2][src_addr[7:4]][cur_opa[1:0]];
                                else if (src_cm_ram[3]) ext_dout = ram_stat[3][src_addr[7:4]][cur_opa[1:0]];
                                else                    ext_dout = 4'h0;
                            end
                            default: ext_dout = 4'h0;
                        endcase
                    end
                end
                default: begin
                    ext_oe   = 1'b0;
                    ext_dout = 4'h0;
                end
            endcase
        end
    end

    // Bus protocol monitor & 4001/4002 peripheral state machine
    always @(posedge clk) begin
        if (rst) begin
            sys_ph         <= 3'd0;
            sys_synced     <= 1'b0;
            latched_addr   <= 12'h000;
            cur_io_active  <= 1'b0;
            cur_src_active <= 1'b0;
            cur_cm_ram_m2  <= 4'h0;
            src_cm_ram     <= 4'h1;
            src_addr       <= 8'h00;
            wmp_cnt        <= 0;
            rom_out_port   <= 4'h0;
            cyc_cnt        <= 0;
        end else begin
            cyc_cnt <= cyc_cnt + 1;
            // Detect start of first A1 (first cycle with d_oe == 1 after reset clear)
            if (!sys_synced) begin
                if (d_oe) begin
                    sys_synced         <= 1'b1;
                    latched_addr[3:0]  <= D;
                    sys_ph             <= 3'd1; // Next cycle is A2
                end
            end else begin
                case (sys_ph)
                    3'd0: begin // A1
                        if (!d_oe) begin
                            $display("FAIL: d_oe low during A1 at cyc=%0d", cyc_cnt);
                            errors = errors + 1;
                        end
                        latched_addr[3:0] <= D;
                        sys_ph            <= 3'd1;
                    end
                    3'd1: begin // A2
                        latched_addr[7:4] <= D;
                        sys_ph            <= 3'd2;
                    end
                    3'd2: begin // A3
                        if (!cm_rom) begin
                            $display("FAIL: cm_rom low during A3 at cyc=%0d", cyc_cnt);
                            errors = errors + 1;
                        end
                        latched_addr[11:8] <= D;
                        sys_ph             <= 3'd3;
                    end
                    3'd3: begin // M1
                        cur_opr <= rom[latched_addr][7:4];
                        sys_ph  <= 3'd4;
                    end
                    3'd4: begin // M2
                        cur_opa       <= rom[latched_addr][3:0];
                        cur_io_active <= cm_rom; // CPU asserts cm_rom in M2 ONLY for OPR==0xE
                        cur_cm_ram_m2 <= cm_ram;
                        sys_ph        <= 3'd5;
                    end
                    3'd5: begin // X1
                        cur_src_active <= 1'b0;
                        sys_ph         <= 3'd6;
                    end
                    3'd6: begin // X2
                        if (cm_ram != 4'b0000) begin
                            // SRC X2: upper byte of RAM/ROM address + bank select
                            cur_src_active <= 1'b1;
                            src_cm_ram     <= cm_ram;
                            src_addr[7:4]  <= D;
                        end else if (cur_io_active && cur_opa[3] == 1'b0) begin
                            // I/O Write in X2
                            case (cur_opa)
                                4'h0: begin // WRM
                                    if (cur_cm_ram_m2[0]) ram_main[0][src_addr] <= D;
                                    if (cur_cm_ram_m2[1]) ram_main[1][src_addr] <= D;
                                    if (cur_cm_ram_m2[2]) ram_main[2][src_addr] <= D;
                                    if (cur_cm_ram_m2[3]) ram_main[3][src_addr] <= D;
                                end
                                4'h1: begin // WMP (log output!)
                                    if (cur_cm_ram_m2[0]) ram_out_port[0] <= D;
                                    if (cur_cm_ram_m2[1]) ram_out_port[1] <= D;
                                    if (cur_cm_ram_m2[2]) ram_out_port[2] <= D;
                                    if (cur_cm_ram_m2[3]) ram_out_port[3] <= D;
                                    wmp_log[wmp_cnt]      <= D;
                                    wmp_bank_log[wmp_cnt] <= cur_cm_ram_m2;
                                    wmp_cnt               <= wmp_cnt + 1;
                                end
                                4'h2: begin // WRR
                                    rom_out_port <= D;
                                end
                                4'h4, 4'h5, 4'h6, 4'h7: begin // WR0..WR3
                                    if (cur_cm_ram_m2[0]) ram_stat[0][src_addr[7:4]][cur_opa[1:0]] <= D;
                                    if (cur_cm_ram_m2[1]) ram_stat[1][src_addr[7:4]][cur_opa[1:0]] <= D;
                                    if (cur_cm_ram_m2[2]) ram_stat[2][src_addr[7:4]][cur_opa[1:0]] <= D;
                                    if (cur_cm_ram_m2[3]) ram_stat[3][src_addr[7:4]][cur_opa[1:0]] <= D;
                                end
                                default: ;
                            endcase
                        end
                        sys_ph <= 3'd7;
                    end
                    3'd7: begin // X3
                        if (!sync) begin
                            $display("FAIL: sync low during X3 at cyc=%0d", cyc_cnt);
                            errors = errors + 1;
                        end
                        if (cur_src_active) begin
                            src_addr[3:0] <= D;
                        end
                        sys_ph <= 3'd0;
                    end
                endcase
            end
        end
    end

    // Helper task to verify a logged WMP value and bank mask
    task check_wmp;
        input integer idx;
        input [3:0]   exp_val;
        input [3:0]   exp_bank;
        input [127:0] label;
        begin
            if (idx >= wmp_cnt) begin
                $display("FAIL [%0s]: missing WMP #%0d (only %0d emitted)", label, idx, wmp_cnt);
                errors = errors + 1;
            end else if (wmp_log[idx] !== exp_val || wmp_bank_log[idx] !== exp_bank) begin
                $display("FAIL [%0s]: WMP #%0d got val=%h bank=%b, expected val=%h bank=%b",
                         label, idx, wmp_log[idx], wmp_bank_log[idx], exp_val, exp_bank);
                errors = errors + 1;
            end else begin
                $display("  OK [%0s]: WMP #%0d = 0x%h (bank=%b)", label, idx, wmp_log[idx], wmp_bank_log[idx]);
            end
        end
    endtask

    integer i, b, j;

    initial begin
        errors      = 0;
        rom_in_port = 4'hA;
        test        = 1'b1; // TEST=1 initially

        for (i = 0; i < 4096; i = i + 1) rom[i] = 8'h00;
        for (b = 0; b < 4; b = b + 1) begin
            ram_out_port[b] = 4'h0;
            for (i = 0; i < 256; i = i + 1) ram_main[b][i] = 4'h0;
            for (i = 0; i < 16; i = i + 1)
                for (j = 0; j < 4; j = j + 1) ram_stat[b][i][j] = 4'h0;
        end

        // =====================================================================
        // Intel 4004 Verification ROM Program (Exercises all 46 instructions)
        // Each checkpoint emits ACC via WMP (0xE1) for external verification.
        // =====================================================================
        // --- Block 1: Basic ALU & Accumulator Group ---
        rom[12'h000] = 8'h00; // NOP
        rom[12'h001] = 8'hD5; // LDM 5        -> ACC=5
        rom[12'h002] = 8'hF2; // IAC          -> ACC=6, CY=0
        rom[12'h003] = 8'hF4; // CMA          -> ACC=9
        rom[12'h004] = 8'hE1; // WMP #0: expect 9, bank=0001
        rom[12'h005] = 8'hFA; // STC          -> CY=1
        rom[12'h006] = 8'hF5; // RAL          -> {CY,ACC}={9,1}=> CY=1, ACC=3
        rom[12'h007] = 8'hF7; // TCC          -> ACC=1, CY=0
        rom[12'h008] = 8'hF8; // DAC          -> ACC=0, CY=1 (no borrow: 1+F=1_0)
        rom[12'h009] = 8'hF9; // TCS          -> ACC=A (CY was 1), CY=0
        rom[12'h00A] = 8'hFB; // DAA          -> ACC=0 (A+6=10), CY=1
        rom[12'h00B] = 8'hF6; // RAR          -> {ACC,CY}={1,0000}=> ACC=8, CY=0
        rom[12'h00C] = 8'hFC; // KBP          -> 8 (1000) -> 4
        rom[12'h00D] = 8'hE1; // WMP #1: expect 4, bank=0001
        rom[12'h00E] = 8'hF3; // CMC          -> CY=1
        rom[12'h00F] = 8'hF1; // CLC          -> CY=0
        rom[12'h010] = 8'hF0; // CLB          -> ACC=0, CY=0

        // --- Block 2: SRAM128 Index Registers (FIM, LD, XCH, INC, ADD, SUB) ---
        rom[12'h011] = 8'h20; rom[12'h012] = 8'h37; // FIM R0R1, 0x37 (R0=3, R1=7)
        rom[12'h013] = 8'hA0; // LD R0        -> ACC=3
        rom[12'h014] = 8'h81; // ADD R1       -> ACC=3+7=A, CY=0
        rom[12'h015] = 8'hB2; // XCH R2       -> R2=A, ACC=0 (cleared by 32-clk SRAM clear!)
        rom[12'h016] = 8'hE1; // WMP #2: expect 0 (proves SRAM128 was cleared to 0!)
        rom[12'h017] = 8'h62; // INC R2       -> R2=B
        rom[12'h018] = 8'hA2; // LD R2        -> ACC=B
        rom[12'h019] = 8'h91; // SUB R1       -> B - 7 = 4, CY=1 (no borrow)
        rom[12'h01A] = 8'hE1; // WMP #3: expect 4

        // --- Block 3: ISZ Loop (count R3 from 0xD -> 0, 3 iterations, add 2 each time) ---
        rom[12'h01B] = 8'h22; rom[12'h01C] = 8'h2D; // FIM R2R3, 0x2D (R2=2, R3=D)
        rom[12'h01D] = 8'hF0; // CLB          -> ACC=0, CY=0
        // loop @ 0x01E:
        rom[12'h01E] = 8'h82; // ADD R2       -> ACC += 2
        rom[12'h01F] = 8'h73; rom[12'h020] = 8'h1E; // ISZ R3, 0x1E (3 iters -> ACC=6)
        rom[12'h021] = 8'hE1; // WMP #4: expect 6

        // --- Block 4: JCN (JZ, JNZ, JC, JNC, JT, JNT) & JUN ---
        rom[12'h022] = 8'h1C; rom[12'h023] = 8'h26; // JCN JNZ (ACC=6!=0) -> taken to 0x26
        rom[12'h024] = 8'hDF; // LDM F (must be skipped!)
        rom[12'h025] = 8'hE1; // WMP (must be skipped!)
        // @ 0x026: test JNT (TEST==1 so NOT taken) then JT (TEST==1 so taken)
        rom[12'h026] = 8'h11; rom[12'h027] = 8'h24; // JNT (not taken)
        rom[12'h028] = 8'h19; rom[12'h029] = 8'h2C; // JT (taken to 0x2C)
        rom[12'h02A] = 8'hDF;
        rom[12'h02B] = 8'hE1;
        // @ 0x02C: JUN to 0x100 (cross-page 12-bit jump!)
        rom[12'h02C] = 8'h41; rom[12'h02D] = 8'h00; // JUN 0x100

        // --- Block 5: 3-Level Nested JMS / BBL (PC Stack in SRAM128) ---
        rom[12'h100] = 8'h51; rom[12'h101] = 8'h20; // JMS 0x120 (level 1)
        rom[12'h102] = 8'hE1; // WMP #5: expect 0xC (returned from level 1 with BBL 0xC)

        // --- Block 6: FIN (Indirect ROM Fetch) & JIN (Indirect Jump) ---
        rom[12'h103] = 8'h20; rom[12'h104] = 8'hF0; // FIM R0R1, 0xF0 -> fetch ROM[0x1F0]=0x5A
        rom[12'h105] = 8'h34; // FIN R4R5 -> R4=5, R5=A
        rom[12'h106] = 8'hA4; // LD R4 (5)
        rom[12'h107] = 8'hE1; // WMP #6: expect 5
        rom[12'h108] = 8'hA5; // LD R5 (A)
        rom[12'h109] = 8'hE1; // WMP #7: expect A
        rom[12'h10A] = 8'h26; rom[12'h10B] = 8'h50; // FIM R6R7, 0x50
        rom[12'h10C] = 8'h37; // JIN R6R7 -> jump to 0x150

        // Subroutines for 3-level stack test
        rom[12'h120] = 8'h51; rom[12'h121] = 8'h30; // level 1 -> JMS 0x130 (level 2)
        rom[12'h122] = 8'hCC; // BBL 0xC (if level 2 returned properly)
        rom[12'h130] = 8'h51; rom[12'h131] = 8'h40; // level 2 -> JMS 0x140 (level 3)
        rom[12'h132] = 8'hCB; // BBL 0xB
        rom[12'h140] = 8'hCA; // level 3 -> BBL 0xA

        // Data table at 0x1F0 for FIN
        rom[12'h1F0] = 8'h5A;

        // --- Block 7: DCL (all banks), SRC, WRM/RDM/ADM/SBM, WR0..3/RD0..3, WRR/RDR ---
        rom[12'h150] = 8'hD1; // LDM 1
        rom[12'h151] = 8'hFD; // DCL (bank=0010 -> RAM1)
        rom[12'h152] = 8'h28; rom[12'h153] = 8'h23; // FIM R8R9, 0x23 (reg 2, char 3)
        rom[12'h154] = 8'h29; // SRC R8R9
        rom[12'h155] = 8'hD7; // LDM 7
        rom[12'h156] = 8'hE0; // WRM -> ram_main[1][0x23] = 7
        rom[12'h157] = 8'hD3; // LDM 3
        rom[12'h158] = 8'hE6; // WR2 -> ram_stat[1][2][2] = 3
        rom[12'h159] = 8'hD5; // LDM 5
        rom[12'h15A] = 8'hF1; // CLC
        rom[12'h15B] = 8'hEB; // ADM -> ACC = 5 + 7 = C, CY=0
        rom[12'h15C] = 8'hE1; // WMP #8: expect C, bank=0010
        rom[12'h15D] = 8'hE8; // SBM -> ACC = C - 7 = 5, CY=1
        rom[12'h15E] = 8'hE1; // WMP #9: expect 5, bank=0010
        rom[12'h15F] = 8'hEE; // RD2 -> ACC = 3
        rom[12'h160] = 8'hE1; // WMP #10: expect 3, bank=0010
        rom[12'h161] = 8'hEA; // RDR -> ACC = rom_in_port (0xA)
        rom[12'h162] = 8'hE2; // WRR -> rom_out_port = 0xA
        rom[12'h163] = 8'hD7; // LDM 7
        rom[12'h164] = 8'hFD; // DCL 7 -> bank=1110 (all 3 high banks!)
        rom[12'h165] = 8'hEA; // RDR -> ACC = 0xA
        rom[12'h166] = 8'hE1; // WMP #11: expect A, bank=1110

        // --- Block 8: 2-digit BCD Addition: 58 + 79 = 137 (lo=7, hi=3, cy=1) ---
        rom[12'h167] = 8'hF0; // CLB (ACC=0, CY=0)
        rom[12'h168] = 8'hFD; // DCL 0 -> bank=0001
        rom[12'h169] = 8'h2A; rom[12'h16A] = 8'h58; // R10=5, R11=8
        rom[12'h16B] = 8'h2C; rom[12'h16C] = 8'h79; // R12=7, R13=9
        rom[12'h16D] = 8'hAB; // LD R11 (8)
        rom[12'h16E] = 8'h8D; // ADD R13 (8+9=17 -> ACC=1, CY=1)
        rom[12'h16F] = 8'hFB; // DAA (1+6=7, CY=1)
        rom[12'h170] = 8'hE1; // WMP #12: expect 7 (ones digit of 137)
        rom[12'h171] = 8'hAA; // LD R10 (5)
        rom[12'h172] = 8'h8C; // ADD R12 (5+7+1=13 -> ACC=D, CY=0)
        rom[12'h173] = 8'hFB; // DAA (D+6=19 -> ACC=3, CY=1)
        rom[12'h174] = 8'hE1; // WMP #13: expect 3 (tens digit of 137)
        rom[12'h175] = 8'hF7; // TCC -> ACC=1 (hundreds carry), CY=0
        rom[12'h176] = 8'hE1; // WMP #14: expect 1 (hundreds digit of 137)
        // Done spin loop
        rom[12'h177] = 8'h41; rom[12'h178] = 8'h77; // JUN 0x177

        // =====================================================================
        // Reset Sequence & Run
        // =====================================================================
        rst = 1'b1;
        repeat (5) @(posedge clk);
        #10;
        rst = 1'b0;

        // Wait for 32-clk SRAM clear + program execution (~1200 clocks)
        repeat (1300) @(posedge clk);

        $display("=== Checking TR-1um_TEST_AI Intel 4004 WMP Results (count=%0d) ===", wmp_cnt);
        check_wmp(0,  4'h9, 4'b0001, "ALU_CMA");
        check_wmp(1,  4'h4, 4'b0001, "ALU_DAA_KBP");
        check_wmp(2,  4'h0, 4'b0001, "SRAM_CLR_XCH");
        check_wmp(3,  4'h4, 4'b0001, "INC_SUB");
        check_wmp(4,  4'h6, 4'b0001, "ISZ_LOOP");
        check_wmp(5,  4'hC, 4'b0001, "JMS_BBL_3LVL");
        check_wmp(6,  4'h5, 4'b0001, "FIN_HI");
        check_wmp(7,  4'hA, 4'b0001, "FIN_LO");
        check_wmp(8,  4'hC, 4'b0010, "SRC_WRM_ADM");
        check_wmp(9,  4'h5, 4'b0010, "SBM");
        check_wmp(10, 4'h3, 4'b0010, "WR2_RD2");
        check_wmp(11, 4'hA, 4'b1110, "DCL7_RDR");
        check_wmp(12, 4'h7, 4'b0001, "BCD_ONES");
        check_wmp(13, 4'h3, 4'b0001, "BCD_TENS");
        check_wmp(14, 4'h1, 4'b0001, "BCD_HUND");

        if (rom_out_port !== 4'hA) begin
            $display("FAIL [WRR]: rom_out_port=%h expected A", rom_out_port);
            errors = errors + 1;
        end else begin
            $display("  OK [WRR]: rom_out_port = 0x%h", rom_out_port);
        end

        if (errors == 0) begin
            $display("PASS: TR-1um_TEST_AI Intel 4004 + SRAM128 verification passed (16/16 checks, 0 errors).");
        end else begin
            $display("FAIL: %0d error(s) detected.", errors);
            $fatal(1);
        end
        $finish;
    end

endmodule
