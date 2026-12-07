// =============================================================================
// TR-1um_TEST_AI: Single-Clock Intel 4004-Compatible 4-bit Microprocessor
// Target PDK  : OpenSUSI TR-1um (1.0 um 2-Metal 5.0 V CMOS, OSS_FRAME_GIO)
// Hard Macro  : custom/SRAM128 (32 x 4-bit 6T SRAM: R0..R15 + 4-level PC stack)
// =============================================================================
// Area- & Timing-Optimized 4-bit Internal Datapath Architecture:
//   - Single-phase clock (clk), 8-phase instruction cycle (A1..A3, M1..M2, X1..X3)
//   - Mandatory tr1um_os_sc_11t__BUFTH on ALL 7 external inputs (clk, rst, test, d_in[3:0])
//   - Active-high rst (2-stage async-assert/sync-deassert + 32-clk SRAM128 clear)
//   - Complete 46-instruction Intel 4004 ISA
//   - Single shared 4-bit ALU adder handles:
//       * Nibble-serial PC+1 across A1 -> A2 -> A3 (and 32-clk clear counter!)
//       * ADD, SUB, ADM, SBM, INC, ISZ
//       * CLB, IAC, DAC, DAA, CMA, TCC, TCS
//   - SRAM128.CE = (~clk_buf) & sram_en -> glitch-free rising edge on negedge clk,
//     falling edge on posedge clk BEFORE CTS-buffered FFs update.
//   - Zero ALU logic after SRAM128.DO -> high Fmax.
// =============================================================================

`ifdef SYNTHESIS
(* blackbox *)
module SRAM128 (
    input  wire       CE,
    input  wire       WR,
    input  wire       A0,
    input  wire       A1,
    input  wire       A2,
    input  wire       A3,
    input  wire       A4,
    input  wire [3:0] DIN,
    output wire [3:0] DO
);
endmodule
`endif

module c4004_core (
    input  wire       clk,
    input  wire       rst,
    input  wire       test,
    input  wire [3:0] d_in,
    output wire [3:0] d_out,
    output wire       d_oe,
    output wire       d_hiz,
    output wire       sync,
    output wire       cm_rom,
    output wire [3:0] cm_ram
);

    localparam [2:0] PH_A1 = 3'd0;
    localparam [2:0] PH_A2 = 3'd1;
    localparam [2:0] PH_A3 = 3'd2;
    localparam [2:0] PH_M1 = 3'd3;
    localparam [2:0] PH_M2 = 3'd4;
    localparam [2:0] PH_X1 = 3'd5;
    localparam [2:0] PH_X2 = 3'd6;
    localparam [2:0] PH_X3 = 3'd7;

    // -------------------------------------------------------------------------
    // 0. Mandatory BUFTH Schmitt-Trigger Input Buffers on ALL 7 External Inputs
    // -------------------------------------------------------------------------
    wire       clk_buf;
    wire       rst_buf;
    wire       test_buf;
    wire [3:0] d_in_buf;

    (* keep *) tr1um_os_sc_11t__BUFTH u_bufth_clk  (.A(clk),     .Y(clk_buf));
    (* keep *) tr1um_os_sc_11t__BUFTH u_bufth_rst  (.A(rst),     .Y(rst_buf));
    (* keep *) tr1um_os_sc_11t__BUFTH u_bufth_test (.A(test),    .Y(test_buf));
    (* keep *) tr1um_os_sc_11t__BUFTH u_bufth_din0 (.A(d_in[0]), .Y(d_in_buf[0]));
    (* keep *) tr1um_os_sc_11t__BUFTH u_bufth_din1 (.A(d_in[1]), .Y(d_in_buf[1]));
    (* keep *) tr1um_os_sc_11t__BUFTH u_bufth_din2 (.A(d_in[2]), .Y(d_in_buf[2]));
    (* keep *) tr1um_os_sc_11t__BUFTH u_bufth_din3 (.A(d_in[3]), .Y(d_in_buf[3]));

    // -------------------------------------------------------------------------
    // 1. Reset Synchronizer (async assert on rst_buf=1, 2-stage sync deassert)
    // -------------------------------------------------------------------------
    wire rst_n_async = ~rst_buf;
    reg  rst_sync1_n;
    reg  rst_sync2_n;

    always @(posedge clk_buf or negedge rst_n_async) begin
        if (!rst_n_async) begin
            rst_sync1_n <= 1'b0;
            rst_sync2_n <= 1'b0;
        end else begin
            rst_sync1_n <= rst_n_async;
            rst_sync2_n <= rst_sync1_n;
        end
    end
    wire rst_n = rst_sync2_n;

    // -------------------------------------------------------------------------
    // 2. Architectural & Control Flip-Flops (Compact 60-FF Core)
    // -------------------------------------------------------------------------
    reg        clr_done;     // 0 during 32-clk SRAM128 zero-clear, 1 in run mode
    reg [2:0]  phase;        // A1..X3
    reg [11:0] pc;           // Active 12-bit PC (pc[4:0] reused as 32-clk clear counter)
    reg        pc_cy;        // Carry between A1->A2->A3 nibble-serial PC increment
    reg [1:0]  sp;           // 2-bit Stack Pointer (4-entry stack in SRAM128)
    reg [3:0]  acc;          // 4-bit Accumulator
    reg        cy;           // Carry flag
    reg [2:0]  dcl;          // 3-bit DCL register
    reg [3:0]  opr;          // Instruction high nibble (retained through Cycle 2)
    reg [3:0]  opa;          // Instruction low nibble (retained through Cycle 2)
    reg [3:0]  tmp_hi;       // Temp high nibble (FIN / 2nd-byte high)
    reg [3:0]  tmp_lo;       // Temp low nibble (SRAM read / 2nd-byte low / I/O read)
    reg        two_word;     // 2nd cycle of JCN/FIM/JUN/JMS/ISZ
    reg        fin_cyc;      // 2nd cycle of FIN
    reg        isz_nz;       // Saved (R[opa]+1 != 0) flag for ISZ
    reg        test_sync;    // Synchronized TEST input

    // Direct-output FFs (matching design-spec.md naming)
    reg [3:0]  u_ff_dout;
    reg        u_ff_doe;
    reg        u_ff_sync;
    reg        u_ff_cmrom;
    reg [3:0]  u_ff_cmram;

    assign d_out  = u_ff_dout;
    assign d_oe   = u_ff_doe;
    assign d_hiz  = ~u_ff_doe;
    assign sync   = u_ff_sync;
    assign cm_rom = u_ff_cmrom;
    assign cm_ram = u_ff_cmram;

    // -------------------------------------------------------------------------
    // 3. Compact Decoders (Purely from Internal FFs)
    // -------------------------------------------------------------------------
    wire [3:0] dcl_mask = {dcl[2], dcl[1], dcl[0], (dcl == 3'b000)};

    wire ph_a1 = (phase == PH_A1);
    wire ph_a2 = (phase == PH_A2);
    wire ph_a3 = (phase == PH_A3);
    wire ph_m1 = (phase == PH_M1);
    wire ph_m2 = (phase == PH_M2);
    wire ph_x1 = (phase == PH_X1);
    wire ph_x2 = (phase == PH_X2);
    wire ph_x3 = (phase == PH_X3);

    wire norm_exec = clr_done && !two_word && !fin_cyc;
    wire is_2nd    = two_word || fin_cyc;

    wire is_fim    = norm_exec && (opr == 4'h2) && !opa[0];
    wire is_src    = norm_exec && (opr == 4'h2) &&  opa[0];
    wire is_fin    = norm_exec && (opr == 4'h3) && !opa[0];
    wire is_jin    = norm_exec && (opr == 4'h3) &&  opa[0];
    wire is_inc    = norm_exec && (opr == 4'h6);
    wire is_isz    = norm_exec && (opr == 4'h7);
    wire is_add    = norm_exec && (opr == 4'h8);
    wire is_sub    = norm_exec && (opr == 4'h9);
    wire is_ld     = norm_exec && (opr == 4'hA);
    wire is_xch    = norm_exec && (opr == 4'hB);
    wire is_bbl    = norm_exec && (opr == 4'hC);
    wire is_ldm    = norm_exec && (opr == 4'hD);
    wire is_io     = norm_exec && (opr == 4'hE);
    wire is_accgrp = norm_exec && (opr == 4'hF);

    wire is_io_wr  = is_io && !opa[3];
    wire is_io_rd  = is_io &&  opa[3];
    wire is_sbm    = is_io && (opa == 4'h8);
    wire is_adm    = is_io && (opa == 4'hB);

    wire is_2w_jcn = clr_done && two_word && (opr == 4'h1);
    wire is_2w_fim = clr_done && two_word && (opr == 4'h2);
    wire is_2w_jun = clr_done && two_word && (opr == 4'h4);
    wire is_2w_jms = clr_done && two_word && (opr == 4'h5);
    wire is_2w_isz = clr_done && two_word && (opr == 4'h7);

    wire [1:0] sp_dec = sp - 2'd1;
    wire [1:0] sp_inc = sp + 2'd1;

    wire jcn_raw   = (opa[2] && (acc == 4'h0)) | (opa[1] && cy) | (opa[0] && (~test_sync));
    wire jcn_taken = opa[3] ? (~jcn_raw) : jcn_raw;

    wire daa_adj   = (acc > 4'd9) || cy;

    // -------------------------------------------------------------------------
    // 4. Unified Shared 4-bit Adder (PC Nibble Increment + ALL Arithmetic Ops!)
    // -------------------------------------------------------------------------
    reg  [3:0] add_a;
    reg  [3:0] add_b;
    reg        add_cin;
    wire [4:0] add_sum = {1'b0, add_a} + {1'b0, add_b} + {4'b0, add_cin};

    always @(*) begin
        add_a   = acc;
        add_b   = 4'h0;
        add_cin = 1'b0;

        if (!clr_done) begin
            // 32-clk SRAM clear counter: increment pc[3:0] (+ carry toggles pc[4])
            add_a   = pc[3:0];
            add_b   = 4'h0;
            add_cin = 1'b1;
        end else if (ph_a1) begin
            // Nibble 0 PC increment: pc[3:0] + 1
            add_a   = pc[3:0];
            add_b   = 4'h0;
            add_cin = 1'b1;
        end else if (ph_a2) begin
            // Nibble 1 PC increment: pc[7:4] + pc_cy
            add_a   = pc[7:4];
            add_b   = 4'h0;
            add_cin = pc_cy;
        end else if (ph_a3) begin
            // Nibble 2 PC increment: pc[11:8] + pc_cy
            add_a   = pc[11:8];
            add_b   = 4'h0;
            add_cin = pc_cy;
        end else if (ph_x1 && is_accgrp) begin
            case (opa)
                4'h0: begin add_a = 4'h0; add_b = 4'h0; add_cin = 1'b0; end // CLB: 0
                4'h2: begin add_a = acc;  add_b = 4'h0; add_cin = 1'b1; end // IAC: acc+1
                4'h4: begin add_a = ~acc; add_b = 4'h0; add_cin = 1'b0; end // CMA: ~acc
                4'h7: begin add_a = 4'h0; add_b = 4'h0; add_cin = cy;   end // TCC: cy
                4'h8: begin add_a = acc;  add_b = 4'hF; add_cin = 1'b0; end // DAC: acc-1
                4'h9: begin add_a = 4'h9; add_b = 4'h0; add_cin = cy;   end // TCS: 9+cy
                4'hB: begin add_a = acc;  add_b = daa_adj ? 4'h6 : 4'h0; add_cin = 1'b0; end // DAA
                default: ;
            endcase
        end else if (ph_x2) begin
            if (is_inc || is_isz) begin
                add_a   = tmp_lo;
                add_b   = 4'h0;
                add_cin = 1'b1;
            end else if (is_add) begin
                add_a   = acc;
                add_b   = tmp_lo;
                add_cin = cy;
            end else if (is_sub) begin
                add_a   = acc;
                add_b   = ~tmp_lo;
                add_cin = ~cy;
            end
        end else if (ph_x3) begin
            if (is_sbm) begin
                add_a   = acc;
                add_b   = ~tmp_lo;
                add_cin = ~cy;
            end else if (is_adm) begin
                add_a   = acc;
                add_b   = tmp_lo;
                add_cin = cy;
            end
        end
    end

    // Compact KBP 1-hot to binary lookup
    reg [3:0] kbp_val;
    always @(*) begin
        case (acc)
            4'b0000: kbp_val = 4'h0;
            4'b0001: kbp_val = 4'h1;
            4'b0010: kbp_val = 4'h2;
            4'b0100: kbp_val = 4'h3;
            4'b1000: kbp_val = 4'h4;
            default: kbp_val = 4'hF;
        endcase
    end

    // -------------------------------------------------------------------------
    // 5. SRAM128 Interface (Purely Internal FFs -> Glitch-Free CE)
    // -------------------------------------------------------------------------
    reg        sram_en;
    reg        sram_wr;
    reg  [4:0] sram_addr;
    reg  [3:0] sram_din;
    wire [3:0] sram_do;

    wire reg_rd_x1 = is_inc || is_isz || is_add || is_sub || is_ld || is_xch;
    wire pair_wr   = (clr_done && fin_cyc) || is_2w_fim;

    always @(*) begin
        sram_en   = 1'b0;
        sram_wr   = 1'b0;
        sram_addr = {1'b0, opa};
        sram_din  = tmp_lo;

        if (!clr_done) begin
            sram_en   = rst_n;
            sram_wr   = 1'b1;
            sram_addr = pc[4:0];
            sram_din  = 4'h0;
        end else if (pair_wr) begin
            sram_en   = ph_x1 || ph_x2;
            sram_wr   = 1'b1;
            sram_addr = {1'b0, opa[3:1], ph_x2};
            sram_din  = ph_x1 ? tmp_hi : tmp_lo;
        end else if (is_2w_jms) begin
            sram_en   = ph_x1 || ph_x2 || ph_x3;
            sram_wr   = 1'b1;
            sram_addr = {1'b1, sp, ph_x3, ph_x2};
            sram_din  = ph_x1 ? pc[3:0] : (ph_x2 ? pc[7:4] : pc[11:8]);
        end else if (is_bbl) begin
            sram_en   = ph_x1 || ph_x2 || ph_x3;
            sram_wr   = 1'b0;
            sram_addr = {1'b1, sp_dec, ph_x3, ph_x2};
        end else if (ph_x1) begin
            if (is_src) begin
                sram_en   = 1'b1;
                sram_addr = {1'b0, opa[3:1], 1'b0};
            end else if (is_fin) begin
                sram_en   = 1'b1;
                sram_addr = 5'h01;
            end else if (is_jin) begin
                sram_en   = 1'b1;
                sram_addr = {1'b0, opa[3:1], 1'b1};
            end else if (reg_rd_x1) begin
                sram_en   = 1'b1;
                sram_addr = {1'b0, opa};
            end
        end else if (ph_x2) begin
            if (is_src) begin
                sram_en   = 1'b1;
                sram_addr = {1'b0, opa[3:1], 1'b1};
            end else if (is_fin) begin
                sram_en   = 1'b1;
                sram_addr = 5'h00;
            end else if (is_jin) begin
                sram_en   = 1'b1;
                sram_addr = {1'b0, opa[3:1], 1'b0};
            end else if (is_xch) begin
                sram_en   = 1'b1;
                sram_wr   = 1'b1;
                sram_addr = {1'b0, opa};
                sram_din  = acc;
            end
        end else if (ph_x3) begin
            if (is_inc || is_isz) begin
                // Writeback tmp_lo (incremented in X2) directly from FF -> ZERO adder on SRAM128.DIN!
                sram_en   = 1'b1;
                sram_wr   = 1'b1;
                sram_addr = {1'b0, opa};
                sram_din  = tmp_lo;
            end
        end
    end

    // Single-clock CE pulse: rises on negedge clk_buf, falls on posedge clk_buf
    wire sram_ce = (~clk_buf) & sram_en;

    SRAM128 u_sram128 (
        .CE  (sram_ce),
        .WR  (sram_wr),
        .A0  (sram_addr[0]),
        .A1  (sram_addr[1]),
        .A2  (sram_addr[2]),
        .A3  (sram_addr[3]),
        .A4  (sram_addr[4]),
        .DIN (sram_din),
        .DO  (sram_do)
    );

    // -------------------------------------------------------------------------
    // 6. Clean Shared Register Enable & Data Signals (Minimizes MUX Fanout!)
    // -------------------------------------------------------------------------
    wire jump_8b_x1  = ph_x1 && ((is_2w_jcn && jcn_taken) || (is_2w_isz && isz_nz) || is_2w_jun);
    wire jump_12b_x1 = ph_x1 && is_2w_jun;
    wire jump_12b_x3 = ph_x3 && is_2w_jms;

    wire pc_lo_en  = !clr_done || (ph_a1 && !fin_cyc) || jump_8b_x1 || jump_12b_x3 || (ph_x1 && (is_jin || is_bbl));
    wire pc_mid_en = !clr_done || (ph_a2 && !fin_cyc) || jump_8b_x1 || jump_12b_x3 || (ph_x2 && (is_jin || is_bbl));
    wire pc_hi_en  =              (ph_a3 && !fin_cyc) || jump_12b_x1 || jump_12b_x3 || (ph_x3 && is_bbl);

    wire [3:0] pc_lo_d  = (!clr_done && (pc[4:0] == 5'd31)) ? 4'h0 :
                          (!clr_done || ph_a1)              ? add_sum[3:0] :
                          (jump_8b_x1 || jump_12b_x3)       ? tmp_lo :
                                                              sram_do;

    wire [3:0] pc_mid_d = !clr_done                         ? {3'b000, pc[4] ^ add_sum[4]} :
                          ph_a2                             ? add_sum[3:0] :
                          (jump_8b_x1 || jump_12b_x3)       ? tmp_hi :
                                                              sram_do;

    wire [3:0] pc_hi_d  = ph_a3                             ? add_sum[3:0] :
                          (jump_12b_x1 || jump_12b_x3)      ? opa :
                                                              sram_do;

    // Unified ACC next-value & enable
    wire acc_from_alu = (ph_x1 && is_accgrp && (opa == 4'h0 || opa == 4'h2 || opa == 4'h4 ||
                                                opa == 4'h7 || opa == 4'h8 || opa == 4'h9 || opa == 4'hB))
                     || (ph_x2 && (is_add || is_sub))
                     || (ph_x3 && (is_sbm || is_adm));
    wire acc_ral = ph_x1 && is_accgrp && (opa == 4'h5);
    wire acc_rar = ph_x1 && is_accgrp && (opa == 4'h6);
    wire acc_kbp = ph_x1 && is_accgrp && (opa == 4'hC);
    wire acc_opa = ph_x1 && (is_bbl || is_ldm);
    wire acc_ld  = ph_x1 && is_ld;
    wire acc_xch = ph_x2 && is_xch;
    wire acc_ird = ph_x2 && is_io_rd && !is_sbm && !is_adm;

    wire acc_en  = clr_done && (acc_from_alu || acc_ral || acc_rar || acc_kbp || acc_opa || acc_ld || acc_xch || acc_ird);
    wire [3:0] acc_d = acc_from_alu ? add_sum[3:0] :
                       acc_ral      ? {acc[2:0], cy} :
                       acc_rar      ? {cy, acc[3:1]} :
                       acc_kbp      ? kbp_val :
                       acc_opa      ? opa :
                       acc_ld       ? sram_do :
                       acc_xch      ? tmp_lo :
                                      d_in_buf;

    // Unified CY next-value & enable
    wire cy_clr  = ph_x1 && is_accgrp && (opa == 4'h0 || opa == 4'h1 || opa == 4'h7 || opa == 4'h9);
    wire cy_set  = ph_x1 && is_accgrp && (opa == 4'hA);
    wire cy_inv  = ph_x1 && is_accgrp && (opa == 4'h3);
    wire cy_sum  = (ph_x1 && is_accgrp && (opa == 4'h2 || opa == 4'h8))
                || (ph_x2 && (is_add || is_sub))
                || (ph_x3 && (is_sbm || is_adm));
    wire cy_daa  = ph_x1 && is_accgrp && (opa == 4'hB) && daa_adj && add_sum[4];
    wire cy_en   = clr_done && (cy_clr || cy_set || cy_inv || cy_sum || cy_daa || acc_ral || acc_rar);
    wire cy_d    = cy_clr  ? 1'b0 :
                   cy_set  ? 1'b1 :
                   cy_inv  ? ~cy  :
                   acc_ral ? acc[3] :
                   acc_rar ? acc[0] :
                   cy_daa  ? 1'b1 :
                             add_sum[4];

    // -------------------------------------------------------------------------
    // 7. Main Synchronous Flip-Flops (posedge clk_buf, async negedge rst_n)
    // -------------------------------------------------------------------------
    always @(posedge clk_buf or negedge rst_n) begin
        if (!rst_n) begin
            clr_done   <= 1'b0;
            phase      <= PH_A1;
            pc         <= 12'h000;
            pc_cy      <= 1'b0;
            sp         <= 2'd0;
            acc        <= 4'h0;
            cy         <= 1'b0;
            dcl        <= 3'b000;
            opr        <= 4'h0;
            opa        <= 4'h0;
            tmp_hi     <= 4'h0;
            tmp_lo     <= 4'h0;
            two_word   <= 1'b0;
            fin_cyc    <= 1'b0;
            isz_nz     <= 1'b0;
            test_sync  <= 1'b0;
            u_ff_dout  <= 4'h0;
            u_ff_doe   <= 1'b0;
            u_ff_sync  <= 1'b0;
            u_ff_cmrom <= 1'b0;
            u_ff_cmram <= 4'b0000;
        end else begin
            test_sync <= test_buf;

            // PC nibbles & nibble-increment carry
            if (pc_lo_en)  pc[3:0]  <= pc_lo_d;
            if (pc_mid_en) pc[7:4]  <= (clr_done || pc[4:0] != 5'd31) ? pc_mid_d : 4'h0;
            if (pc_hi_en)  pc[11:8] <= pc_hi_d;
            if (clr_done && (ph_a1 || ph_a2) && !fin_cyc) pc_cy <= add_sum[4];

            // Accumulator & Carry
            if (acc_en) acc <= acc_d;
            if (cy_en)  cy  <= cy_d;

            // DCL
            if (clr_done && ph_x1 && is_accgrp && (opa == 4'hD)) dcl <= acc[2:0];

            // Stack Pointer
            if (clr_done && ph_x3) begin
                if (is_2w_jms)   sp <= sp_inc;
                else if (is_bbl) sp <= sp_dec;
            end

            // Instruction & Temp Registers
            if (clr_done) begin
                if (ph_m1) begin
                    if (is_2nd) tmp_hi <= d_in_buf;
                    else        opr    <= d_in_buf;
                end
                if (ph_m2) begin
                    if (is_2nd) tmp_lo <= d_in_buf;
                    else        opa    <= d_in_buf;
                end
                if (ph_x1 && (is_fin || reg_rd_x1)) begin
                    tmp_lo <= sram_do;
                end
                if (ph_x2) begin
                    if (is_fin)              tmp_hi <= sram_do;
                    if (is_inc || is_isz)    tmp_lo <= add_sum[3:0];
                    if (is_isz)              isz_nz <= (tmp_lo != 4'hF);
                    if (is_sbm || is_adm)    tmp_lo <= d_in_buf;
                end
            end

            // Phase, Clear-Done, Two-Word / FIN state & Direct Output FFs
            if (!clr_done) begin
                u_ff_sync  <= 1'b0;
                u_ff_cmrom <= 1'b0;
                u_ff_cmram <= 4'b0000;
                u_ff_dout  <= 4'h0;
                if (pc[4:0] == 5'd31) begin
                    clr_done <= 1'b1;
                    phase    <= PH_A1;
                    u_ff_doe <= 1'b1;
                end else begin
                    u_ff_doe <= 1'b0;
                end
            end else begin
                phase      <= phase + 3'd1;
                u_ff_sync  <= ph_x2;
                u_ff_cmrom <= ph_a2 || (ph_m1 && !is_2nd && (d_in_buf == 4'hE));
                u_ff_cmram <= ((ph_m1 && !is_2nd && (d_in_buf == 4'hE)) || (ph_x1 && is_src)) ? dcl_mask : 4'b0000;
                u_ff_doe   <= ph_a1 || ph_a2 || ph_m2 || (ph_x1 && (is_src || is_io_wr)) || (ph_x2 && is_src) || ph_x3;

                // Output data FF
                if (ph_a1)                  u_ff_dout <= fin_cyc ? tmp_hi : pc[7:4];
                else if (ph_a2)             u_ff_dout <= pc[11:8];
                else if (ph_m2)             u_ff_dout <= d_in_buf;
                else if (ph_x1 && is_src)   u_ff_dout <= sram_do;
                else if (ph_x1 && is_io_wr) u_ff_dout <= acc;
                else if (ph_x2 && is_src)   u_ff_dout <= sram_do;
                else if (ph_x3) begin
                    if (is_2w_jms || is_fin) u_ff_dout <= tmp_lo;
                    else                     u_ff_dout <= pc[3:0];
                end

                // Two-word & FIN cycle state transitions at end of X3
                if (ph_x3) begin
                    if (fin_cyc) begin
                        fin_cyc <= 1'b0;
                    end else if (two_word) begin
                        two_word <= 1'b0;
                    end else begin
                        if (is_fin) fin_cyc <= 1'b1;
                        if (opr == 4'h1 || is_fim || opr == 4'h4 || opr == 4'h5 || opr == 4'h7)
                            two_word <= 1'b1;
                    end
                end
            end
        end
    end

endmodule

// Top-level chip wrapper matching OSS_FRAME_GIO 16-pin bidirectional pinout
`ifndef SYNTHESIS
module top (
    input  wire       clk,
    output wire       sync,
    inout  wire [3:0] D,
    input  wire       rst,
    output wire       d_oe,
    input  wire       test,
    output wire [3:0] cm_ram,
    output wire       cm_rom
);
    wire [3:0] d_out;
    wire       d_hiz;

    assign D = d_hiz ? 4'bzzzz : d_out;

    c4004_core u_core (
        .clk    (clk),
        .rst    (rst),
        .test   (test),
        .d_in   (D),
        .d_out  (d_out),
        .d_oe   (d_oe),
        .d_hiz  (d_hiz),
        .sync   (sync),
        .cm_rom (cm_rom),
        .cm_ram (cm_ram)
    );
endmodule
`endif
