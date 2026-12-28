`timescale 1ns / 1ps

// End-to-end 60 MHz SIMULATION-ONLY protocol verification with STRICT GAPLESS TIMING:
//   NOTE: info.yaml / config.json currently target 50 MHz (20 ns).
//         60 MHz (16.667 ns) rates require timing closure in gds.yaml before silicon claims.
//   NOTE: Ethernet test uses a short 6-byte sample body + 4-byte FCS (fits in one 16B TX FIFO
//         preload), NOT a full 64-byte minimum IEEE 802.3 MAC frame.
//
//   1) Full USB Low-Speed (1.5 Mbps @ 60 MHz) DATA0 packet via gapless 0x8F auto-CRC:
//      SYNC(0x80 -> KJKJKJKK) + PID(0xC3) + DATA(0xFF, 0xA5, 0x3C) + ON-WIRE CRC-16
//      (strictly 666.6 ns/bit across ALL wire symbols, zero gaps!) + SE0 EOP + J idle.
//   2) Short 10BASE-T Ethernet (10 Mbps IEEE 802.3 Manchester @ 60 MHz) frame via gapless 0x8F auto-CRC:
//      7x 0x55 Preamble + 0xD5 SFD + 6-byte sample body + ON-WIRE 4-byte FCS
//      (strictly 50.0 ns/half-bit across ALL 288 half-bits, ZERO skipped boundaries!),
//      differential TX+/TX-, plus concurrent Engine 1 NLP keepalive pulse from 0x80..0x83 with uio_oe[4]==1.
module tb_usb_eth_xsim;
    reg clk = 1'b0;
    reg rst_n = 1'b0;
    reg ena = 1'b1;
    reg [7:0] ui_in = 8'h01;
    reg [7:0] uio_in = 8'h00;
    wire [7:0] uo_out;
    wire [7:0] uio_out;
    wire [7:0] uio_oe;

    reg [15:0] exp_usb_crc16;
    reg [31:0] exp_eth_fcs;
    reg [15:0] wire_usb_crc16;
    reg [31:0] wire_eth_fcs;

    // USB LS capture buffers (7 bytes = 56 payload bits + stuffed 0 bits)
    reg        usb_dp [0:79];
    integer    usb_sym_cnt;
    reg [55:0] usb_decoded;
    integer    usb_dec_cnt;
    reg        prev_dp;
    integer    ones_cnt;
    reg        se0_seen;
    reg        j_after_eop;
    reg        eop_err;
    realtime   t_usb_prev, t_usb_cur;

    // 10BASE-T capture buffers (18 bytes = 288 half-bits)
    reg        eth_tp [0:287];
    reg [7:0]  eth_tx_bytes [0:13];
    reg [7:0]  eth_dec_bytes [0:17];
    integer    eth_hb_cnt;
    reg        nlp_hi_seen;
    reg        nlp_lo_seen;
    reg        nlp_oe_seen;
    reg        e1_upper_seen;
    realtime   t_eth_prev, t_eth_cur;
    reg        bit_d;
    integer    i, k, b;

    always #8.333 clk = ~clk;

    tt_um_electronics_club_iitk dut (
        .ui_in  (ui_in),
        .uo_out (uo_out),
        .uio_in (uio_in),
        .uio_out(uio_out),
        .uio_oe (uio_oe),
        .ena    (ena),
        .clk    (clk),
        .rst_n  (rst_n)
    );

    initial begin
        #20000000;
        $fatal(1, "WATCHDOG TIMEOUT in tb_usb_eth_xsim (pc0=%02h, pc1=%02h, usb=%0d, eth=%0d)",
               dut.u_engine.pc, dut.u_aux_engine.pc, usb_sym_cnt, eth_hb_cnt);
    end

    task spi_xfer_24;
        input  [7:0]  command;
        input  [15:0] data;
        output [15:0] out_hi16;
        output [7:0]  out_lo8;
        reg [23:0] frame;
        reg [23:0] rx_frame;
        integer bit_index;
        begin
            frame = {command, data};
            rx_frame = 24'd0;
            @(negedge clk);
            ui_in = 8'h00;
            repeat (4) @(negedge clk);
            for (bit_index = 23; bit_index >= 0; bit_index = bit_index - 1) begin
                ui_in = {5'b00000, frame[bit_index], 1'b0, 1'b0};
                repeat (4) @(negedge clk);
                ui_in = {5'b00000, frame[bit_index], 1'b1, 1'b0};
                repeat (4) @(negedge clk);
                rx_frame = {rx_frame[22:0], uo_out[0]};
            end
            ui_in = 8'h00;
            repeat (4) @(negedge clk);
            ui_in = 8'h01;
            repeat (4) @(negedge clk);
            out_hi16 = rx_frame[23:8];
            out_lo8  = rx_frame[7:0];
        end
    endtask

    task send_frame;
        input [7:0]  command;
        input [15:0] data;
        reg [15:0] h;
        reg [7:0]  l;
        begin
            spi_xfer_24(command, data, h, l);
        end
    endtask

    task reset_dut;
        begin
            rst_n = 1'b0;
            ui_in = 8'h01;
            uio_in = 8'h00;
            repeat (10) @(negedge clk);
            rst_n = 1'b1;
            repeat (5) @(negedge clk);
        end
    endtask

    // USB CRC-16 over ONLY the 3 data bytes (pure Verilog-2001, no unpacked arrays)
    function [15:0] sw_crc16_usb_data3;
        input [7:0] b0, b1, b2;
        reg [23:0] d;
        reg [15:0] c;
        integer nn;
        begin
            d = {b2, b1, b0};
            c = 16'hFFFF;
            for (nn = 0; nn < 24; nn = nn + 1)
                if ((c[0] ^ d[nn]) == 1'b1)
                    c = (c >> 1) ^ 16'hA001;
                else
                    c = (c >> 1);
            sw_crc16_usb_data3 = ~c;
        end
    endfunction

    // IEEE 802.3 CRC-32 over ONLY the 6-byte sample body (pure Verilog-2001, no unpacked arrays)
    function [31:0] sw_crc32_eth_body;
        input [47:0] body;
        reg [31:0] c;
        integer nn;
        begin
            c = 32'hFFFF_FFFF;
            for (nn = 0; nn < 48; nn = nn + 1)
                if ((c[0] ^ body[nn]) == 1'b1)
                    c = (c >> 1) ^ 32'hEDB8_8320;
                else
                    c = (c >> 1);
            sw_crc32_eth_body = ~c;
        end
    endfunction

    initial begin
        // ============================================================
        // TEST 1: USB Low-Speed (1.5 Mbps @ 60 MHz sim) — STRICTLY GAPLESS
        //   SYNC(0x80) + PID(0xC3) + DATA(0xFF, 0xA5, 0x3C) + auto CRC-16(2B) + SE0 + J
        // ============================================================
        reset_dut();
        exp_usb_crc16 = sw_crc16_usb_data3(8'hFF, 8'hA5, 8'h3C);

        // Load programs/usb_ls_tx.asm
        send_frame(8'h00, 16'hA063); // SET PINDIRS, 0b00011
        send_frame(8'h01, 16'hA042); // SET PINS,    0b00010 (idle J: D+=0, D-=1)
        send_frame(8'h02, 16'h8081); // PULL BLOCK
        for (i = 0; i < 7; i = i + 1)
            send_frame(8'h03 + i[7:0], 16'h6008); // 7x gapless OUT 8 (SYNC, PID, 3 data, 2 auto-CRC)
        send_frame(8'h0A, 16'hA440); // SET PINS,    0b00000 [1] (SE0 for 2 bit times)
        send_frame(8'h0B, 16'hA042); // SET PINS,    0b00010     (idle J)
        send_frame(8'h0C, 16'h000C); // JMP 12 (halt)

        send_frame(8'h83, 16'h0080); // SYNC
        send_frame(8'h83, 16'h00C3); // PID DATA0
        send_frame(8'h83, 16'h00FF); // Data 0 (8 ones -> stuff 0)
        send_frame(8'h83, 16'h00A5); // Data 1
        send_frame(8'h83, 16'h003C); // Data 2

        // CRC-16/USB + gapless auto-CRC (0x8F: skip=2, auto_en=1, append_cnt_m1=1 [2B], reset=1 -> 0x0162)
        send_frame(8'h88, 16'hA001);
        send_frame(8'h89, 16'h0000);
        send_frame(8'h8A, 16'h086F); // width=16, lsb_first=1, crc_en=1
        send_frame(8'h87, 16'h75D9); // NRZI(01), diff_tx=1, stuff=1(6), coder_reset=1, nrzi_init=0, crc_tx=1, init_ones=1, xorout=1
        send_frame(8'h8F, 16'h0162); // skip=2 (SYNC+PID), auto_en=1, append=2B, reset=1
        send_frame(8'h8B, 16'h0004); // auto_pull_en = 1
        send_frame(8'h81, 16'd39);   // clk_div=39 -> 40 clks/bit = 666.64 ns @ 60 MHz sim

        usb_sym_cnt = 0;
        se0_seen = 1'b0;
        j_after_eop = 1'b0;
        eop_err = 1'b0;
        fork
            begin
                send_frame(8'h80, 16'h06C3); // en=1, shift_lsb=1, out_pin_sel=0
            end
            begin
                // Capture ALL NRZI symbols until PC=10 (SE0 EOP) with ZERO gaps allowed!
                while (dut.u_engine.pc < 10'd10) begin
                    @(posedge clk);
                    if (dut.u_engine.is_out_op) begin
                        #1;
                        usb_dp[usb_sym_cnt] = uio_out[0];
                        t_usb_cur = $realtime;
                        if (usb_sym_cnt > 0 && ((t_usb_cur - t_usb_prev) < 666.0 || (t_usb_cur - t_usb_prev) > 667.5))
                            $fatal(1, "USB LS bit timing gap/error at sym %0d: dt=%0f ns (exp 666.6 ns)",
                                   usb_sym_cnt, t_usb_cur - t_usb_prev);
                        t_usb_prev = t_usb_cur;
                        if (uio_out[1] !== ~uio_out[0] || uio_oe[1:0] !== 2'b11)
                            $fatal(1, "USB LS diff/OE mismatch at sym %0d", usb_sym_cnt);
                        usb_sym_cnt = usb_sym_cnt + 1;
                    end
                end
                // Wait for SE0 instruction (PC=10) to actually execute (PC becomes 11)
                wait (dut.u_engine.pc == 10'd11);
                #1;
                t_usb_cur = $realtime;
                if ((t_usb_cur - t_usb_prev) < 666.0 || (t_usb_cur - t_usb_prev) > 667.5)
                    $fatal(1, "USB LS CRC->SE0 timing error: dt=%0f ns", t_usb_cur - t_usb_prev);
                if (uio_out[1:0] !== 2'b00 || uio_oe[1:0] !== 2'b11) eop_err = 1'b1;
                else se0_seen = 1'b1;
                wait (dut.u_engine.pc == 10'd12);
                #1;
                if (uio_out[1:0] !== 2'b10) eop_err = 1'b1;
                else j_after_eop = 1'b1;
            end
        join

        // Verify SYNC pattern on wire: KJKJKJKK (D+ = 1,0,1,0,1,0,1,1)
        if ({usb_dp[0], usb_dp[1], usb_dp[2], usb_dp[3], usb_dp[4], usb_dp[5], usb_dp[6], usb_dp[7]} !== 8'b10101011)
            $fatal(1, "USB LS SYNC mismatch (expected KJKJKJKK = 10101011)");

        // Independently NRZI-decode & bit-unstuff ALL captured wire symbols
        prev_dp = 1'b0;
        ones_cnt = 0;
        usb_dec_cnt = 0;
        usb_decoded = 56'd0;
        for (i = 0; i < usb_sym_cnt; i = i + 1) begin
            bit_d = (usb_dp[i] == prev_dp) ? 1'b1 : 1'b0;
            prev_dp = usb_dp[i];
            if (ones_cnt == 6) begin
                if (bit_d !== 1'b0)
                    $fatal(1, "USB LS wire stuff error at sym %0d", i);
                ones_cnt = 0;
            end else begin
                usb_decoded[usb_dec_cnt] = bit_d;
                usb_dec_cnt = usb_dec_cnt + 1;
                ones_cnt = bit_d ? (ones_cnt + 1) : 0;
            end
        end

        wire_usb_crc16 = usb_decoded[55:40];
        if (usb_dec_cnt !== 56)
            $fatal(1, "USB LS decoded bit count expected 56, got %0d", usb_dec_cnt);
        if (usb_decoded[39:0] !== 40'h3C_A5_FF_C3_80)
            $fatal(1, "USB LS decoded header+data expected 3CA5FFC380, got %010h", usb_decoded[39:0]);
        if (wire_usb_crc16 !== exp_usb_crc16)
            $fatal(1, "USB LS ON-WIRE CRC-16 (DATA only) expected %04h, got %04h",
                   exp_usb_crc16, wire_usb_crc16);
        if (!se0_seen || !j_after_eop || eop_err)
            $fatal(1, "USB LS EOP/idle J check failed (se0=%b j=%b err=%b)", se0_seen, j_after_eop, eop_err);

        $display("  [OK] USB LS 1.5 Mbps (60 MHz sim): GAPLESS 666.6ns x %0d syms -> 5B+CRC-16=0x%04h (DATA-only), EOP=SE0->J",
                 usb_sym_cnt, wire_usb_crc16);

        // ============================================================
        // TEST 2: 10BASE-T Ethernet (10 Mbps @ 60 MHz sim) — STRICTLY GAPLESS
        //   7x 0x55 Preamble + 0xD5 SFD + 6-byte sample body + 4-byte auto FCS (288 half-bits)
        //   ZERO skipped timing boundaries! Every single half-bit MUST be 50.0 ns!
        // ============================================================
        reset_dut();
        for (i = 0; i < 7; i = i + 1) eth_tx_bytes[i] = 8'h55;
        eth_tx_bytes[7]  = 8'hD5;
        eth_tx_bytes[8]  = 8'hDE;
        eth_tx_bytes[9]  = 8'hAD;
        eth_tx_bytes[10] = 8'hBE;
        eth_tx_bytes[11] = 8'hEF;
        eth_tx_bytes[12] = 8'hCA;
        eth_tx_bytes[13] = 8'hFE;
        exp_eth_fcs = sw_crc32_eth_body({eth_tx_bytes[13], eth_tx_bytes[12], eth_tx_bytes[11],
                                         eth_tx_bytes[10], eth_tx_bytes[9],  eth_tx_bytes[8]});

        // Load programs/eth_10baset_tx.asm in bank 0
        send_frame(8'h00, 16'hA063); // SET PINDIRS, 0b00011
        send_frame(8'h01, 16'hA040); // SET PINS,    0b00000
        send_frame(8'h02, 16'h8081); // PULL BLOCK
        for (i = 0; i < 18; i = i + 1)
            send_frame(8'h03 + i[7:0], 16'h6008); // 18x gapless OUT 8 (8 hdr + 6 body + 4 auto-FCS)
        send_frame(8'h15, 16'hA040); // SET PINS,    0b00000 (idle)
        send_frame(8'h16, 16'h0016); // JMP 22 (halt)

        // Engine 1 NLP keepalive program in bank 1 (addr 0x80) — PRESERVE start_pc = 0x80!
        send_frame(8'h8B, 16'h8001); // imem_bank = 1, start_pc = 0x80
        send_frame(8'h00, 16'hA070); // addr 0x80: SET PINDIRS, 0b10000 (uio[4])
        send_frame(8'h01, 16'hA050); // addr 0x81: SET PINS,    0b10000 (NLP HIGH)
        send_frame(8'h02, 16'hA040); // addr 0x82: SET PINS,    0b00000 (NLP LOW)
        send_frame(8'h03, 16'h0001); // addr 0x83: JMP 0x81 (repeat)

        for (i = 0; i < 14; i = i + 1)
            send_frame(8'h83, {8'h00, eth_tx_bytes[i]});

        // IEEE 802.3 CRC-32 + gapless auto-CRC (0x8F: skip=8, auto_en=1, append_cnt_m1=3 [4B], reset=1 -> 0x01E8)
        send_frame(8'h88, 16'h8320);
        send_frame(8'h89, 16'hEDB8);
        send_frame(8'h8A, 16'h087F); // width=32, lsb_first=1, crc_en=1
        send_frame(8'h87, 16'h750A); // Manchester(10), diff_tx=1, coder_reset=1, crc_tx=1, init_ones=1, xorout=1
        send_frame(8'h8F, 16'h01E8); // skip=8 (7x Preamble+SFD), auto_en=1, append=4B, reset=1
        send_frame(8'h81, 16'd2);    // clk_div=2 -> 3 clks/half-bit = 50.0 ns @ 60 MHz sim

        // Setup Engine 1 (reset BEFORE enabling, keeping start_pc=0x80!)
        send_frame(8'h8D, 16'd4);    // eng1_clk_div = 4
        send_frame(8'h8C, 16'h2004); // eng1_reset = 1 (pc1 <= 0x80, jmp_page <= 2)
        send_frame(8'h8E, 16'h0010); // eng1_pin_mask = 0x10 (owns uio[4])

        if (dut.u_aux_engine.pc !== 10'h080 || dut.u_aux_engine.jmp_page !== 4'd2)
            $fatal(1, "Engine 1 failed to reset to upper bank 0x80 (pc1=%02h, jmp_pg=%0d)",
                   dut.u_aux_engine.pc, dut.u_aux_engine.jmp_page);

        eth_hb_cnt = 0;
        nlp_hi_seen = 1'b0;
        nlp_lo_seen = 1'b0;
        nlp_oe_seen = 1'b0;
        e1_upper_seen = 1'b0;
        fork
            begin
                send_frame(8'h8B, 16'h8044); // eng1_en=1, start_pc=0x80, auto_pull_en=1
                send_frame(8'h80, 16'h06C3); // en=1, shift_lsb=1, out_pin_sel=0
            end
            begin
                for (eth_hb_cnt = 0; eth_hb_cnt < 288; eth_hb_cnt = eth_hb_cnt + 1) begin
                    @(posedge clk);
                    while (!dut.u_engine.is_out_op) @(posedge clk);
                    #1;
                    eth_tp[eth_hb_cnt] = uio_out[0];
                    t_eth_cur = $realtime;
                    // STRICT GAPLESS CHECK: EVERY SINGLE half-bit 1..287 MUST be 50.0 ns!
                    if (eth_hb_cnt > 0 && ((t_eth_cur - t_eth_prev) < 49.9 || (t_eth_cur - t_eth_prev) > 50.1))
                        $fatal(1, "10BASE-T half-bit timing gap/error at %0d: dt=%0f ns (exp 50.0 ns)",
                               eth_hb_cnt, t_eth_cur - t_eth_prev);
                    t_eth_prev = t_eth_cur;
                    if (uio_out[1] !== ~uio_out[0] || uio_oe[1:0] !== 2'b11)
                        $fatal(1, "10BASE-T diff/OE error at half-bit %0d: out=%02b oe=%02b",
                               eth_hb_cnt, uio_out[1:0], uio_oe[1:0]);
                    if (dut.u_aux_engine.pc >= 10'h080 && dut.u_aux_engine.pc <= 10'h083)
                        e1_upper_seen = 1'b1;
                    if (uio_oe[4] === 1'b1) begin
                        nlp_oe_seen = 1'b1;
                        if (uio_out[4] === 1'b1) nlp_hi_seen = 1'b1;
                        if (uio_out[4] === 1'b0) nlp_lo_seen = 1'b1;
                    end
                end
            end
        join

        // Independently Manchester-decode all 18 bytes (14 frame + 4 on-wire FCS)
        for (i = 0; i < 18; i = i + 1) begin
            eth_dec_bytes[i] = 8'd0;
            for (k = 0; k < 8; k = k + 1) begin
                b = (i * 8 + k) * 2;
                if (eth_tp[b] === eth_tp[b + 1])
                    $fatal(1, "10BASE-T Manchester violation at byte %0d bit %0d", i, k);
                eth_dec_bytes[i][k] = eth_tp[b + 1];
            end
            if (i < 14 && eth_dec_bytes[i] !== eth_tx_bytes[i])
                $fatal(1, "10BASE-T byte %0d mismatch: exp %02h, got %02h",
                       i, eth_tx_bytes[i], eth_dec_bytes[i]);
        end

        wire_eth_fcs = {eth_dec_bytes[17], eth_dec_bytes[16], eth_dec_bytes[15], eth_dec_bytes[14]};
        if (wire_eth_fcs !== exp_eth_fcs)
            $fatal(1, "10BASE-T ON-WIRE FCS (body only) exp %08h, got %08h", exp_eth_fcs, wire_eth_fcs);
        if (!e1_upper_seen || !nlp_oe_seen || !nlp_hi_seen || !nlp_lo_seen)
            $fatal(1, "Engine 1 NLP failed: upper=%b oe=%b hi=%b lo=%b pc1=%02h jmp_pg=%0d",
                   e1_upper_seen, nlp_oe_seen, nlp_hi_seen, nlp_lo_seen,
                   dut.u_aux_engine.pc, dut.u_aux_engine.jmp_page);

        $display("  [OK] 10BASE-T 10 Mbps (60 MHz sim): GAPLESS 50.0ns x 288 half-bits, 6B sample body + FCS=0x%08h, e1 upper=0x80..0x83 oe[4]=1 NLP H/L=1",
                 wire_eth_fcs);
        $display("PASS: Gapless USB LS & 10BASE-T (with on-wire auto-CRC & dual-engine NLP) verified at 60 MHz sim clock");
        $finish;
    end
endmodule
