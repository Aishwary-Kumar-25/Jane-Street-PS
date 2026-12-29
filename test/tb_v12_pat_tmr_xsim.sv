`timescale 1ns / 1ps

// v1.2 General-purpose hardware peripherals verification @ 60 MHz:
//   1) P1: 1-byte exact match over REAL internal loopback (e1->e0) + IRQ + read_mode=011[3]
//   2) P2: 2-byte masked match (EtherType wildcard 0x08xx) + valid_cnt length gate + pat_match_cnt
//   3) P3: 4-byte sliding-window match (0xDEADBEEF) + pat_clr priority over simultaneous rx_valid
//   4) P4: Pattern matcher triggering sram_trace (trig_mode=7, pat_trig_en=1) + negative control
//   5) T1: One-shot 24-bit timer exact cycle count + host_irq + read_mode=011[5:4] + timer_clr
//   6) T2: Zero-reload edge case (timer_reload=0, no 0xFFFFFF underflow)
//   7) T3: Periodic auto-reload mode (stays running across multiple reloads)
//   8) T4: Idle/timeout watchdog (timer_rst_on_act=1 kicked by rx_valid & tx_act)
//   9) T5: Timer triggering sram_trace (trig_mode=7, timer_trig_en=1)
//  10) D1: dbg_ext_sel (0x9B[7]) readback of {pat_match_cnt, 5'd0, timer_running, timer_done, pat_hit}
module tb_v12_pat_tmr_xsim;
    reg clk = 1'b0;
    reg rst_n = 1'b0;
    reg ena = 1'b1;
    reg [7:0] ui_in = 8'h01;
    reg [7:0] uio_in = 8'h00;
    wire [7:0] uo_out;
    wire [7:0] uio_out;
    wire [7:0] uio_oe;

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

    reg [7:0] miso_d, miso_s, miso_c;
    integer i, k, pulses_seen;

    task spi_xfer_24;
        input  [7:0]  command;
        input  [15:0] data;
        output [7:0]  out_data;
        output [7:0]  out_status;
        output [7:0]  out_count;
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
            out_data   = rx_frame[23:16];
            out_status = rx_frame[15:8];
            out_count  = rx_frame[7:0];
        end
    endtask

    task send_frame;
        input [7:0]  command;
        input [15:0] data;
        reg [7:0] d, s, c;
        begin
            spi_xfer_24(command, data, d, s, c);
        end
    endtask

    task reset_dut;
        begin
            rst_n  = 1'b0;
            ui_in  = 8'h01;
            uio_in = 8'h00;
            repeat (10) @(negedge clk);
            rst_n = 1'b1;
            repeat (5) @(negedge clk);
        end
    endtask

    task inject_rx_byte;
        input [7:0] bval;
        begin
            @(negedge clk);
            force dut.rx_fifo_push  = 1'b1;
            force dut.rx_fifo_wdata = bval;
            @(posedge clk);
            @(negedge clk);
            release dut.rx_fifo_push;
            release dut.rx_fifo_wdata;
        end
    endtask

    initial begin
        // ============================================================
        // P1: 1-byte exact match via REAL internal loopback (e1 -> e0)
        // ============================================================
        reset_dut();
        // E0: WAIT 1,4; IN 8; PUSH; JMP 0 (loops back to wait for next byte)
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h2084);
        send_frame(8'h01, 16'h4008);
        send_frame(8'h02, 16'h8000);
        send_frame(8'h03, 16'h0000);
        // E1 @ 0x80: PINDIRS 0x10; PINS 0x10; OUT 8; PINS 0; JMP 4
        send_frame(8'h96, 16'h0001);
        send_frame(8'h00, 16'hA070);
        send_frame(8'h01, 16'hA050);
        send_frame(8'h02, 16'h6008);
        send_frame(8'h03, 16'hA040);
        send_frame(8'h04, 16'h0004);
        send_frame(8'h96, 16'h0000);

        send_frame(8'h9A, 16'h0084); // e1 -> e0 loopback on pin 4
        send_frame(8'h81, 16'h0007); // E0 clk_div=7
        send_frame(8'h8D, 16'h0007); // E1 clk_div=7
        send_frame(8'h9D, 16'h00C3); // pat_val = 0xC3
        send_frame(8'h9F, 16'h00FF); // pat_mask = 0xFF
        send_frame(8'hA1, 16'h0011); // pat_en=1, len=1B, pat_irq_en=1

        // First send non-matching byte 0x55
        send_frame(8'h8C, 16'h2004);
        send_frame(8'h8B, 16'h8000);
        send_frame(8'h8C, 16'h0004);
        send_frame(8'h8E, 16'h5510);
        send_frame(8'h80, 16'h1101); // E0 en=1
        send_frame(8'h8B, 16'h8040); // E1 en=1
        repeat (160) @(posedge clk);
        if (dut.pat_hit !== 1'b0 || uo_out[1] !== 1'b0)
            $fatal(1, "P1 false match on 0x55: pat_hit=%b irq=%b", dut.pat_hit, uo_out[1]);

        // Now send matching byte 0xC3 via real loopback
        send_frame(8'h80, 16'h1100);
        send_frame(8'h8B, 16'h8000);
        send_frame(8'h8C, 16'h2004);
        send_frame(8'h8C, 16'h0004);
        send_frame(8'h8E, 16'hC310);
        send_frame(8'h80, 16'h1101);
        send_frame(8'h8B, 16'h8040);
        repeat (160) @(posedge clk);

        send_frame(8'h8A, 16'h1800); // read_mode = 011
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        if ((miso_d & 8'h08) !== 8'h08 || uo_out[1] !== 1'b1 || dut.pat_match_cnt !== 8'd1)
            $fatal(1, "P1 loopback match failed: flags=%02h irq=%b cnt=%0d", miso_d, uo_out[1], dut.pat_match_cnt);
        $display("PASS: P1 1-byte exact match via real e1->e0 loopback + IRQ + read_mode=011[3]");

        // ============================================================
        // P2: 2-byte masked match (0x08xx wildcard) + valid_cnt gate
        // ============================================================
        reset_dut();
        send_frame(8'h9D, 16'h0800); // pat_val = 0x0800
        send_frame(8'h9F, 16'hFF00); // pat_mask = 0xFF00 (wildcard low byte)
        send_frame(8'hA1, 16'h000B); // pat_en=1, len_m1=1 (2B), pat_clr=1
        // Confirm pat_clr cleared prior state
        if (dut.pat_hit !== 1'b0 || dut.pat_match_cnt !== 8'd0)
            $fatal(1, "P2 pat_clr failed");
        send_frame(8'hA1, 16'h0003); // pat_en=1, len_m1=1 (2B)

        // Single byte 0x08 must NOT match yet (valid_cnt=1 < req_len=2)
        inject_rx_byte(8'h08);
        if (dut.pat_hit !== 1'b0)
            $fatal(1, "P2 premature 1-byte match on 2-byte pattern");
        inject_rx_byte(8'h06); // 0x0806 -> MATCH #1 (ARP)
        if (dut.pat_hit !== 1'b1 || dut.pat_match_cnt !== 8'd1)
            $fatal(1, "P2 expected match #1 on 0x0806");
        inject_rx_byte(8'hAA); // 0x06AA -> no
        inject_rx_byte(8'h08); // 0xAA08 -> no
        inject_rx_byte(8'hDD); // 0x08DD -> MATCH #2 (IPv6)
        if (dut.pat_match_cnt !== 8'd2)
            $fatal(1, "P2 expected pat_match_cnt=2, got %0d", dut.pat_match_cnt);
        $display("PASS: P2 2-byte masked EtherType wildcard (0x08xx) + valid_cnt gate");

        // ============================================================
        // P3: 4-byte sliding-window match + pat_clr priority
        // ============================================================
        reset_dut();
        send_frame(8'h9D, 16'hBEEF);
        send_frame(8'h9E, 16'hDEAD);
        send_frame(8'h9F, 16'hFFFF);
        send_frame(8'hA0, 16'hFFFF);
        send_frame(8'hA1, 16'h0007); // pat_en=1, len_m1=3 (4B)
        inject_rx_byte(8'h11);
        inject_rx_byte(8'hDE);
        inject_rx_byte(8'hAD);
        inject_rx_byte(8'hBE);
        if (dut.pat_hit !== 1'b0)
            $fatal(1, "P3 premature match before 4th byte");
        inject_rx_byte(8'hEF);
        if (dut.pat_hit !== 1'b1 || dut.pat_match_cnt !== 8'd1)
            $fatal(1, "P3 4-byte match failed");

        // pat_clr priority over simultaneous matching rx_valid
        send_frame(8'hA1, 16'h0001); // 1-byte match mode
        send_frame(8'h9D, 16'h00EF);
        send_frame(8'h9F, 16'h00FF);
        @(negedge clk);
        force dut.pat_clr       = 1'b1;
        force dut.rx_fifo_push  = 1'b1;
        force dut.rx_fifo_wdata = 8'hEF;
        @(posedge clk);
        @(negedge clk);
        release dut.pat_clr;
        release dut.rx_fifo_push;
        release dut.rx_fifo_wdata;
        if (dut.pat_hit !== 1'b0 || dut.pat_match_cnt !== 8'd0 || dut.u_pat_tmr.valid_cnt !== 3'd0)
            $fatal(1, "P3 pat_clr lost race against rx_valid: hit=%b cnt=%0d valid=%0d",
                   dut.pat_hit, dut.pat_match_cnt, dut.u_pat_tmr.valid_cnt);
        $display("PASS: P3 4-byte sliding window + pat_clr priority over simultaneous rx_valid");

        // ============================================================
        // P4: Pattern matcher triggering sram_trace (trig_mode=7) + negative control
        // ============================================================
        reset_dut();
        send_frame(8'h9D, 16'h007E);
        send_frame(8'h9F, 16'h00FF);
        send_frame(8'hA1, 16'h0001); // pat_en=1, pat_trig_en=0 (negative control!)
        send_frame(8'h98, 16'h001D); // arm=1, trig_mode=7 (111<<2 = 0x1C | 1 = 0x1D)
        inject_rx_byte(8'h7E);
        repeat (20) @(posedge clk);
        if (dut.trace_armed !== 1'b1 || dut.trace_done !== 1'b0)
            $fatal(1, "P4 negative control failed: trig_mode=7 fired with pat_trig_en=0!");

        // Now enable pat_trig_en=1 -> must trigger and finish capture
        send_frame(8'hA1, 16'h0021); // pat_en=1, pat_trig_en=1
        repeat (530) @(posedge clk);
        if (dut.trace_done !== 1'b1 || dut.trace_waddr !== 10'd512)
            $fatal(1, "P4 pattern-triggered trace did not finish: done=%b waddr=%0d",
                   dut.trace_done, dut.trace_waddr);
        $display("PASS: P4 pattern matcher -> sram_trace trigger (trig_mode=7) + negative control");

        // ============================================================
        // T1: One-shot 24-bit timer exact cycle count + IRQ + clear
        // ============================================================
        reset_dut();
        send_frame(8'hA2, 16'd20);    // timer_reload = 20
        send_frame(8'hA3, 16'h2300);  // timer_irq_en=1, timer_start=1, timer_en=1
        // Wait until timer_start strobe sets timer_running=1 (inside SPI frame's last bit, already ran a few cycles)
        // Drive directly for exact cycle-count proof
        @(negedge clk);
        force dut.timer_reload = 24'd10;
        force dut.timer_en     = 1'b1;
        force dut.timer_start  = 1'b1;
        @(posedge clk); // loads timer_cnt=10, running=1, done=0
        @(negedge clk);
        release dut.timer_start;
        for (k = 0; k < 10; k = k + 1) begin
            @(posedge clk);
            #1;
            if (dut.timer_done !== 1'b0 || dut.timer_running !== 1'b1)
                $fatal(1, "T1 fired early at step %0d (done=%b run=%b)", k, dut.timer_done, dut.timer_running);
        end
        @(posedge clk); // 11th edge: timer_cnt was 0 -> expires!
        #1;
        if (dut.timer_done !== 1'b1 || dut.timer_running !== 1'b0 || uo_out[1] !== 1'b1)
            $fatal(1, "T1 did not expire cleanly: done=%b run=%b irq=%b",
                   dut.timer_done, dut.timer_running, uo_out[1]);
        release dut.timer_reload;
        release dut.timer_en;

        send_frame(8'h8A, 16'h1800); // read_mode = 011
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        if ((miso_d & 8'h30) !== 8'h10) // timer_running=0, timer_done=1
            $fatal(1, "T1 read_mode=011 expected 0x10 bits, got %02h", miso_d);

        send_frame(8'hA3, 16'h3100); // timer_clr=1
        if (dut.timer_done !== 1'b0 || uo_out[1] !== 1'b0)
            $fatal(1, "T1 timer_clr failed: done=%b irq=%b", dut.timer_done, uo_out[1]);
        $display("PASS: T1 one-shot 24-bit timer exact cycle count + IRQ + read_mode=011[5:4] + clear");

        // ============================================================
        // T2: Zero-reload edge case (no underflow wraparound)
        // ============================================================
        reset_dut();
        @(negedge clk);
        force dut.timer_reload = 24'd0;
        force dut.timer_en     = 1'b1;
        force dut.timer_start  = 1'b1;
        @(posedge clk);
        @(negedge clk);
        release dut.timer_start;
        @(posedge clk);
        #1;
        if (dut.timer_done !== 1'b1 || dut.timer_running !== 1'b0 || dut.u_pat_tmr.timer_cnt !== 24'd0)
            $fatal(1, "T2 zero-reload failed: done=%b run=%b cnt=%06h",
                   dut.timer_done, dut.timer_running, dut.u_pat_tmr.timer_cnt);
        release dut.timer_reload;
        release dut.timer_en;
        $display("PASS: T2 zero-reload edge case (no 0xFFFFFF underflow)");

        // ============================================================
        // T3: Periodic auto-reload mode
        // ============================================================
        reset_dut();
        send_frame(8'hA2, 16'd4);
        send_frame(8'hA3, 16'h0700); // auto_reload=1, start=1, en=1
        repeat (20) @(posedge clk);
        if (dut.timer_done !== 1'b1 || dut.timer_running !== 1'b1)
            $fatal(1, "T3 periodic mode failed: done=%b run=%b", dut.timer_done, dut.timer_running);
        $display("PASS: T3 periodic auto-reload mode stays running");

        // ============================================================
        // T4: Idle / timeout watchdog (timer_rst_on_act=1)
        // ============================================================
        reset_dut();
        send_frame(8'hA2, 16'd40);
        send_frame(8'hA3, 16'h0B00); // rst_on_act=1, start=1, en=1 (SPI tail takes ~10 cycles)
        // Kick watchdog 4 times with rx_valid/tx_act every 15 cycles (< 40)
        for (i = 0; i < 4; i = i + 1) begin
            repeat (15) @(posedge clk);
            if (i[0] == 1'b0) begin
                inject_rx_byte(8'hAA);
            end else begin
                @(negedge clk);
                force dut.tx_byte_done = 1'b1;
                @(posedge clk);
                @(negedge clk);
                release dut.tx_byte_done;
            end
            if (dut.timer_done !== 1'b0)
                $fatal(1, "T4 watchdog fired while being kicked (iter %0d)", i);
        end
        // Stop kicking -> must expire after 40 idle cycles!
        repeat (45) @(posedge clk);
        if (dut.timer_done !== 1'b1 || dut.timer_running !== 1'b0)
            $fatal(1, "T4 watchdog did not expire after idle (done=%b run=%b)",
                   dut.timer_done, dut.timer_running);
        $display("PASS: T4 idle/timeout watchdog (reloaded by rx_valid & tx_act, expired on idle)");

        // ============================================================
        // T5: Timer triggering sram_trace (trig_mode=7, timer_trig_en=1)
        // ============================================================
        reset_dut();
        send_frame(8'h98, 16'h001D); // arm=1, trig_mode=7
        send_frame(8'hA2, 16'd6);
        send_frame(8'hA3, 16'h4300); // timer_trig_en=1, start=1, en=1
        repeat (530) @(posedge clk);
        if (dut.trace_done !== 1'b1 || dut.trace_waddr !== 10'd512)
            $fatal(1, "T5 timer-triggered trace did not finish: done=%b waddr=%0d",
                   dut.trace_done, dut.trace_waddr);
        $display("PASS: T5 protocol timer -> sram_trace trigger (trig_mode=7)");

        // ============================================================
        // D1: dbg_ext_sel (0x9B[7]) readback check
        // ============================================================
        reset_dut();
        send_frame(8'h9D, 16'h0042);
        send_frame(8'h9F, 16'h00FF);
        send_frame(8'hA1, 16'h0001); // pat_en=1, 1B
        inject_rx_byte(8'h42);
        inject_rx_byte(8'h42);
        inject_rx_byte(8'h42);
        send_frame(8'h8A, 16'h3800); // read_mode = 111
        send_frame(8'h9B, 16'h00C0); // dbg_ext_sel=1, read_dbg_not_trace=1
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        if ({miso_d, miso_s} !== 16'h0301) // pat_match_cnt=3, pat_hit=1
            $fatal(1, "D1 dbg_ext_sel expected 0x0301, got %04h", {miso_d, miso_s});
        // Switching dbg_ext_sel=0 restores normal dbg_word (e0_pc=0)
        send_frame(8'h9B, 16'h0040);
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        if ({miso_d, miso_s} !== 16'h0000)
            $fatal(1, "D1 normal dbg_word restore failed: got %04h", {miso_d, miso_s});
        $display("PASS: D1 dbg_ext_sel (0x9B[7]) readback {pat_match_cnt, timer_running, timer_done, pat_hit}");

        $display("PASS: All v1.2 pattern_timer tests passed!");
        $finish;
    end
endmodule
