`timescale 1ns / 1ps

// v0.9 On-Chip 60 MHz Trace Buffer / Logic Analyzer + Internal Loopback Crossbar
//      + Telemetry & Single-Step Verification @ 60 MHz:
//   1) 512x16 sram_trace capture:
//      - 1a: Immediate trigger @ full 60 MHz (trace_div=0), verifies 512-sample toggle & readback (addr 0..511).
//      - 1b: Rising-edge pin trigger (trig_mode=1, trig_pin_sel=2).
//      - 1c: rx_sync_locked trigger (trig_mode=4) via 16-bit sync word 0xA55A.
//      - 1d: line_err trigger (trig_mode=5) via bit-stuff violation.
//   2) Internal loopback crossbar (cmd 0x9A) with external uio_in == 8'h00:
//      - 2a: loop_e1_to_e0 (Engine 1 TX 0xC3 on uio[4] -> Engine 0 RX on uio[4]).
//      - 2b: loop_e0_to_e1 (Engine 0 TX pulse on uio[0] -> Engine 1 WAIT 1,0 mirrors on uio[5]).
//   3) Single-step (dbg_halt / dbg_step) & ALL 8 telemetry words (mux 0..7) + counter clear.
module tb_v09_trace_dbg_xsim;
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

    integer i, b, cyc, toggles;
    reg [7:0]  miso_d, miso_s, miso_c;
    reg [15:0] word, prev_word, dbg_w;
    reg [15:0] sync_pat;
    reg [7:0]  tx_byte;
    reg        prev_bit;
    reg [15:0] pc_before, pc_after;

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

    task reset_chip;
        begin
            ui_in  = 8'h01;
            uio_in = 8'h00;
            rst_n  = 1'b0;
            repeat (10) @(posedge clk);
            rst_n  = 1'b1;
            repeat (10) @(posedge clk);
        end
    endtask

    // Select read_mode=3'b111 (bits 13:11 = 111 -> 0x3800)
    task read_trace_word;
        input  [8:0]  addr;
        output [15:0] val;
        reg [7:0] d, s, c;
        begin
            send_frame(8'h9B, 16'h0000); // read_dbg_not_trace=0
            send_frame(8'h8A, 16'h3800); // read_mode=3'b111
            send_frame(8'h99, {7'd0, addr});
            spi_xfer_24(8'hFF, 16'h0000, d, s, c);
            val = {d, s};
        end
    endtask

    task read_dbg_word;
        input  [2:0]  sel;
        input         halt_bit;
        output [15:0] val;
        reg [7:0] d, s, c;
        begin
            // 0x9B: bit6=1 (dbg), bits5:3=sel, bit1=halt_bit
            send_frame(8'h9B, {9'd0, 1'b1, sel, 1'b0, halt_bit, 1'b0});
            send_frame(8'h8A, 16'h3800); // read_mode=3'b111
            spi_xfer_24(8'hFF, 16'h0000, d, s, c);
            val = {d, s};
        end
    endtask

    initial begin
        // ============================================================
        // TEST 1a: 512-sample 60 MHz trace buffer (immediate trigger)
        // ============================================================
        reset_chip();
        send_frame(8'h96, 16'h0000);
        // Tight toggle on uio_out[0]: SET PINS 1; SET PINS 0; JMP 0
        send_frame(8'h00, 16'hA041);
        send_frame(8'h01, 16'hA040);
        send_frame(8'h02, 16'h0000);
        send_frame(8'h81, 16'h0000); // clk_div=0
        send_frame(8'h80, 16'h0001); // enable Engine 0
        repeat (10) @(posedge clk);

        // Arm trace buffer: trig_mode=0 (immediate), trace_div=0 (full 60 MHz)
        send_frame(8'h98, 16'h0001);
        repeat (530) @(posedge clk);

        // Verify trace status telemetry word (mux 7): trace_done=1 (bit11), waddr=512 (0x200)
        read_dbg_word(3'd7, 1'b0, dbg_w);
        if (dbg_w[11] !== 1'b1 || dbg_w[9:0] !== 10'd512) begin
            $display("FAIL [TEST1a]: trace status dbg_w=0x%04X (expected done=1, waddr=512)", dbg_w);
            $fatal(1);
        end
        // Read back samples 0..63 and sample 511; verify exact 3-cycle toggle period & no X
        toggles = 0;
        read_trace_word(9'd0, prev_word);
        for (i = 1; i < 64; i = i + 1) begin
            read_trace_word(i[8:0], word);
            if (^word === 1'bx) begin
                $display("FAIL [TEST1a]: X in trace sample %0d: 0x%04X", i, word);
                $fatal(1);
            end
            if (word[0] !== prev_word[0]) toggles = toggles + 1;
            prev_word = word;
        end
        read_trace_word(9'd511, word);
        if (^word === 1'bx) begin
            $display("FAIL [TEST1a]: X in trace sample 511: 0x%04X", word);
            $fatal(1);
        end
        // 3 instructions x 2 clks/instr (1 exec + 1 SRAM fetch) = 6-clk period (~21 edges in 64 samples)
        if (toggles < 19 || toggles > 23) begin
            $display("FAIL [TEST1a]: unexpected toggle count (%0d) in 60 MHz trace samples 0..63 (exp ~21 for 6-cyc loop)", toggles);
            $fatal(1);
        end
        $display("PASS [TEST1a]: 60 MHz trace buffer captured 512/512 samples (%0d toggles in 0..63, [511]=0x%04X)",
                 toggles, word);

        // ============================================================
        // TEST 1b: Rising-edge pin trigger (trig_mode=1, trig_pin_sel=2)
        // ============================================================
        uio_in = 8'h00;
        send_frame(8'h98, 16'h0045); // arm=1, trig_mode=1 (bits4:2=001 -> 0x04), trig_pin_sel=2 (bits7:5=010 -> 0x40)
        repeat (15) @(posedge clk);
        read_dbg_word(3'd7, 1'b0, dbg_w);
        if (dbg_w[10] !== 1'b1 || dbg_w[11] !== 1'b0 || dbg_w[9:0] !== 10'd0) begin
            $display("FAIL [TEST1b]: expected armed=1, done=0, waddr=0; got dbg_w=0x%04X", dbg_w);
            $fatal(1);
        end
        // Inject rising edge on uio_in[2]
        @(negedge clk); uio_in = 8'h04;
        repeat (530) @(posedge clk);
        read_dbg_word(3'd7, 1'b0, dbg_w);
        if (dbg_w[11] !== 1'b1 || dbg_w[9:0] !== 10'd512) begin
            $display("FAIL [TEST1b]: rising edge did not complete capture, dbg_w=0x%04X", dbg_w);
            $fatal(1);
        end
        read_trace_word(9'd0, word);
        if (word[10] !== 1'b1) begin
            $display("FAIL [TEST1b]: sample[0] did not capture trigger pin uio_in[2]=1 (got 0x%04X)", word);
            $fatal(1);
        end
        $display("PASS [TEST1b]: trace rising-edge trigger fired cleanly (sample[0]=0x%04X)", word);

        // ============================================================
        // TEST 1c: rx_sync_locked trigger (trig_mode=4)
        // ============================================================
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h4008); // IN 8
        send_frame(8'h01, 16'h0000); // JMP 0
        send_frame(8'h93, 16'hA55A); // 16-bit sync word
        send_frame(8'h95, 16'h006F); // len_m1=15, en=1, reset=1
        send_frame(8'h95, 16'h002F); // release reset
        send_frame(8'h81, 16'h0003); // clk_div=3
        // Arm trace on trig_mode=4 (rx_sync_locked -> bits4:2=100 -> 0x10)
        send_frame(8'h98, 16'h0011);
        send_frame(8'h80, 16'h1041); // en=1, in_pin_sel=1, sync_bypass=1, MSB-first
        repeat (10) @(posedge clk);
        read_dbg_word(3'd7, 1'b0, dbg_w);
        if (dbg_w[10] !== 1'b1 || dbg_w[11] !== 1'b0) begin
            $display("FAIL [TEST1c]: trace should still be armed before sync word, dbg_w=0x%04X", dbg_w);
            $fatal(1);
        end
        sync_pat = 16'hA55A;
        for (b = 15; b >= 0; b = b - 1) begin
            @(negedge clk);
            uio_in[1] = sync_pat[b];
            @(posedge clk);
            while (!dut.u_engine.is_in_op) @(posedge clk);
        end
        repeat (530) @(posedge clk);
        read_dbg_word(3'd7, 1'b0, dbg_w);
        if (dbg_w[11] !== 1'b1) begin
            $display("FAIL [TEST1c]: rx_sync_locked did not trigger trace capture, dbg_w=0x%04X", dbg_w);
            $fatal(1);
        end
        $display("PASS [TEST1c]: trace rx_sync_locked trigger fired cleanly");

        // ============================================================
        // TEST 1d: line_err trigger (trig_mode=5)
        // ============================================================
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h4008); // IN 8
        send_frame(8'h01, 16'h0000); // JMP 0
        send_frame(8'h87, 16'h01B0); // coder_reset=1, bit_stuff_en=1, thresh=5 (1s stuffing)
        send_frame(8'h87, 16'h00B0);
        send_frame(8'h81, 16'h0001);
        send_frame(8'h98, 16'h0015); // arm=1, trig_mode=5 (line_err -> bits4:2=101 -> 0x14)
        uio_in[1] = 1'b1;            // 6+ ones -> bit-stuff violation!
        send_frame(8'h80, 16'h1041);
        repeat (560) @(posedge clk);
        read_dbg_word(3'd7, 1'b0, dbg_w);
        if (dbg_w[11] !== 1'b1) begin
            $display("FAIL [TEST1d]: line_err did not trigger trace capture, dbg_w=0x%04X", dbg_w);
            $fatal(1);
        end
        $display("PASS [TEST1d]: trace line_err trigger fired cleanly");

        // Verify mux6 err_cnt == 1 after line_err, and clears to 0 on dbg_cnt_clear
        read_dbg_word(3'd6, 1'b0, dbg_w);
        if (dbg_w[15:8] !== 8'd1 || dbg_w[1] !== 1'b1) begin
            $display("FAIL [TEST1d2]: mux6 expected err_cnt=1 & line_err=1, got 0x%04X", dbg_w);
            $fatal(1);
        end
        send_frame(8'h9B, 16'h0044); // dbg_cnt_clear=1
        read_dbg_word(3'd6, 1'b0, dbg_w);
        if (dbg_w[15:8] !== 8'd0) begin
            $display("FAIL [TEST1d2]: dbg_cnt_clear did not clear err_cnt, got 0x%04X", dbg_w);
            $fatal(1);
        end
        $display("PASS [TEST1d2]: mux6 err_cnt=1 & dbg_cnt_clear verified");

        // ============================================================
        // TEST 1e: Falling-edge trigger (trig_mode=2) + trace_div=3
        // ============================================================
        reset_chip();
        uio_in = 8'h04; // pin 2 starts high
        repeat (4) @(posedge clk);
        // arm=1, trig_mode=2 (bits4:2=010 -> 0x08), trig_pin=2 (bits7:5=010 -> 0x40), trace_div=3 (0x0300)
        send_frame(8'h98, 16'h0349);
        repeat (10) @(posedge clk);
        read_dbg_word(3'd7, 1'b0, dbg_w);
        if (dbg_w[10] !== 1'b1 || dbg_w[11] !== 1'b0) begin
            $display("FAIL [TEST1e]: expected armed before falling edge, got 0x%04X", dbg_w);
            $fatal(1);
        end
        @(negedge clk); uio_in = 8'h00; // falling edge on pin 2!
        repeat (200) @(posedge clk);
        read_dbg_word(3'd7, 1'b0, dbg_w);
        // At trace_div=3 (4 cyc/sample), after ~200-400 cyc we must still be capturing (<512, not done)
        if (dbg_w[11] !== 1'b0 || dbg_w[9:0] < 10'd20 || dbg_w[9:0] >= 10'd512) begin
            $display("FAIL [TEST1e]: trace_div=3 unexpected progress, dbg_w=0x%04X", dbg_w);
            $fatal(1);
        end
        read_trace_word(9'd0, word);
        if (word[10] !== 1'b0) begin
            $display("FAIL [TEST1e]: sample[0] did not capture falling edge pin2=0 (0x%04X)", word);
            $fatal(1);
        end
        // Stop mid-capture via 0x98[1]=1 (TEST 1f!)
        send_frame(8'h98, 16'h0002);
        read_dbg_word(3'd7, 1'b0, dbg_w);
        if (dbg_w[11] !== 1'b1 || dbg_w[9:0] == 10'd0 || dbg_w[9:0] >= 10'd512) begin
            $display("FAIL [TEST1f]: trace_stop mid-capture failed, dbg_w=0x%04X", dbg_w);
            $fatal(1);
        end
        $display("PASS [TEST1e/1f]: falling-edge trigger + trace_div=3 + mid-capture trace_stop (waddr=%0d)", dbg_w[9:0]);

        // ============================================================
        // TEST 1g: Either-edge trigger (trig_mode=3) & irq_sw trigger (trig_mode=6)
        // ============================================================
        uio_in = 8'h00;
        send_frame(8'h98, 16'h004D); // arm=1, trig_mode=3 (0x0C), trig_pin=2 (0x40)
        repeat (10) @(posedge clk);
        @(negedge clk); uio_in = 8'h04;
        repeat (530) @(posedge clk);
        read_dbg_word(3'd7, 1'b0, dbg_w);
        if (dbg_w[11] !== 1'b1 || dbg_w[9:0] !== 10'd512) begin
            $display("FAIL [TEST1g1]: either-edge trigger failed, dbg_w=0x%04X", dbg_w);
            $fatal(1);
        end
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'hE001); // IRQ set (irq_sw <= 1)
        send_frame(8'h01, 16'h0001); // JMP 1
        send_frame(8'h81, 16'h0000);
        send_frame(8'h98, 16'h0019); // arm=1, trig_mode=6 (bits4:2=110 -> 0x18)
        repeat (10) @(posedge clk);
        read_dbg_word(3'd7, 1'b0, dbg_w);
        if (dbg_w[10] !== 1'b1 || dbg_w[11] !== 1'b0) begin
            $display("FAIL [TEST1g2]: trace triggered before irq_sw, dbg_w=0x%04X", dbg_w);
            $fatal(1);
        end
        send_frame(8'h80, 16'h0001); // enable E0 -> executes IRQ -> fires trace!
        repeat (530) @(posedge clk);
        read_dbg_word(3'd7, 1'b0, dbg_w);
        if (dbg_w[11] !== 1'b1 || dbg_w[9:0] !== 10'd512) begin
            $display("FAIL [TEST1g2]: irq_sw trigger did not complete, dbg_w=0x%04X", dbg_w);
            $fatal(1);
        end
        $display("PASS [TEST1g]: either-edge (mode 3) and irq_sw (mode 6) trace triggers verified");

        // ============================================================
        // TEST 2a: Internal loopback e1 -> e0 (zero external wires!)
        // ============================================================
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h2084); // 0: WAIT 1, 4 (wait for start bit 1 on uio[4])
        send_frame(8'h01, 16'h4008); // 1: IN 8
        send_frame(8'h02, 16'h8000); // 2: PUSH
        send_frame(8'h03, 16'h0003); // 3: JMP 3
        send_frame(8'h96, 16'h0001);
        send_frame(8'h00, 16'hA070); // 0x80: SET PINDIRS, 0x10
        send_frame(8'h01, 16'hA050); // 0x81: SET PINS, 0x10 (start bit = 1)
        send_frame(8'h02, 16'h6008); // 0x82: OUT 8 (0xC3 MSB-first)
        send_frame(8'h03, 16'h0003); // 0x83: JMP 3
        send_frame(8'h96, 16'h0000);

        uio_in = 8'h00;
        send_frame(8'h9A, 16'h0084); // loop_e1_to_e0=1, mask=0x10
        send_frame(8'h81, 16'h0007); // E0 clk_div=7 (8 cyc/bit)
        send_frame(8'h8D, 16'h0007); // E1 clk_div=7 (8 cyc/bit)
        send_frame(8'h8C, 16'h2004); // E1 reset=1, out_pin_sel=4
        send_frame(8'h8B, 16'h8000); // E1 start_pc=0x80
        send_frame(8'h8C, 16'h0004); // release E1 reset
        send_frame(8'h8E, 16'hC310); // load E1 tx=0xC3 AFTER reset, mask=0x10
        send_frame(8'h9B, 16'h0004); // clear counters
        send_frame(8'h80, 16'h1101); // E0: sync_bypass=1, in_pin_sel=4, en=1
        send_frame(8'h8B, 16'h8040); // E1: en=1
        repeat (160) @(posedge clk);

        send_frame(8'h8A, 16'h0000); // read_mode=000
        spi_xfer_24(8'h86, 16'h0000, miso_d, miso_s, miso_c);
        if (miso_d !== 8'hC3) begin
            $display("FAIL [TEST2a]: internal loopback e1->e0 got 0x%02X (expected 0xC3)", miso_d);
            $fatal(1);
        end
        read_dbg_word(3'd5, 1'b0, dbg_w);
        if (dbg_w !== 16'd1) begin
            $display("FAIL [TEST2a]: rx_byte_cnt got %0d (expected 1)", dbg_w);
            $fatal(1);
        end
        $display("PASS [TEST2a]: internal loopback e1->e0 transferred 0xC3 with zero external wires (rx_byte_cnt=1)");

        // ============================================================
        // TEST 2b: Internal loopback e0 -> e1 (zero external wires!)
        // ============================================================
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'hA041); // E0: SET PINS, 1 (uio[0]=1)
        send_frame(8'h01, 16'h0001); // JMP 1
        send_frame(8'h96, 16'h0001);
        send_frame(8'h00, 16'hA060 | 16'h0010); // E1: SET PINDIRS, 0x10 (uio[4] out)
        send_frame(8'h01, 16'h2080); // E1: WAIT 1, 0 (waits on looped uio[0]!)
        send_frame(8'h02, 16'hA050); // E1: SET PINS, 0x10 (asserts uio[4]=1!)
        send_frame(8'h03, 16'h0003); // JMP 3
        send_frame(8'h96, 16'h0000);

        uio_in = 8'h00;
        send_frame(8'h9A, 16'h000A); // loop_e0_to_e1=1 (bit1), mask=0x01 (bits10:3 -> 0x0008)
        send_frame(8'h81, 16'h0000);
        send_frame(8'h8D, 16'h0000);
        send_frame(8'h8E, 16'h0010); // E1 owns uio[4]
        send_frame(8'h8C, 16'h2000);
        send_frame(8'h8B, 16'h8000);
        send_frame(8'h8C, 16'h0000);
        send_frame(8'h8B, 16'h8040); // enable E1 first (should block at WAIT 1, 0!)
        repeat (15) @(posedge clk);
        if (uio_out[4] !== 1'b0) begin
            $display("FAIL [TEST2b]: E1 fired before E0 asserted loopback pin 0");
            $fatal(1);
        end
        send_frame(8'h80, 16'h0001); // enable E0 -> asserts uio[0]=1 -> looped to E1!
        repeat (20) @(posedge clk);
        if (uio_out[4] !== 1'b1 || uio_oe[4] !== 1'b1) begin
            $display("FAIL [TEST2b]: E1 did not see E0 loopback on uio[0] (uio_out[4]=%b oe=%b)", uio_out[4], uio_oe[4]);
            $fatal(1);
        end
        $display("PASS [TEST2b]: internal loopback e0->e1 triggered Engine 1 cleanly with zero external wires");

        // ============================================================
        // TEST 2c: Internal self-loopback e0->e0 + mixed e0/e1 loopback
        // ============================================================
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'hA041); // 0: SET PINS, 0x01 (uio[0]=1)
        send_frame(8'h01, 16'h2080); // 1: WAIT 1, 0 (reads own uio_out[0]!)
        send_frame(8'h02, 16'h2084); // 2: WAIT 1, 4 (reads eng1_uio_out[4]!)
        send_frame(8'h03, 16'hA043); // 3: SET PINS, 0x03 (sets uio[1]=1)
        send_frame(8'h04, 16'h0004); // 4: JMP 4
        send_frame(8'h96, 16'h0001);
        send_frame(8'h00, 16'hA070); // 0x80: SET PINDIRS, 0x10
        send_frame(8'h01, 16'hA050); // 0x81: SET PINS, 0x10 (uio[4]=1)
        send_frame(8'h02, 16'h0002); // 0x82: JMP 2
        send_frame(8'h96, 16'h0000);

        uio_in = 8'h00; // external pins all zero!
        // 0x9A: loop_e0_to_e0=1 (bit0), loop_e1_to_e0=1 (bit2), mask=0x11 (bits10:3 -> 0x0088)
        send_frame(8'h9A, 16'h008D);
        send_frame(8'h81, 16'h0000);
        send_frame(8'h8D, 16'h0000);
        send_frame(8'h8E, 16'h0010); // eng1 owns pin 4; pin 0 owned by eng0
        send_frame(8'h8C, 16'h2000);
        send_frame(8'h8B, 16'h8000);
        send_frame(8'h8C, 16'h0000);
        send_frame(8'h80, 16'h1001); // E0 enabled (sync_bypass=1) -> blocks at WAIT 1,4!
        repeat (15) @(posedge clk);
        if (uio_out[1] !== 1'b0) begin
            $display("FAIL [TEST2c]: E0 passed WAIT 1,4 before E1 fired");
            $fatal(1);
        end
        send_frame(8'h8B, 16'h8040); // enable E1 -> asserts uio[4]=1 -> E0 finishes & sets uio[1]=1!
        repeat (15) @(posedge clk);
        if (uio_out[1] !== 1'b1) begin
            $display("FAIL [TEST2c]: mixed e0->e0 + e1->e0 loopback failed (uio_out=%h)", uio_out);
            $fatal(1);
        end
        $display("PASS [TEST2c]: simultaneous e0->e0 (pin 0) + e1->e0 (pin 4) loopback verified");

        // ============================================================
        // TEST 3: Single-step (dbg_halt / dbg_step) & ALL 8 telemetry muxes
        // ============================================================
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'hA015); // 0: SET X, 0x15
        send_frame(8'h01, 16'hA02A); // 1: SET Y, 0x0A
        send_frame(8'h02, 16'hA083); // 2: SET PAGE, 3
        send_frame(8'h03, 16'hA045); // 3: SET PINS, 0x05
        send_frame(8'h04, 16'h6008); // 4: OUT 8
        send_frame(8'h05, 16'h0005); // 5: JMP 5
        send_frame(8'h96, 16'h0001);
        send_frame(8'h00, 16'hA001); // 0x80: SET X, 1
        send_frame(8'h01, 16'hA002); // 0x81: SET X, 2
        send_frame(8'h02, 16'h0002); // 0x82: JMP 2
        send_frame(8'h96, 16'h0000);
        send_frame(8'h81, 16'h0000); // clk_div=0
        send_frame(8'h8D, 16'h0000); // E1 clk_div=0
        send_frame(8'h8C, 16'h2000); // E1 reset -> aux_pc=0x80
        send_frame(8'h8B, 16'h8000);
        send_frame(8'h8C, 16'h0000);
        send_frame(8'h82, 16'h005A); // legacy tx_data = 0x5A
        send_frame(8'h9B, 16'h0046); // dbg_halt=1, dbg_cnt_clear=1, read_dbg_not_trace=1
        send_frame(8'h80, 16'h0001); // enable E0 while halted -> MUST stay at PC=0!
        send_frame(8'h8B, 16'h8040); // enable E1 while halted -> MUST stay at PC=0x80!
        repeat (30) @(posedge clk);

        read_dbg_word(3'd0, 1'b1, pc_before);
        read_dbg_word(3'd1, 1'b1, dbg_w);
        repeat (20) @(posedge clk);
        read_dbg_word(3'd0, 1'b1, pc_after);
        if (pc_before !== 16'd0 || pc_after !== 16'd0 || dbg_w !== 16'h0080) begin
            $display("FAIL [TEST3a]: dbg_halt failed (e0 before=%0d after=%0d, aux=0x%04X)", pc_before, pc_after, dbg_w);
            $fatal(1);
        end
        // Step 4 instructions one clock at a time (e0_instr_ready is already high since SRAM stays active!)
        for (i = 0; i < 4; i = i + 1) begin
            send_frame(8'h9B, 16'h0043); // dbg_step=1, dbg_halt=1, read_dbg_not_trace=1
            repeat (4) @(posedge clk);
        end
        read_dbg_word(3'd0, 1'b1, dbg_w);
        if (dbg_w !== 16'd4) begin $display("FAIL [TEST3b]: mux0 e0_pc=%0d (exp 4)", dbg_w); $fatal(1); end
        read_dbg_word(3'd1, 1'b1, dbg_w);
        if (dbg_w <= 16'h0080) begin $display("FAIL [TEST3b2]: mux1 aux_pc did not advance on step (0x%04X)", dbg_w); $fatal(1); end
        read_dbg_word(3'd2, 1'b1, dbg_w);
        if (dbg_w !== 16'h150A) begin $display("FAIL [TEST3c]: mux2 {X,Y}=0x%04X (exp 0x150A)", dbg_w); $fatal(1); end
        read_dbg_word(3'd3, 1'b1, dbg_w);
        if (dbg_w[15:8] !== 8'h5A) begin $display("FAIL [TEST3d]: mux3 OSR=0x%02X (exp 0x5A)", dbg_w[15:8]); $fatal(1); end
        // Verify mux6 dbg_se0 bit [3] tracks live SE0 (uio_in[1:0]==00 -> SE0=1; uio_in[0]=1 -> SE0=0)
        uio_in = 8'h00;
        repeat (6) @(posedge clk);
        read_dbg_word(3'd6, 1'b1, dbg_w);
        if (dbg_w[7:4] !== 4'd3 || dbg_w[3] !== 1'b1 || dbg_w[0] !== 1'b1) begin
            $display("FAIL [TEST3e]: mux6 flags=0x%04X (exp page=3, se0=1, halt=1)", dbg_w);
            $fatal(1);
        end
        uio_in = 8'h01;
        repeat (6) @(posedge clk);
        read_dbg_word(3'd6, 1'b1, dbg_w);
        if (dbg_w[3] !== 1'b0) begin
            $display("FAIL [TEST3e2]: mux6 se0 stayed 1 when uio_in=0x01 (0x%04X)", dbg_w);
            $fatal(1);
        end
        // Step 8 more cycles to shift out 1 full byte on OUT 8 -> verify tx_byte_cnt==1
        for (i = 0; i < 8; i = i + 1) begin
            send_frame(8'h9B, 16'h0043);
            repeat (4) @(posedge clk);
        end
        read_dbg_word(3'd4, 1'b1, dbg_w);
        if (dbg_w !== 16'd1) begin $display("FAIL [TEST3f]: mux4 tx_byte_cnt=%0d (exp 1)", dbg_w); $fatal(1); end
        // Read mux 1 (aux_pc) & verify counter clear works
        read_dbg_word(3'd1, 1'b1, dbg_w);
        send_frame(8'h9B, 16'h0046); // dbg_cnt_clear=1, dbg_halt=1
        read_dbg_word(3'd4, 1'b1, dbg_w);
        if (dbg_w !== 16'd0) begin $display("FAIL [TEST3g]: dbg_cnt_clear failed, tx_byte_cnt=%0d", dbg_w); $fatal(1); end
        $display("PASS [TEST3]: dbg_halt/dbg_step single-step + all 8 telemetry muxes + counter clear verified");

        $display("ALL PASS: tb_v09_trace_dbg_xsim");
        $finish;
    end
endmodule
