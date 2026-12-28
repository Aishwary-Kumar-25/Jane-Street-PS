`timescale 1ns / 1ps

// v0.8 Extended Protocol Primitives verification @ 60 MHz:
//   1) CAN 2.0 bidirectional 0/1 bit-stuffing (0x97[0]=1, stuff_thresh=5, NRZ, MSB-first):
//      - Triggers 0-stuffing, 1-stuffing, AND chained stuffed-bit-starts-next-run!
//      - Verifies CAN CRC-15 (poly 0x4599, init 0x0000) covers payload ONLY (excludes stuffed bits).
//      - Loops stuffed wire bitstream into RX (uio_in[1]) -> exact 4-byte recovery + line_err==0.
//      - Injects CAN stuff violation (6th consecutive 0) -> verifies line_err==1.
//   2) USB SE0 detection (WAIT SE0, WAIT !SE0, JMP SE0, JMP !SE0) on in_pin_sel=2 (uio_in[3:2]).
//   3) 3-sample majority-vote glitch filter (0x97[1]=1, sync_bypass=0):
//      - Rejects 1-cycle high & low glitches; passes 3-cycle pulses cleanly.
//      - Control check with glitch_filter_en=0 confirms a 1-cycle pulse passes the 2-FF sync.
//   4) JMP Y-- (OP_JMPY = 3'b110) nested loops in BOTH Engine 0 (12 pulses) & Engine 1 (5 pulses).
module tb_v08_proto_xsim;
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

    integer i, b, cyc, errs;
    integer tx_bit_cnt, exp_wire_len, p_cnt, e1_cnt;
    reg [7:0]  miso_d, miso_s, miso_c;
    reg [7:0]  can_bytes [0:3];
    reg        exp_wire [0:63];
    reg        got_wire [0:63];
    reg [14:0] can_exp_crc;
    reg [14:0] can_got_crc;
    reg [7:0]  rx_bytes [0:3];
    reg        last_bit;
    integer    run_len;
    reg        prev_p, prev_e1;
    reg        cap_tx_en;
    reg        feed_rx_en;
    reg        cnt_pulses_en;

    always @(posedge clk) begin
        if (cap_tx_en && dut.u_engine.is_out_op) begin
            #1;
            if (tx_bit_cnt < 64)
                got_wire[tx_bit_cnt] = uio_out[0];
            tx_bit_cnt = tx_bit_cnt + 1;
        end
        if (feed_rx_en && dut.u_engine.is_in_op) begin
            b = b + 1;
            if (b < exp_wire_len)
                uio_in[1] <= exp_wire[b];
        end
        if (cnt_pulses_en) begin
            #1;
            if (uio_out[0] && !prev_p) p_cnt = p_cnt + 1;
            if (uio_out[4] && uio_oe[4] && !prev_e1) e1_cnt = e1_cnt + 1;
            prev_p  = uio_out[0];
            prev_e1 = uio_out[4] & uio_oe[4];
        end
    end

    function [14:0] can_crc15_step;
        input [14:0] c;
        input        bit_in;
        reg fb;
        begin
            fb = c[14] ^ bit_in;
            can_crc15_step = {c[13:0], 1'b0} ^ (fb ? 15'h4599 : 15'h0000);
        end
    endfunction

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

    // Build expected CAN 2.0 stuffed wire bitstream and CAN CRC-15
    task build_can_golden;
        reg cur_b;
        begin
            exp_wire_len = 0;
            can_exp_crc  = 15'd0;
            run_len      = 0;
            last_bit     = 1'b0;
            for (i = 0; i < 4; i = i + 1) begin
                for (b = 7; b >= 0; b = b - 1) begin
                    cur_b = can_bytes[i][b];
                    can_exp_crc = can_crc15_step(can_exp_crc, cur_b);
                    if (run_len == 5) begin
                        exp_wire[exp_wire_len] = ~last_bit;
                        exp_wire_len = exp_wire_len + 1;
                        last_bit = ~last_bit;
                        run_len  = 1;
                    end
                    exp_wire[exp_wire_len] = cur_b;
                    exp_wire_len = exp_wire_len + 1;
                    if (run_len != 0 && cur_b == last_bit)
                        run_len = run_len + 1;
                    else
                        run_len = 1;
                    last_bit = cur_b;
                end
            end
        end
    endtask

    initial begin
        errs = 0;
        cap_tx_en = 1'b0;
        feed_rx_en = 1'b0;
        cnt_pulses_en = 1'b0;
        tx_bit_cnt = 0;
        b = 0;
        can_bytes[0] = 8'h07; // 00000 -> stuff 1, then 111 (run=4)
        can_bytes[1] = 8'hC0; // 1 (run=5 -> stuff 0!), 1, 00000 (stuff 1!), 0 (run=1)
        can_bytes[2] = 8'h00; // 0000 (run=5 -> stuff 1!), 0000 (run=4)
        can_bytes[3] = 8'hFF; // 11111 (stuff 0!), 111 (run=3)
        build_can_golden();
        $display("[TEST1] CAN golden stuffed length = %0d bits (32 payload + %0d stuffed), CRC-15 = 0x%04X",
                 exp_wire_len, exp_wire_len - 32, can_exp_crc);
        if (exp_wire_len != 37) begin
            $display("FAIL: unexpected CAN stuffed length %0d (expected 37)", exp_wire_len);
            $fatal(1);
        end

        // ============================================================
        // TEST 1a: CAN 2.0 bidirectional bit-stuffing TX + CRC-15
        // ============================================================
        reset_chip();
        // IMEM program: PULL; OUT 8; PULL; OUT 8; PULL; OUT 8; PULL; OUT 8; JMP 8
        send_frame(8'h96, 16'h0000); // bank 0
        send_frame(8'h00, 16'h8080); // 0: PULL
        send_frame(8'h01, 16'h6008); // 1: OUT 8
        send_frame(8'h02, 16'h8080); // 2: PULL
        send_frame(8'h03, 16'h6008); // 3: OUT 8
        send_frame(8'h04, 16'h8080); // 4: PULL
        send_frame(8'h05, 16'h6008); // 5: OUT 8
        send_frame(8'h06, 16'h8080); // 6: PULL
        send_frame(8'h07, 16'h6008); // 7: OUT 8
        send_frame(8'h08, 16'h0008); // 8: JMP 8

        // Preload 4 bytes into TX FIFO
        for (i = 0; i < 4; i = i + 1)
            send_frame(8'h83, {8'd0, can_bytes[i]});

        // CRC-15 poly 0x4599, width 15 (m1=14), MSB-first, crc_en=1, read_mode=001
        send_frame(8'h88, 16'h4599);
        send_frame(8'h89, 16'h0000);
        send_frame(8'h8A, 16'h084E); // read_mode=001 (bit11), crc_en=1 (bit6), width_m1=14 (0x0E)
        // 0x97: stuff_bidir=1 (bit0)
        send_frame(8'h97, 16'h0001);
        // 0x87: NRZ (00), bit_stuff_en=1 (bit4), stuff_thresh=5 (bits7:5=101 -> 0xA0),
        //       coder_reset=1 (bit8), crc_tx_en=1 (bit10), crc_init_strobe=1 (bit12), init_ones=0
        send_frame(8'h87, 16'h15B0); // reset coder + init CRC to 0
        send_frame(8'h87, 16'h04B0); // release coder_reset + init strobe
        send_frame(8'h8B, 16'h0008); // cnt_reset=1
        send_frame(8'h8B, 16'h0000);
        send_frame(8'h81, 16'h0003); // clk_div = 3 (4 cycles/tick)
        tx_bit_cnt = 0;
        cap_tx_en  = 1'b1;
        // Enable engine: out_pin_sel=0, in_pin_sel=1, sync_bypass=1, shift_lsb=0 (MSB-first)
        send_frame(8'h80, 16'h1041);

        cyc = 0;
        while (tx_bit_cnt < exp_wire_len && cyc < 500) begin
            @(posedge clk);
            cyc = cyc + 1;
        end
        cap_tx_en = 1'b0;
        send_frame(8'h80, 16'h1040); // pause engine

        if (tx_bit_cnt != exp_wire_len) begin
            $display("FAIL [TEST1a]: captured %0d TX wire bits, expected %0d", tx_bit_cnt, exp_wire_len);
            $fatal(1);
        end
        for (i = 0; i < exp_wire_len; i = i + 1) begin
            if (got_wire[i] !== exp_wire[i]) begin
                $display("FAIL [TEST1a]: wire bit %0d got %b exp %b", i, got_wire[i], exp_wire[i]);
                errs = errs + 1;
            end
        end
        // Read CRC-15 via SPI read_mode=001
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        can_got_crc = {miso_d[6:0], miso_s};
        if (can_got_crc !== can_exp_crc) begin
            $display("FAIL [TEST1a]: CAN CRC-15 got 0x%04X exp 0x%04X", can_got_crc, can_exp_crc);
            $fatal(1);
        end
        if (errs != 0) $fatal(1);
        $display("PASS [TEST1a]: CAN bidir TX stuffed 37/37 bits (incl. chained stuff!) + CRC-15 0x%04X", can_got_crc);

        // ============================================================
        // TEST 1b: CAN 2.0 bidirectional RX unstuffing + violation check
        // ============================================================
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h4008); // 0: IN 8
        send_frame(8'h01, 16'h8000); // 1: PUSH
        send_frame(8'h02, 16'h4008); // 2: IN 8
        send_frame(8'h03, 16'h8000); // 3: PUSH
        send_frame(8'h04, 16'h4008); // 4: IN 8
        send_frame(8'h05, 16'h8000); // 5: PUSH
        send_frame(8'h06, 16'h4008); // 6: IN 8
        send_frame(8'h07, 16'h8000); // 7: PUSH
        send_frame(8'h08, 16'h0008); // 8: JMP 8

        send_frame(8'h88, 16'h4599);
        send_frame(8'h89, 16'h0000);
        send_frame(8'h8A, 16'h084E); // read_mode=001, crc_en=1, width_m1=14
        send_frame(8'h97, 16'h0001); // stuff_bidir=1
        send_frame(8'h87, 16'h19B0); // coder_reset=1, crc_rx_en=1, bit_stuff_en=1, thresh=5, init=0
        send_frame(8'h87, 16'h08B0); // release coder_reset
        send_frame(8'h81, 16'h0003); // clk_div = 3
        b = 0;
        uio_in[1] = exp_wire[0];
        feed_rx_en = 1'b1;
        send_frame(8'h80, 16'h1041); // en=1, in_pin_sel=1, sync_bypass=1, MSB-first

        cyc = 0;
        while (b < exp_wire_len && cyc < 500) begin
            @(posedge clk);
            cyc = cyc + 1;
        end
        feed_rx_en = 1'b0;
        repeat (20) @(posedge clk);
        send_frame(8'h80, 16'h1040); // pause

        // Check line_err == 0 via read_mode=011
        send_frame(8'h8A, 16'h184E); // read_mode=011
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        if (miso_d[0] !== 1'b0) begin
            $display("FAIL [TEST1b]: unexpected line_err=1 on valid CAN stuffed stream");
            $fatal(1);
        end
        // Check RX CRC-15 via read_mode=001
        send_frame(8'h8A, 16'h084E);
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        can_got_crc = {miso_d[6:0], miso_s};
        if (can_got_crc !== can_exp_crc) begin
            $display("FAIL [TEST1b]: CAN RX CRC-15 got 0x%04X exp 0x%04X", can_got_crc, can_exp_crc);
            $fatal(1);
        end
        // Drain 4 bytes from RX FIFO via read_mode=000
        send_frame(8'h8A, 16'h004E);
        for (i = 0; i < 4; i = i + 1) begin
            spi_xfer_24(8'h86, 16'h0000, miso_d, miso_s, miso_c);
            rx_bytes[i] = miso_d;
            if (rx_bytes[i] !== can_bytes[i]) begin
                $display("FAIL [TEST1b]: RX byte %0d got 0x%02X exp 0x%02X", i, rx_bytes[i], can_bytes[i]);
                $fatal(1);
            end
        end
        $display("PASS [TEST1b]: CAN bidir RX recovered 4/4 bytes, CRC-15 0x%04X, line_err=0", can_got_crc);

        // TEST 1c: Inject CAN bit-stuff violation (6 consecutive zeros) -> line_err=1
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h4008); // IN 8
        send_frame(8'h01, 16'h0001); // JMP 1
        send_frame(8'h97, 16'h0001); // stuff_bidir=1
        send_frame(8'h87, 16'h01B0); // coder_reset=1, bit_stuff_en=1, thresh=5
        send_frame(8'h87, 16'h00B0);
        send_frame(8'h81, 16'h0001);
        uio_in[1] = 1'b0;
        send_frame(8'h80, 16'h1041); // sync_bypass=1, in_pin_sel=1
        repeat (40) @(posedge clk);
        send_frame(8'h8A, 16'h1800); // read_mode=011
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        if (miso_d[0] !== 1'b1) begin
            $display("FAIL [TEST1c]: CAN stuff violation (6 zeros) did NOT set line_err=1");
            $fatal(1);
        end
        $display("PASS [TEST1c]: CAN stuff violation (6 zeros) properly flagged line_err=1");

        // TEST 1d: Inject CAN bit-stuff violation (6 consecutive ones) -> line_err=1
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h4008); // IN 8
        send_frame(8'h01, 16'h0001); // JMP 1
        send_frame(8'h97, 16'h0001); // stuff_bidir=1
        send_frame(8'h87, 16'h01B0); // coder_reset=1, bit_stuff_en=1, thresh=5
        send_frame(8'h87, 16'h00B0);
        send_frame(8'h81, 16'h0001);
        uio_in[1] = 1'b1;
        send_frame(8'h80, 16'h1041); // sync_bypass=1, in_pin_sel=1
        repeat (40) @(posedge clk);
        send_frame(8'h8A, 16'h1800); // read_mode=011
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        if (miso_d[0] !== 1'b1) begin
            $display("FAIL [TEST1d]: CAN stuff violation (6 ones) did NOT set line_err=1");
            $fatal(1);
        end
        $display("PASS [TEST1d]: CAN stuff violation (6 ones) properly flagged line_err=1");

        // TEST 1e: CAN bidir stuffing right on byte boundaries (0xE0 ends w/ 5 zeros, 0x1F ends w/ 5 ones)
        can_bytes[0] = 8'hE0; // 111_00000 (run=5 zeros at byte 0->1 boundary!)
        can_bytes[1] = 8'h1F; // stuff 1, 000_11111 (run=5 ones at byte 1->2 boundary!)
        can_bytes[2] = 8'hAA; // stuff 0, 10101010
        can_bytes[3] = 8'h55; // 01010101
        build_can_golden();
        if (exp_wire_len != 34) begin
            $display("FAIL [TEST1e]: expected 34 wire bits (32+2 boundary stuffs), got %0d", exp_wire_len);
            $fatal(1);
        end
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h8080); // PULL
        send_frame(8'h01, 16'h6008); // OUT 8
        send_frame(8'h02, 16'h8080);
        send_frame(8'h03, 16'h6008);
        send_frame(8'h04, 16'h8080);
        send_frame(8'h05, 16'h6008);
        send_frame(8'h06, 16'h8080);
        send_frame(8'h07, 16'h6008);
        send_frame(8'h08, 16'h0008);
        for (i = 0; i < 4; i = i + 1)
            send_frame(8'h83, {8'd0, can_bytes[i]});
        send_frame(8'h88, 16'h4599);
        send_frame(8'h89, 16'h0000);
        send_frame(8'h8A, 16'h084E);
        send_frame(8'h97, 16'h0001);
        send_frame(8'h87, 16'h15B0);
        send_frame(8'h87, 16'h04B0);
        send_frame(8'h81, 16'h0003);
        tx_bit_cnt = 0;
        cap_tx_en  = 1'b1;
        send_frame(8'h80, 16'h1041);
        cyc = 0;
        while (tx_bit_cnt < exp_wire_len && cyc < 500) begin
            @(posedge clk);
            cyc = cyc + 1;
        end
        cap_tx_en = 1'b0;
        send_frame(8'h80, 16'h1040);
        for (i = 0; i < exp_wire_len; i = i + 1) begin
            if (got_wire[i] !== exp_wire[i]) begin
                $display("FAIL [TEST1e]: boundary wire bit %0d got %b exp %b", i, got_wire[i], exp_wire[i]);
                $fatal(1);
            end
        end
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        can_got_crc = {miso_d[6:0], miso_s};
        if (can_got_crc !== can_exp_crc) begin
            $display("FAIL [TEST1e]: boundary CRC-15 got 0x%04X exp 0x%04X", can_got_crc, can_exp_crc);
            $fatal(1);
        end
        $display("PASS [TEST1e]: CAN bidir byte-boundary stuffing (34/34 bits) + CRC-15 0x%04X", can_got_crc);

        // ============================================================
        // TEST 2: USB SE0 detection (WAIT SE0, WAIT !SE0, JMP SE0, JMP !SE0)
        // ============================================================
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h20C0); // 0: WAIT SE0
        send_frame(8'h01, 16'hA041); // 1: SET PINS, 0x01
        send_frame(8'h02, 16'h2040); // 2: WAIT !SE0
        send_frame(8'h03, 16'hA042); // 3: SET PINS, 0x02
        send_frame(8'h04, 16'hC044); // 4: JMP !SE0, 4 (spin while !SE0)
        send_frame(8'h05, 16'hA044); // 5: SET PINS, 0x04 (saw SE0)
        send_frame(8'h06, 16'hC086); // 6: JMP SE0, 6 (spin while SE0)
        send_frame(8'h07, 16'hA048); // 7: SET PINS, 0x08 (saw !SE0)
        send_frame(8'h08, 16'h0008); // 8: JMP 8

        send_frame(8'h81, 16'h0000); // clk_div = 0
        uio_in[3:2] = 2'b01;         // USB J state (!SE0)
        // in_pin_sel = 2 (bits 8:6 = 010 -> 0x0080), sync_bypass=1 (0x1000), en=1
        send_frame(8'h80, 16'h1081);
        repeat (10) @(posedge clk);
        if (uio_out[3:0] !== 4'h0) begin $display("FAIL [TEST2]: WAIT SE0 triggered on J (01)"); $fatal(1); end
        uio_in[3:2] = 2'b10; // K state (!SE0)
        repeat (10) @(posedge clk);
        if (uio_out[3:0] !== 4'h0) begin $display("FAIL [TEST2]: WAIT SE0 triggered on K (10)"); $fatal(1); end
        uio_in[3:2] = 2'b11; // SE1 (!SE0)
        repeat (10) @(posedge clk);
        if (uio_out[3:0] !== 4'h0) begin $display("FAIL [TEST2]: WAIT SE0 triggered on SE1 (11)"); $fatal(1); end
        uio_in[3:2] = 2'b00; // SE0!
        repeat (10) @(posedge clk);
        if (uio_out[3:0] !== 4'h1) begin $display("FAIL [TEST2]: WAIT SE0 failed, uio_out=%h", uio_out[3:0]); $fatal(1); end
        uio_in[3:2] = 2'b01; // Back to J -> WAIT !SE0 passes, enters JMP !SE0 spin
        repeat (10) @(posedge clk);
        if (uio_out[3:0] !== 4'h2) begin $display("FAIL [TEST2]: WAIT !SE0 / JMP !SE0 failed, uio_out=%h", uio_out[3:0]); $fatal(1); end
        uio_in[3:2] = 2'b00; // SE0 -> exits JMP !SE0, sets 0x4, enters JMP SE0 spin
        repeat (10) @(posedge clk);
        if (uio_out[3:0] !== 4'h4) begin $display("FAIL [TEST2]: JMP SE0 entry failed, uio_out=%h", uio_out[3:0]); $fatal(1); end
        uio_in[3:2] = 2'b10; // K -> exits JMP SE0, sets 0x8
        repeat (10) @(posedge clk);
        if (uio_out[3:0] !== 4'h8) begin $display("FAIL [TEST2]: JMP SE0 exit failed, uio_out=%h", uio_out[3:0]); $fatal(1); end
        $display("PASS [TEST2]: USB SE0 detection (WAIT SE0/!SE0 + JMP SE0/!SE0) verified on J/K/SE1/SE0");

        // ============================================================
        // TEST 3: 3-sample majority-vote glitch filter (0x97[1]=1)
        // ============================================================
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h2081); // 0: WAIT 1, 1
        send_frame(8'h01, 16'hA041); // 1: SET PINS, 0x01 (sticky latch)
        send_frame(8'h02, 16'h0002); // 2: JMP 2

        send_frame(8'h81, 16'h0000); // clk_div = 0
        send_frame(8'h97, 16'h0002); // glitch_filter_en=1
        // sync_bypass=0 (use 2-FF + majority voter), in_pin_sel=1 (0x0040), en=1
        send_frame(8'h80, 16'h0041);
        repeat (8) @(posedge clk);

        // Inject 1-cycle high spike -> MUST be rejected!
        @(negedge clk); uio_in[1] = 1'b1;
        @(negedge clk); uio_in[1] = 1'b0;
        repeat (12) @(posedge clk);
        if (uio_out[0] !== 1'b0) begin
            $display("FAIL [TEST3a]: 1-cycle high glitch was NOT rejected!");
            $fatal(1);
        end
        // Inject true 2-cycle high pulse (0->1->1->0) -> MUST pass majority voter!
        @(negedge clk); uio_in[1] = 1'b1;
        @(negedge clk); uio_in[1] = 1'b1;
        @(negedge clk); uio_in[1] = 1'b0;
        repeat (12) @(posedge clk);
        if (uio_out[0] !== 1'b1) begin
            $display("FAIL [TEST3b]: valid 2-cycle high pulse did NOT pass glitch filter!");
            $fatal(1);
        end
        // Re-run clean from high baseline to verify 1-cycle low spike rejected & 2-cycle low pulse passed!
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h2001); // 0: WAIT 0, 1
        send_frame(8'h01, 16'hA041); // 1: SET PINS, 0x01
        send_frame(8'h02, 16'h0002); // 2: JMP 2
        send_frame(8'h81, 16'h0000);
        send_frame(8'h97, 16'h0002); // glitch_filter_en=1
        uio_in[1] = 1'b1;
        send_frame(8'h80, 16'h0041);
        repeat (10) @(posedge clk);
        if (uio_out[0] !== 1'b0) begin
            $display("FAIL [TEST3c0]: WAIT 0,1 fired while input stayed high");
            $fatal(1);
        end
        // Inject 1-cycle low spike (1->0->1) -> MUST be rejected!
        @(negedge clk); uio_in[1] = 1'b0;
        @(negedge clk); uio_in[1] = 1'b1;
        repeat (12) @(posedge clk);
        if (uio_out[0] !== 1'b0) begin
            $display("FAIL [TEST3c]: 1-cycle low glitch was NOT rejected!");
            $fatal(1);
        end
        // Inject true 2-cycle low pulse (1->0->0->1) -> MUST pass!
        @(negedge clk); uio_in[1] = 1'b0;
        @(negedge clk); uio_in[1] = 1'b0;
        @(negedge clk); uio_in[1] = 1'b1;
        repeat (12) @(posedge clk);
        if (uio_out[0] !== 1'b1) begin
            $display("FAIL [TEST3d]: valid 2-cycle low pulse did NOT pass glitch filter!");
            $fatal(1);
        end
        // Control check: disable glitch filter -> 1-cycle high spike SHOULD now pass!
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h2081); // WAIT 1, 1
        send_frame(8'h01, 16'hA041); // SET PINS, 0x01
        send_frame(8'h02, 16'h0002); // JMP 2
        send_frame(8'h81, 16'h0000);
        send_frame(8'h97, 16'h0000); // glitch_filter_en=0
        send_frame(8'h80, 16'h0041);
        repeat (8) @(posedge clk);
        @(negedge clk); uio_in[1] = 1'b1;
        @(negedge clk); uio_in[1] = 1'b0;
        repeat (10) @(posedge clk);
        if (uio_out[0] !== 1'b1) begin
            $display("FAIL [TEST3e]: control 1-cycle pulse did NOT pass with glitch_filter_en=0");
            $fatal(1);
        end
        $display("PASS [TEST3]: 3-sample majority-vote glitch filter rejects 1-cycle H/L spikes & passes 2-cycle pulses");

        // ============================================================
        // TEST 4: JMP Y-- nested loop in BOTH Engine 0 and Engine 1
        // ============================================================
        reset_chip();
        // Engine 0 @ 0x00: Y=3 (4 iters) x X=2 (3 iters) = 12 pulses on uio_out[0]
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'hA023); // 0: SET Y, 3
        send_frame(8'h01, 16'hA002); // 1: SET X, 2  (outer)
        send_frame(8'h02, 16'hA041); // 2: SET PINS, 1 (inner)
        send_frame(8'h03, 16'hA040); // 3: SET PINS, 0
        send_frame(8'h04, 16'h0042); // 4: JMP X--, 2
        send_frame(8'h05, 16'hC001); // 5: JMP Y--, 1
        send_frame(8'h06, 16'h0006); // 6: JMP 6

        // Engine 1 @ 0x80 (bank 1, 0x00): Y=4 (5 iters) -> 5 pulses on uio_out[4]
        send_frame(8'h96, 16'h0001);
        send_frame(8'h00, 16'hA070); // 0x80: SET PINDIRS, 0x10 (uio[4] output)
        send_frame(8'h01, 16'hA024); // 0x81: SET Y, 4
        send_frame(8'h02, 16'hA050); // 0x82: SET PINS, 0x10
        send_frame(8'h03, 16'hA040); // 0x83: SET PINS, 0x00
        send_frame(8'h04, 16'hC002); // 0x84: JMP Y--, 2 (page 2 -> 0x82!)
        send_frame(8'h05, 16'h0005); // 0x85: JMP 5
        send_frame(8'h96, 16'h0000);

        send_frame(8'h81, 16'h0000);
        send_frame(8'h8D, 16'h0000);
        send_frame(8'h8E, 16'h0010); // eng1_pin_mask = uio[4]
        send_frame(8'h8C, 16'h2000); // eng1_reset=1
        send_frame(8'h8B, 16'h8000); // eng1_start_pc=0x80
        send_frame(8'h8C, 16'h0000); // release eng1_reset
        p_cnt = 0; e1_cnt = 0; prev_p = 1'b0; prev_e1 = 1'b0;
        cnt_pulses_en = 1'b1;
        send_frame(8'h80, 16'h0001); // enable Engine 0
        send_frame(8'h8B, 16'h8040); // enable Engine 1

        repeat (160) @(posedge clk);
        cnt_pulses_en = 1'b0;
        if (p_cnt !== 12) begin
            $display("FAIL [TEST4a]: Engine 0 JMP Y-- x X-- pulses=%0d (expected 12)", p_cnt);
            $fatal(1);
        end
        if (e1_cnt !== 5) begin
            $display("FAIL [TEST4b]: Engine 1 JMP Y-- pulses=%0d (expected 5)", e1_cnt);
            $fatal(1);
        end
        $display("PASS [TEST4]: JMP Y-- nested loops verified (Engine 0: 12 pulses, Engine 1: 5 pulses)");

        $display("ALL PASS: tb_v08_proto_xsim");
        $finish;
    end
endmodule
