`timescale 1ns / 1ps

// v1.1 Generalization verification @ 60 MHz:
//   Upgrade 1: Programmable 7-bit Galois LFSR scrambler polynomial (cmd 0x9C, default 7'h44 BLE)
module tb_gen_xsim;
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

    integer i, b, cyc, tx_bit_cnt;
    reg [7:0]  miso_d, miso_s, miso_c;
    reg [6:0]  lfsr;
    reg [7:0]  tx_b [0:1];
    reg        exp_bits [0:15];
    reg        got_bits [0:15];
    reg        cap_tx_en, feed_rx_en;

    always @(posedge clk) begin
        if (cap_tx_en && dut.u_engine.is_out_op) begin
            #1;
            if (tx_bit_cnt < 16) got_bits[tx_bit_cnt] = uio_out[0];
            tx_bit_cnt = tx_bit_cnt + 1;
        end
        if (feed_rx_en && dut.u_engine.is_in_op) begin
            b = b + 1;
            if (b < 16) uio_in[1] <= exp_bits[b];
        end
    end

    task spi_xfer_24;
        input  [7:0]  command;
        input  [15:0] data;
        output [7:0]  out_data;
        output [7:0]  out_status;
        output [7:0]  out_count;
        reg [23:0] frame, rx_frame;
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

    initial begin
        cap_tx_en = 1'b0;
        feed_rx_en = 1'b0;
        tx_bit_cnt = 0;
        b = 0;

        // ============================================================
        // UPGRADE 1: Programmable 7-bit LFSR polynomial (0x9C = PRBS-7 7'h60)
        // ============================================================
        reset_chip();
        if (dut.u_loader.whiten_poly !== 7'h44) begin
            $display("FAIL [U1]: reset default whiten_poly=0x%02X (expected 0x44)", dut.u_loader.whiten_poly);
            $fatal(1);
        end
        tx_b[0] = 8'hA5;
        tx_b[1] = 8'h3C;
        lfsr = 7'h7F;
        for (i = 0; i < 2; i = i + 1) begin
            for (b = 0; b < 8; b = b + 1) begin
                exp_bits[i*8 + b] = tx_b[i][b] ^ lfsr[0];
                lfsr = {1'b0, lfsr[6:1]} ^ (lfsr[0] ? 7'h60 : 7'h00);
            end
        end

        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h8080); // PULL
        send_frame(8'h01, 16'h6008); // OUT 8
        send_frame(8'h02, 16'h8080); // PULL
        send_frame(8'h03, 16'h6008); // OUT 8
        send_frame(8'h04, 16'h0004); // JMP 4
        send_frame(8'h83, 16'h00A5);
        send_frame(8'h83, 16'h003C);
        send_frame(8'h9C, 16'h0060); // PRBS-7 x^7+x^6+1
        send_frame(8'h97, 16'h0001); // Ensure 0x97 write does NOT clobber 0x9C!
        send_frame(8'h97, 16'h0000);
        if (dut.u_loader.whiten_poly !== 7'h60) begin
            $display("FAIL [U1]: 0x97 write clobbered whiten_poly=0x%02X", dut.u_loader.whiten_poly);
            $fatal(1);
        end
        send_frame(8'h92, 16'h02FF); // seed=0x7F, tx_en=1, reset=1
        send_frame(8'h92, 16'h00FF); // release reset
        send_frame(8'h81, 16'h0003); // clk_div=3
        tx_bit_cnt = 0;
        cap_tx_en  = 1'b1;
        send_frame(8'h80, 16'h1043); // en=1, shift_lsb=1, sync_bypass=1, in=1, out=0
        cyc = 0;
        while (tx_bit_cnt < 16 && cyc < 300) begin
            @(posedge clk);
            cyc = cyc + 1;
        end
        cap_tx_en = 1'b0;
        for (i = 0; i < 16; i = i + 1) begin
            if (got_bits[i] !== exp_bits[i]) begin
                $display("FAIL [U1a]: PRBS-7 TX bit %0d got %b exp %b", i, got_bits[i], exp_bits[i]);
                $fatal(1);
            end
        end

        // RX de-scrambling with 0x9C = 7'h60 must recover exact 0xA5, 0x3C
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h4008); // IN 8
        send_frame(8'h01, 16'h8000); // PUSH
        send_frame(8'h02, 16'h4008); // IN 8
        send_frame(8'h03, 16'h8000); // PUSH
        send_frame(8'h04, 16'h0004); // JMP 4
        send_frame(8'h9C, 16'h0060); // PRBS-7
        send_frame(8'h92, 16'h037F); // seed=0x7F, rx_en=1, reset=1
        send_frame(8'h92, 16'h017F); // release reset
        send_frame(8'h81, 16'h0003);
        b = 0;
        uio_in[1] = exp_bits[0];
        feed_rx_en = 1'b1;
        send_frame(8'h80, 16'h1043); // en=1, shift_lsb=1, sync_bypass=1, in=1
        cyc = 0;
        while (b < 16 && cyc < 300) begin
            @(posedge clk);
            cyc = cyc + 1;
        end
        feed_rx_en = 1'b0;
        repeat (16) @(posedge clk);
        send_frame(8'h8A, 16'h0000);
        for (i = 0; i < 2; i = i + 1) begin
            spi_xfer_24(8'h86, 16'h0000, miso_d, miso_s, miso_c);
            if (miso_d !== tx_b[i]) begin
                $display("FAIL [U1b]: PRBS-7 RX byte %0d got 0x%02X exp 0x%02X", i, miso_d, tx_b[i]);
                $fatal(1);
            end
        end
        $display("PASS [U1]: programmable 7-bit LFSR poly (0x9C=7'h60 PRBS-7 TX+RX, default 7'h44, 0x97 safe)");

        // ============================================================
        // UPGRADE 2: Programmable 2-pin state match (0x97[10:9] = pair_match_val)
        // ============================================================
        reset_chip();
        if (dut.u_loader.pair_match_val !== 2'b00) begin
            $display("FAIL [U2]: reset default pair_match_val=%b (expected 00)", dut.u_loader.pair_match_val);
            $fatal(1);
        end
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h20C0); // 0: WAIT PAIR (matches pair_match_val)
        send_frame(8'h01, 16'hA041); // 1: SET PINS, 0x01
        send_frame(8'h02, 16'hC082); // 2: JMP PAIR, 2 (spin while match)
        send_frame(8'h03, 16'hA042); // 3: SET PINS, 0x02 (left match)
        send_frame(8'h04, 16'h0004); // 4: JMP 4
        send_frame(8'h81, 16'h0000);
        send_frame(8'h97, 16'h0600); // pair_match_val = 2'b11 (bits10:9 = 11 -> 0x0600, e.g. I2C bus-free / SE1)
        uio_in[3:2] = 2'b00;         // SE0 must NOT match 2'b11!
        send_frame(8'h80, 16'h1081); // in_pin_sel=2 (uio[3:2]), sync_bypass=1, en=1
        repeat (10) @(posedge clk);
        if (uio_out[1:0] !== 2'h0) begin $display("FAIL [U2a]: 00 matched 11!"); $fatal(1); end
        uio_in[3:2] = 2'b01;
        repeat (10) @(posedge clk);
        if (uio_out[1:0] !== 2'h0) begin $display("FAIL [U2b]: 01 matched 11!"); $fatal(1); end
        uio_in[3:2] = 2'b10;
        repeat (10) @(posedge clk);
        if (uio_out[1:0] !== 2'h0) begin $display("FAIL [U2c]: 10 matched 11!"); $fatal(1); end
        uio_in[3:2] = 2'b11;         // Matches!
        repeat (10) @(posedge clk);
        if (uio_out[1:0] !== 2'h1) begin $display("FAIL [U2d]: 11 did NOT match 11 (out=%h)", uio_out[1:0]); $fatal(1); end
        uio_in[3:2] = 2'b01;         // Exits JMP PAIR spin -> sets 0x2
        repeat (10) @(posedge clk);
        if (uio_out[1:0] !== 2'h2) begin $display("FAIL [U2e]: leaving 11 did not exit JMP PAIR (out=%h)", uio_out[1:0]); $fatal(1); end
        $display("PASS [U2]: programmable 2-pin state match (0x97[10:9]=2'b11 verified on 00/01/10/11)");

        // U2b: Asymmetric pattern 2'b10 (catches accidental {in, in^1} pin swap!)
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h20C0); // WAIT PAIR
        send_frame(8'h01, 16'hA041); // SET PINS, 0x01
        send_frame(8'h02, 16'h0002); // JMP 2
        send_frame(8'h81, 16'h0000);
        send_frame(8'h97, 16'h0400); // pair_match_val = 2'b10 (bits10:9 = 10 -> 0x0400)
        uio_in[3:2] = 2'b01;         // swapped pattern MUST NOT match 2'b10!
        send_frame(8'h80, 16'h1081); // in_pin_sel=2 (uio[3:2]), sync_bypass=1, en=1
        repeat (10) @(posedge clk);
        if (uio_out[1:0] !== 2'h0) begin $display("FAIL [U2b_asym]: 01 matched 10 (swapped pins!)"); $fatal(1); end
        uio_in[3:2] = 2'b11;
        repeat (10) @(posedge clk);
        if (uio_out[1:0] !== 2'h0) begin $display("FAIL [U2b_asym]: 11 matched 10"); $fatal(1); end
        uio_in[3:2] = 2'b00;
        repeat (10) @(posedge clk);
        if (uio_out[1:0] !== 2'h0) begin $display("FAIL [U2b_asym]: 00 matched 10"); $fatal(1); end
        uio_in[3:2] = 2'b10;         // exact match: uio[3]=1, uio[2]=0
        repeat (10) @(posedge clk);
        if (uio_out[1:0] !== 2'h1) begin $display("FAIL [U2b_asym]: 10 did NOT match 10"); $fatal(1); end
        $display("PASS [U2b]: asymmetric pair_match_val=2'b10 verified (no pin-order swap)");

        // ============================================================
        // UPGRADE 3: Seed RX stuff counter on sync match (0x95[8] = rx_sync_seed_stuff)
        //   Simulates CAN SOF (0) counting toward first run of 5 zeros:
        //   Wire: SOF(0) | 0 0 0 0 [stuff 1] 0 1 0 1  (10 wire bits -> payload 0x05!)
        // ============================================================
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h4008); // IN 8
        send_frame(8'h01, 16'h8000); // PUSH
        send_frame(8'h02, 16'h0002); // JMP 2
        send_frame(8'h97, 16'h0001); // stuff_bidir=1
        send_frame(8'h87, 16'h01B0); // coder_reset=1, bit_stuff_en=1, thresh=5
        send_frame(8'h87, 16'h00B0);
        send_frame(8'h93, 16'h0000); // 1-bit sync word = SOF (0)
        send_frame(8'h95, 16'h0160); // bit8=seed_stuff=1, reset=1, en=1, len_m1=0 (1 bit)
        send_frame(8'h95, 16'h0120); // release reset
        send_frame(8'h81, 16'h0003); // clk_div=3
        // Build 10-bit wire stream MSB-first in exp_bits[0..9]: 0, 0,0,0,0, 1(stuff), 0,1,0,1
        exp_bits[0]=0; exp_bits[1]=0; exp_bits[2]=0; exp_bits[3]=0; exp_bits[4]=0;
        exp_bits[5]=1; exp_bits[6]=0; exp_bits[7]=1; exp_bits[8]=0; exp_bits[9]=1;
        b = 0;
        uio_in[1] = exp_bits[0];
        feed_rx_en = 1'b1;
        send_frame(8'h80, 16'h1041); // en=1, shift_lsb=0, sync_bypass=1, in=1
        cyc = 0;
        while (b < 10 && cyc < 300) begin
            @(posedge clk);
            cyc = cyc + 1;
        end
        feed_rx_en = 1'b0;
        repeat (16) @(posedge clk);
        send_frame(8'h8A, 16'h1800); // read_mode=011
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        if (miso_d[1] !== 1'b1 || miso_d[0] !== 1'b0) begin
            $display("FAIL [U3a]: expected sync_lock=1 & line_err=0, got flags=0x%02X", miso_d);
            $fatal(1);
        end
        send_frame(8'h8A, 16'h0000);
        spi_xfer_24(8'h86, 16'h0000, miso_d, miso_s, miso_c);
        if (miso_d !== 8'h05) begin
            $display("FAIL [U3a]: seed_stuff=1 recovered 0x%02X (expected 0x05, stuffed 1 stripped!)", miso_d);
            $fatal(1);
        end
        // Control: seed_stuff=0 must NOT strip bit 5 -> recovers 0x0A
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h4008);
        send_frame(8'h01, 16'h8000);
        send_frame(8'h02, 16'h0002);
        send_frame(8'h97, 16'h0001);
        send_frame(8'h87, 16'h01B0);
        send_frame(8'h87, 16'h00B0);
        send_frame(8'h93, 16'h0000);
        send_frame(8'h95, 16'h0060); // bit8=seed_stuff=0!
        send_frame(8'h95, 16'h0020);
        send_frame(8'h81, 16'h0003);
        b = 0;
        uio_in[1] = exp_bits[0];
        feed_rx_en = 1'b1;
        send_frame(8'h80, 16'h1041);
        cyc = 0;
        while (b < 10 && cyc < 300) begin
            @(posedge clk);
            cyc = cyc + 1;
        end
        feed_rx_en = 1'b0;
        repeat (16) @(posedge clk);
        send_frame(8'h8A, 16'h0000);
        spi_xfer_24(8'h86, 16'h0000, miso_d, miso_s, miso_c);
        if (miso_d !== 8'h0A) begin
            $display("FAIL [U3b]: control seed_stuff=0 recovered 0x%02X (expected 0x0A)", miso_d);
            $fatal(1);
        end
        $display("PASS [U3]: rx_sync_seed_stuff (0x95[8]=1 stripped CAN SOF-run stuff -> 0x05; control=0 -> 0x0A)");

        // U3c: seed_stuff=1 with 1s-stuffing (stuff_bidir=0, thresh=5):
        //   Wire: sync(1) | 1 1 1 1 [stuff 0] 1 0 1 0  (10 wire bits -> payload 0xFA, line_err=0)
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h4008);
        send_frame(8'h01, 16'h8000);
        send_frame(8'h02, 16'h0002);
        send_frame(8'h97, 16'h0000); // stuff_bidir=0 (1s stuffing)
        send_frame(8'h87, 16'h01B0); // coder_reset=1, bit_stuff_en=1, thresh=5
        send_frame(8'h87, 16'h00B0);
        send_frame(8'h93, 16'h0001); // 1-bit sync word = 1
        send_frame(8'h95, 16'h0160); // seed_stuff=1, reset=1, en=1, len_m1=0
        send_frame(8'h95, 16'h0120);
        send_frame(8'h81, 16'h0003);
        exp_bits[0]=1; exp_bits[1]=1; exp_bits[2]=1; exp_bits[3]=1; exp_bits[4]=1;
        exp_bits[5]=0; exp_bits[6]=1; exp_bits[7]=0; exp_bits[8]=1; exp_bits[9]=0;
        b = 0;
        uio_in[1] = exp_bits[0];
        feed_rx_en = 1'b1;
        send_frame(8'h80, 16'h1041);
        cyc = 0;
        while (b < 10 && cyc < 300) begin @(posedge clk); cyc = cyc + 1; end
        feed_rx_en = 1'b0;
        repeat (16) @(posedge clk);
        send_frame(8'h8A, 16'h1800);
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        if (miso_d[1] !== 1'b1 || miso_d[0] !== 1'b0) begin
            $display("FAIL [U3c]: 1s-stuff seed_stuff flags=0x%02X", miso_d); $fatal(1);
        end
        send_frame(8'h8A, 16'h0000);
        spi_xfer_24(8'h86, 16'h0000, miso_d, miso_s, miso_c);
        if (miso_d !== 8'hFA) begin
            $display("FAIL [U3c]: 1s-stuff seed_stuff got 0x%02X (exp 0xFA)", miso_d); $fatal(1);
        end

        // U3d: seed_stuff=1 CAN stuff violation (SOF 0 + 5 zeros = 6 zeros total -> line_err=1!)
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h4008);
        send_frame(8'h01, 16'h0000);
        send_frame(8'h97, 16'h0001); // stuff_bidir=1
        send_frame(8'h87, 16'h01B0);
        send_frame(8'h87, 16'h00B0);
        send_frame(8'h93, 16'h0000);
        send_frame(8'h95, 16'h0160);
        send_frame(8'h95, 16'h0120);
        send_frame(8'h81, 16'h0001);
        uio_in[1] = 1'b0;
        send_frame(8'h80, 16'h1041);
        repeat (40) @(posedge clk);
        send_frame(8'h8A, 16'h1800);
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        if (miso_d[0] !== 1'b1) begin
            $display("FAIL [U3d]: seed_stuff=1 did NOT flag 6-zero violation (flags=0x%02X)", miso_d); $fatal(1);
        end
        $display("PASS [U3c/U3d]: 1s-stuff seed_stuff (0xFA) + CAN SOF 6-zero violation (line_err=1) verified");

        // ============================================================
        // UPGRADE 4: Generic arbitration-loss detect (0x97[11], read_mode=011 bit 2)
        // ============================================================
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h6001); // 0: OUT 1 (drives 0x80 MSB -> 1 recessive)
        send_frame(8'h01, 16'h4001); // 1: IN 1 (sample point checks bus!)
        send_frame(8'h02, 16'h0002); // 2: JMP 2
        send_frame(8'h81, 16'h0003); // clk_div=3
        send_frame(8'h97, 16'h0800); // arb_check_en=1 (bit11)

        // U4a: Drive recessive 1, bus stays 1 -> arb_lost MUST remain 0
        send_frame(8'h82, 16'h0080); // OSR MSB = 1
        uio_in[1] = 1'b1;
        send_frame(8'h80, 16'h1041); // en=1, in=1, out=0, sync_bypass=1, MSB-first
        repeat (30) @(posedge clk);
        send_frame(8'h8A, 16'h1800); // read_mode=011
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        if (miso_d[2] !== 1'b0) begin $display("FAIL [U4a]: false arb_lost when bus stayed 1"); $fatal(1); end

        // U4b: Drive dominant 0, bus is 0 -> arb_lost MUST remain 0
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h6001);
        send_frame(8'h01, 16'h4001);
        send_frame(8'h02, 16'h0002);
        send_frame(8'h81, 16'h0003);
        send_frame(8'h97, 16'h0800);
        send_frame(8'h82, 16'h0000); // OSR MSB = 0 (dominant)
        uio_in[1] = 1'b0;
        send_frame(8'h80, 16'h1041);
        repeat (30) @(posedge clk);
        send_frame(8'h8A, 16'h1800);
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        if (miso_d[2] !== 1'b0) begin $display("FAIL [U4b]: false arb_lost when driving dominant 0"); $fatal(1); end

        // U4c: Drive recessive 1 while another node holds bus 0 -> arb_lost MUST assert!
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h6001);
        send_frame(8'h01, 16'h4001);
        send_frame(8'h02, 16'h0002);
        send_frame(8'h81, 16'h0003);
        send_frame(8'h97, 16'h0800);
        send_frame(8'h82, 16'h0080); // OSR MSB = 1 (recessive)
        uio_in[1] = 1'b0;            // Contention: bus pulled dominant 0!
        send_frame(8'h80, 16'h1041);
        repeat (30) @(posedge clk);
        send_frame(8'h8A, 16'h1800);
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        if (miso_d[2] !== 1'b1) begin $display("FAIL [U4c]: expected arb_lost=1 on contention, flags=0x%02X", miso_d); $fatal(1); end

        // U4d: coder_reset clears sticky arb_lost
        send_frame(8'h87, 16'h0100);
        send_frame(8'h87, 16'h0000);
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        if (miso_d[2] !== 1'b0) begin $display("FAIL [U4d]: coder_reset did not clear arb_lost"); $fatal(1); end
        $display("PASS [U4]: generic arb_lost detect (0x97[11], read_mode=011[2]) + coder_reset clear verified");

        // U4e: Control check — arb_check_en=0 must NOT assert arb_lost on drive-1/sample-0
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h6001);
        send_frame(8'h01, 16'h4001);
        send_frame(8'h02, 16'h0002);
        send_frame(8'h81, 16'h0003);
        send_frame(8'h97, 16'h0000); // arb_check_en=0!
        send_frame(8'h82, 16'h0080);
        uio_in[1] = 1'b0;
        send_frame(8'h80, 16'h1041);
        repeat (30) @(posedge clk);
        send_frame(8'h8A, 16'h1800);
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        if (miso_d[2] !== 1'b0) begin $display("FAIL [U4e]: false arb_lost with arb_check_en=0"); $fatal(1); end

        // U4f: Multi-bit OUT 8 (0xFF recessive) winning at first, then losing mid-byte!
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h8080); // PULL
        send_frame(8'h01, 16'h6008); // OUT 8
        send_frame(8'h02, 16'h8080); // PULL
        send_frame(8'h03, 16'h6008); // OUT 8
        send_frame(8'h04, 16'h0004); // JMP 4
        send_frame(8'h83, 16'h00FF);
        send_frame(8'h83, 16'h00FF);
        send_frame(8'h81, 16'h007F); // clk_div=127 (128 cyc/bit -> 2048 clks for 2 bytes)
        send_frame(8'h97, 16'h0800);
        uio_in[1] = 1'b1;            // initially winning!
        send_frame(8'h80, 16'h1041);
        repeat (60) @(posedge clk);
        send_frame(8'h8A, 16'h1800);
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        if (miso_d[2] !== 1'b0) begin $display("FAIL [U4f_pre]: false arb_lost while bus stayed 1"); $fatal(1); end
        uio_in[1] = 1'b0;            // another node pulls dominant 0 mid-stream!
        repeat (200) @(posedge clk); // covers >1 full bit period (128 clks)
        send_frame(8'h8A, 16'h1800);
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        if (miso_d[2] !== 1'b1) begin $display("FAIL [U4f]: mid-byte multi-bit OUT 8 contention missed (flags=0x%02X)", miso_d); $fatal(1); end

        // U4g: Open-drain OUT PINDIRS, 1 (Hi-Z recessive: uio_oe[0]==0) with bus pulled 0 -> arb_lost=1!
        reset_chip();
        send_frame(8'h96, 16'h0000);
        send_frame(8'h00, 16'h6061); // 0: OUT PINDIRS, 1 (dst=011, cnt=1)
        send_frame(8'h01, 16'h4001); // 1: IN 1
        send_frame(8'h02, 16'h0002); // 2: JMP 2
        send_frame(8'h81, 16'h0003);
        send_frame(8'h97, 16'h0800);
        send_frame(8'h82, 16'h0080); // bit=1 -> uio_oe[0]=0 (Hi-Z recessive)
        uio_in[1] = 1'b0;            // pulled low by peer
        send_frame(8'h80, 16'h1041);
        repeat (30) @(posedge clk);
        if (uio_oe[0] !== 1'b0) begin $display("FAIL [U4g]: expected open-drain uio_oe[0]=0"); $fatal(1); end
        send_frame(8'h8A, 16'h1800);
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        if (miso_d[2] !== 1'b1) begin $display("FAIL [U4g]: open-drain contention did not set arb_lost (flags=0x%02X)", miso_d); $fatal(1); end
        $display("PASS [U4e/f/g]: arb_check_en=0 control, mid-stream OUT 8 loss, and open-drain OUT PINDIRS verified");

        $display("ALL PASS: tb_gen_xsim");
        $finish;
    end
endmodule
