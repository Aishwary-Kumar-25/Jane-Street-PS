`timescale 1ns / 1ps

module tb_coder_crc_xsim;
    reg clk = 1'b0;
    reg rst_n = 1'b0;
    reg ena = 1'b1;
    reg [7:0] ui_in = 8'h01;
    reg [7:0] uio_in = 8'h00;
    wire [7:0] uo_out;
    wire [7:0] uio_out;
    wire [7:0] uio_oe;

    reg [15:0] rd_hi16;
    reg [7:0]  rd_st8;
    reg [15:0] crc_lo;
    reg [15:0] crc_hi;
    reg [7:0]  msg [0:8];
    reg [8:0]  nrzi_wire;
    reg [15:0] manch_wire;
    reg [7:0]  tx_byte;
    reg [7:0]  exp_crc16_ff;
    integer i;
    integer k;
    integer wcnt;

    always #10 clk = ~clk;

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

    // Helper: host-step 1 bit into CRC (preserves cfg_base[15:0] with bit7=1, bit8=val)
    task crc_step_host_bit;
        input [15:0] cfg_base;
        input        bit_val;
        begin
            send_frame(8'h8A, cfg_base | 16'h0080 | (bit_val ? 16'h0100 : 16'h0000));
        end
    endtask

    // Software reference for CRC-16/USB on a single byte LSB-first
    function [15:0] sw_crc16_usb_byte;
        input [7:0] b;
        reg [15:0] c;
        integer n;
        begin
            c = 16'hFFFF;
            for (n = 0; n < 8; n = n + 1) begin
                if ((c[0] ^ b[n]) == 1'b1)
                    c = (c >> 1) ^ 16'hA001;
                else
                    c = (c >> 1);
            end
            sw_crc16_usb_byte = ~c;
        end
    endfunction

    // Watchdog timeout so the testbench can never hang silently
    initial begin
        #5000000;
        $fatal(1, "WATCHDOG TIMEOUT in tb_coder_crc_xsim (pc=%0d, wcnt=%0d)", dut.u_engine.pc, wcnt);
    end

    initial begin
        // ASCII "123456789"
        msg[0] = 8'h31; msg[1] = 8'h32; msg[2] = 8'h33;
        msg[3] = 8'h34; msg[4] = 8'h35; msg[5] = 8'h36;
        msg[6] = 8'h37; msg[7] = 8'h38; msg[8] = 8'h39;

        // ============================================================
        // TEST 1: USB CRC-5 (addr=0, endp=0 -> 5'h02)
        // ============================================================
        reset_dut();
        send_frame(8'h88, 16'h0014); // poly_ref = 0x0014
        send_frame(8'h89, 16'h0000);
        // 0x8A: width_m1=4, lsb_first=1(bit5), crc_en=1(bit6), read_mode=001(bits13:11) -> 0x0864
        send_frame(8'h8A, 16'h0864);
        // 0x87: crc_init_strobe(bit12)=1, crc_init_ones(bit13)=1, crc_xorout(bit14)=1 -> 0x7000
        send_frame(8'h87, 16'h7000);
        for (i = 0; i < 11; i = i + 1)
            crc_step_host_bit(16'h0864, 1'b0);
        spi_xfer_24(8'hFF, 16'h0000, crc_lo, rd_st8);
        if (crc_lo !== 16'h0002)
            $fatal(1, "USB CRC-5 expected 0002, got %04h", crc_lo);
        $display("  [OK] Test 1: USB CRC-5 = 0x%04h", crc_lo);

        // ============================================================
        // TEST 2: USB CRC-16 ("123456789" -> 16'hB4C8)
        // ============================================================
        send_frame(8'h88, 16'hA001); // poly_ref = 0xA001
        send_frame(8'h89, 16'h0000);
        // width_m1=15, lsb_first=1, crc_en=1, read_mode=001 -> 0x086F
        send_frame(8'h8A, 16'h086F);
        send_frame(8'h87, 16'h7000); // init=all-1s, xorout=1
        for (i = 0; i < 9; i = i + 1)
            for (k = 0; k < 8; k = k + 1)
                crc_step_host_bit(16'h086F, msg[i][k]);
        spi_xfer_24(8'hFF, 16'h0000, crc_lo, rd_st8);
        if (crc_lo !== 16'hB4C8)
            $fatal(1, "USB CRC-16 expected B4C8, got %04h", crc_lo);
        $display("  [OK] Test 2: USB CRC-16 = 0x%04h", crc_lo);

        // ============================================================
        // TEST 3: Ethernet CRC-32 ("123456789" -> 32'hCBF4_3926)
        // ============================================================
        send_frame(8'h88, 16'h8320); // poly_ref = 0xEDB88320
        send_frame(8'h89, 16'hEDB8);
        // width_m1=31, lsb_first=1, crc_en=1, read_mode=001 -> 0x087F
        send_frame(8'h8A, 16'h087F);
        send_frame(8'h87, 16'h7000);
        for (i = 0; i < 9; i = i + 1)
            for (k = 0; k < 8; k = k + 1)
                crc_step_host_bit(16'h087F, msg[i][k]);
        spi_xfer_24(8'hFF, 16'h0000, crc_lo, rd_st8);
        send_frame(8'h8A, 16'h107F); // read_mode=010 (CRC[31:16])
        spi_xfer_24(8'hFF, 16'h0000, crc_hi, rd_st8);
        if ({crc_hi, crc_lo} !== 32'hCBF4_3926)
            $fatal(1, "Ethernet CRC-32 expected CBF43926, got %08h", {crc_hi, crc_lo});
        $display("  [OK] Test 3: Ethernet CRC-32 = 0x%08h", {crc_hi, crc_lo});

        // ============================================================
        // TEST 4: SMBus CRC-8 MSB-first ("123456789" -> 8'hF4)
        // ============================================================
        send_frame(8'h88, 16'h0007); // normal poly = 0x07
        send_frame(8'h89, 16'h0000);
        // width_m1=7, lsb_first=0, crc_en=1, read_mode=001 -> 0x0847
        send_frame(8'h8A, 16'h0847);
        send_frame(8'h87, 16'h1000); // init=0, xorout=0
        for (i = 0; i < 9; i = i + 1)
            for (k = 7; k >= 0; k = k - 1)
                crc_step_host_bit(16'h0847, msg[i][k]);
        spi_xfer_24(8'hFF, 16'h0000, crc_lo, rd_st8);
        if (crc_lo !== 16'h00F4)
            $fatal(1, "SMBus CRC-8 expected 00F4, got %04h", crc_lo);
        $display("  [OK] Test 4: SMBus CRC-8 = 0x%04h", crc_lo);

        // ============================================================
        // TEST 5: NRZI TX + bit-stuffing (0xFF -> 9 symbols) + diff pair + inline CRC-16
        // ============================================================
        reset_dut();
        // Program: 8x OUT then halt
        send_frame(8'h00, 16'hA063); // SET PINDIRS, 0b00011 (uio[0], uio[1] outputs)
        send_frame(8'h01, 16'hA007); // SET X, 7
        send_frame(8'h02, 16'h6000); // OUT
        send_frame(8'h03, 16'h0042); // JMP X--, 2
        send_frame(8'h04, 16'h0004); // JMP 4 (halt)

        send_frame(8'h82, 16'h00FF); // OSR = 0xFF (8 consecutive 1s -> stuff 0 after 6th 1)
        send_frame(8'h88, 16'hA001); // USB CRC-16
        send_frame(8'h89, 16'h0000);
        send_frame(8'h8A, 16'h086F); // width=16, lsb_first=1, crc_en=1, read_mode=001
        // CODER_CFG: line_mode=01(NRZI), diff_tx_en=1(bit3), bit_stuff_en=1(bit4),
        //            stuff_thresh=6(bits7:5=110), coder_reset=1(bit8), nrzi_init=1(bit9),
        //            crc_tx_en=1(bit10), crc_init_strobe=1(bit12), crc_init_ones=1(bit13), crc_xorout=1(bit14)
        // = 0x77D9
        send_frame(8'h87, 16'h77D9);
        send_frame(8'h81, 16'h0003); // clk_div = 3 (4 clocks per engine tick)
        // Start monitoring BEFORE enabling engine so the first OUT tick is never missed
        nrzi_wire = 9'd0;
        fork
            begin
                // CTRL: en=1, shift_lsb=1, out_pin_sel=0, in_pin_sel=3, jmp_pin_sel=3 -> 0x06C3
                send_frame(8'h80, 16'h06C3);
            end
            begin
                for (wcnt = 0; wcnt < 9; wcnt = wcnt + 1) begin
                    @(posedge clk);
                    while (!dut.u_engine.is_out_op) @(posedge clk);
                    #1;
                    nrzi_wire[wcnt] = uio_out[0];
                    if (uio_out[1] !== ~uio_out[0])
                        $fatal(1, "NRZI diff pair mismatch at bit %0d: uio_out=%02b", wcnt, uio_out[1:0]);
                end
            end
        join

        // Starting from nrzi_init=1: 6 ones hold (111111), stuffed 0 toggles (0), 2 ones hold (00)
        // LSB-indexed nrzi_wire[0..8]: bits[5:0]=111111, bits[8:6]=000 -> 9'b000_111111
        if (nrzi_wire !== 9'b000_111111)
            $fatal(1, "NRZI stuffed 0xFF waveform expected 000111111, got %09b", nrzi_wire);

        repeat (20) @(posedge clk);
        spi_xfer_24(8'hFF, 16'h0000, crc_lo, rd_st8);
        if (crc_lo !== sw_crc16_usb_byte(8'hFF))
            $fatal(1, "Inline NRZI TX CRC-16 expected %04h (must exclude stuffed bit!), got %04h",
                   sw_crc16_usb_byte(8'hFF), crc_lo);
        $display("  [OK] Test 5: NRZI TX + stuff + diff + inline CRC-16 = 0x%04h", crc_lo);

        // ============================================================
        // TEST 6: NRZI RX bit-unstuffing + stuff-error detection
        // ============================================================
        reset_dut();
        uio_in[3] = 1'b1; // Idle line = 1 (matches nrzi_init=1)
        send_frame(8'h00, 16'hA007); // SET X, 7
        send_frame(8'h01, 16'h4000); // IN
        send_frame(8'h02, 16'h0041); // JMP X--, 1
        send_frame(8'h03, 16'h0003); // JMP 3 (halt)

        send_frame(8'h81, 16'h0003); // clk_div = 3 (4 clks/tick)
        // CODER_CFG: NRZI(01), bit_stuff_en=1, thresh=6, coder_reset=1, nrzi_init=1 -> 0x03D1
        send_frame(8'h87, 16'h03D1);
        send_frame(8'h8A, 16'h1800); // read_mode = 011 (line_err in hi16[8])

        // Start feeding BEFORE enabling engine; use sync_bypass=1? No, hold each symbol until after is_in_op!
        // With sync_bypass=0, drive uio_in[3] 3 clocks early (as soon as previous IN finishes).
        fork
            begin
                send_frame(8'h80, 16'h06CB); // en=1, shift_lsb=1, in=3, sync_bypass=0
            end
            begin
                for (wcnt = 0; wcnt < 9; wcnt = wcnt + 1) begin
                    uio_in[3] = nrzi_wire[wcnt];
                    @(posedge clk);
                    while (!dut.u_engine.is_in_op) @(posedge clk);
                end
            end
        join
        repeat (16) @(posedge clk);
        if (dut.u_engine.isr !== 8'hFF)
            $fatal(1, "NRZI RX unstuff expected 0xFF, got %02h", dut.u_engine.isr);
        spi_xfer_24(8'hFF, 16'h0000, rd_hi16, rd_st8);
        if (rd_hi16[8] !== 1'b0)
            $fatal(1, "NRZI RX falsely raised line_err on valid stuffed stream");
        $display("  [OK] Test 6a: NRZI RX unstuff = 0x%02h, line_err=0", dut.u_engine.isr);

        // Now force a bit-stuff violation (keep uio_in[3]=1 for 7 consecutive bits -> no toggle!)
        reset_dut();
        uio_in[3] = 1'b1;
        send_frame(8'h00, 16'hA007);
        send_frame(8'h01, 16'h4000);
        send_frame(8'h02, 16'h0041);
        send_frame(8'h03, 16'h0003);
        send_frame(8'h81, 16'h0003);
        send_frame(8'h87, 16'h03D1); // NRZI, bit_stuff_en=1, thresh=6, init=1
        send_frame(8'h8A, 16'h1800); // read_mode = 011
        send_frame(8'h80, 16'h06CB);
        repeat (160) @(posedge clk);
        spi_xfer_24(8'hFF, 16'h0000, rd_hi16, rd_st8);
        if (rd_hi16[8] !== 1'b1)
            $fatal(1, "NRZI RX failed to assert line_err on bit-stuff violation");
        $display("  [OK] Test 6b: NRZI RX stuff-violation line_err=1");

        // ============================================================
        // TEST 7: IEEE 802.3 Manchester TX + diff pair + RX + violation
        // ============================================================
        reset_dut();
        tx_byte = 8'hA6; // LSB-first: 0,1,1,0,0,1,0,1
        send_frame(8'h00, 16'hA063); // SET PINDIRS, 0b00011
        send_frame(8'h01, 16'hA007); // SET X, 7
        send_frame(8'h02, 16'h6000); // OUT
        send_frame(8'h03, 16'h0042); // JMP X--, 2
        send_frame(8'h04, 16'h0004); // JMP 4
        send_frame(8'h82, {8'h00, tx_byte});
        send_frame(8'h81, 16'h0002); // clk_div = 2 (3 clks/half-bit -> 10BASE-T at 60 MHz!)
        // CODER_CFG: line_mode=10(Manch), diff_tx_en=1(bit3), coder_reset=1(bit8) -> 0x010A
        send_frame(8'h87, 16'h010A);
        // Start monitoring BEFORE enabling engine so the first half-bit is never missed
        manch_wire = 16'd0;
        fork
            begin
                send_frame(8'h80, 16'h06C3); // en=1, shift_lsb=1, out=0
            end
            begin
                for (wcnt = 0; wcnt < 16; wcnt = wcnt + 1) begin
                    @(posedge clk);
                    while (!dut.u_engine.is_out_op) @(posedge clk);
                    #1;
                    manch_wire[wcnt] = uio_out[0];
                    if (uio_out[1] !== ~uio_out[0])
                        $fatal(1, "Manchester diff pair mismatch at half-bit %0d: uio_out=%02b", wcnt, uio_out[1:0]);
                end
            end
        join

        // Check IEEE 802.3 encoding: bit 0 -> (1,0), bit 1 -> (0,1)
        for (k = 0; k < 8; k = k + 1) begin
            if (manch_wire[2*k] !== ~tx_byte[k] || manch_wire[2*k+1] !== tx_byte[k])
                $fatal(1, "Manchester TX bit %0d (%b) encoded as (%b,%b)",
                       k, tx_byte[k], manch_wire[2*k], manch_wire[2*k+1]);
        end
        $display("  [OK] Test 7a: Manchester TX + diff pair (0x%02h)", tx_byte);

        // Feed exact 16 half-bits into Manchester RX
        reset_dut();
        send_frame(8'h00, 16'hA007); // SET X, 7
        send_frame(8'h01, 16'h4000); // IN
        send_frame(8'h02, 16'h0041); // JMP X--, 1
        send_frame(8'h03, 16'h0003); // JMP 3
        send_frame(8'h81, 16'h0002); // clk_div = 2
        send_frame(8'h87, 16'h0102); // line_mode=10(Manch), coder_reset=1
        send_frame(8'h8A, 16'h1800); // read_mode = 011

        fork
            begin
                send_frame(8'h80, 16'h16CB); // en=1, shift_lsb=1, in=3, sync_bypass=1 (exact half-bit test)
            end
            begin
                for (wcnt = 0; wcnt < 16; wcnt = wcnt + 1) begin
                    uio_in[3] = manch_wire[wcnt];
                    @(posedge clk);
                    while (!dut.u_engine.is_in_op) @(posedge clk);
                end
            end
        join
        repeat (16) @(posedge clk);
        if (dut.u_engine.isr !== tx_byte)
            $fatal(1, "Manchester RX expected %02h, got %02h", tx_byte, dut.u_engine.isr);
        spi_xfer_24(8'hFF, 16'h0000, rd_hi16, rd_st8);
        if (rd_hi16[8] !== 1'b0)
            $fatal(1, "Manchester RX falsely asserted line_err on valid frame");
        $display("  [OK] Test 7b: Manchester RX = 0x%02h, line_err=0", dut.u_engine.isr);

        // Feed invalid Manchester symbol (00) -> line_err must assert
        reset_dut();
        uio_in[3] = 1'b0;
        send_frame(8'h00, 16'h4000); // IN
        send_frame(8'h01, 16'h0001); // JMP 1
        send_frame(8'h81, 16'h0002);
        send_frame(8'h87, 16'h0102);
        send_frame(8'h8A, 16'h1800);
        send_frame(8'h80, 16'h16CB);
        repeat (20) @(posedge clk);
        spi_xfer_24(8'hFF, 16'h0000, rd_hi16, rd_st8);
        if (rd_hi16[8] !== 1'b1)
            $fatal(1, "Manchester RX failed to assert line_err on invalid 00 symbol");
        $display("  [OK] Test 7c: Manchester RX invalid 00 symbol line_err=1");

        // ============================================================
        // TEST 8: coder_reset priority collision while en=1 & OP_IN/OP_OUT active
        // ============================================================
        reset_dut();
        uio_in[3] = 1'b0; // Invalid Manchester (00) to guarantee OP_IN would set line_err if not blocked
        send_frame(8'h00, 16'h4000); // IN
        send_frame(8'h01, 16'h0001); // JMP 1
        send_frame(8'h81, 16'h0000); // clk_div = 0 (executes every clock!)
        send_frame(8'h87, 16'h0102); // line_mode=10 (Manchester), coder_reset=1
        send_frame(8'h80, 16'h16CB); // en=1, shift_lsb=1, in=3, sync_bypass=1
        repeat (6) @(posedge clk);   // Let line_err latch and manch_rx_phase toggle
        if (dut.u_engine.line_err !== 1'b1)
            $fatal(1, "Expected line_err=1 before coder_reset collision test");

        // Set up exact pre-collision state via non-blocking-safe force/release, then pulse coder_reset on OP_IN cycle
        @(negedge clk);
        force dut.u_engine.pc = 10'd0;
        force dut.u_engine.manch_rx_phase = 1'b1;
        force dut.u_engine.manch_rx_first = 1'b0;
        #1;
        release dut.u_engine.pc;
        release dut.u_engine.manch_rx_phase;
        release dut.u_engine.manch_rx_first;
        // Now assert coder_reset=1 while en=1, pc=0 (OP_IN), div_cnt=0, delay_cnt=0, manch_rx_phase=1
        force dut.u_engine.coder_reset = 1'b1;
        force dut.u_engine.nrzi_init = 1'b1;
        force dut.u_engine.crc_rx_en = 1'b1;
        #1;
        if (dut.u_engine.crc_eng_bit_en !== 1'b0)
            $fatal(1, "crc_eng_bit_en fired during coder_reset collision!");
        @(posedge clk);
        #1;
        release dut.u_engine.coder_reset;
        release dut.u_engine.nrzi_init;
        release dut.u_engine.crc_rx_en;

        if (dut.u_engine.line_err !== 1'b0 ||
            dut.u_engine.manch_rx_phase !== 1'b0 ||
            dut.u_engine.manch_rx_first !== 1'b0 ||
            dut.u_engine.nrzi_tx_state !== 1'b1 ||
            dut.u_engine.nrzi_rx_prev !== 1'b1 ||
            dut.u_engine.ones_cnt_tx !== 3'd0 ||
            dut.u_engine.ones_cnt_rx !== 3'd0 ||
            dut.u_engine.pc !== 10'd0)
            $fatal(1, "coder_reset collision failed: err=%b mph=%b first=%b tx=%b rx=%b pc=%0d",
                   dut.u_engine.line_err, dut.u_engine.manch_rx_phase, dut.u_engine.manch_rx_first,
                   dut.u_engine.nrzi_tx_state, dut.u_engine.nrzi_rx_prev, dut.u_engine.pc);
        $display("  [OK] Test 8: coder_reset takes strict priority over active OP_IN");

        // ============================================================
        // TEST 9: 0x86 must NOT pop RX FIFO when read_mode != 000 (CRC/line_err)
        // ============================================================
        reset_dut();
        @(negedge clk);
        force dut.rx_fifo_push  = 1'b1;
        force dut.rx_fifo_wdata = 8'h5E;
        @(posedge clk);
        @(negedge clk);
        release dut.rx_fifo_push;
        release dut.rx_fifo_wdata;
        if (dut.u_rx_fifo.count !== 12'd1)
            $fatal(1, "Test 9 setup failed: expected rx_fifo count=1");

        // Select read_mode=001 (CRC low), then send 0x86 -> must NOT pop 0x5E
        send_frame(8'h8A, 16'h086F);
        send_frame(8'h86, 16'h0000);
        if (dut.u_rx_fifo.count !== 12'd1)
            $fatal(1, "0x86 popped RX FIFO while read_mode=001 (count=%0d)", dut.u_rx_fifo.count);

        // Restore read_mode=000 -> 0x86 now pops 0x5E cleanly
        send_frame(8'h8A, 16'h006F);
        spi_xfer_24(8'h86, 16'h0000, rd_hi16, rd_st8);
        if (rd_hi16[15:8] !== 8'h5E || dut.u_rx_fifo.count !== 12'd0)
            $fatal(1, "Expected 0x5E popped after restoring read_mode=000, got %02h count=%0d",
                   rd_hi16[15:8], dut.u_rx_fifo.count);
        $display("  [OK] Test 9: 0x86 blocked when read_mode != 000 (byte preserved)");

        $display("PASS: CRC-5/16/32/8, NRZI+stuff+diff+CRC, unstuff/err, Manchester TX/RX/err, coder_reset & 0x86 guard passed");
        $finish;
    end
endmodule
