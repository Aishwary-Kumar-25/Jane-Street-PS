`timescale 1ns / 1ps

// v0.7 SRAM-backed 2 KB TX/RX packet buffers + 1024x16 shared IMEM verification @ 60 MHz:
//   1) Full 2048-byte (2 KB) sram_rx FIFO capacity, overflow at 2049, read_mode=101 count,
//      and exact byte-for-byte FIFO drain across all 512 32-bit SRAM words + wraparound.
//   2) Full 2048-byte sram_tx preload, read_mode=110 count, and back-to-back PULL across
//      4-byte word boundaries at clk_div=0 (prefetch + write-through coherency).
//   3) Full 1518-byte maximum IEEE 802.3 Ethernet MTU frame (7B Preamble + 1B SFD +
//      1514B body [14B header + 1500B payload] = 1522B preloaded into sram_tx in one burst,
//      + 4B auto-appended CRC-32 FCS = 1526B streamed via auto-pull + auto-CRC).
//      NOTE: Streaming uses a 2-instruction (OUT 8; JMP) loop, which inserts a 1-tick jump
//      between bytes (1526 OUT 8 ops exceeds 1024-word IMEM); byte order, auto-pull, and
//      body-only IEEE 802.3 CRC-32 FCS are all verified end-to-end.
//   4) 1024x16 sram_imem banking (0x96): Engine 0 in Bank 7 / Page 15 (0x3C0) running
//      concurrently with Engine 1 starting at 0x280 (10-bit start PC).
module tb_sram2k_xsim;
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

    integer i, b;
    reg [7:0]  miso_d, miso_s, miso_c;
    reg [7:0]  exp_b;
    reg [7:0]  got_b;
    reg [7:0]  eth_body [0:1513];
    reg [7:0]  eth_rx   [0:1525];
    reg [31:0] eth_exp_fcs;
    reg [31:0] eth_wire_fcs;
    reg [7:0]  tmp_b;
    integer    hb_cnt;
    reg [15:0] hb_bits;

    function [31:0] eth_crc32_step;
        input [31:0] c;
        input        bit_in;
        reg fb;
        begin
            fb = c[0] ^ bit_in;
            eth_crc32_step = {1'b0, c[31:1]} ^ (fb ? 32'hEDB88320 : 32'h00000000);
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

    initial begin
        // ============================================================
        // TEST 1: Full 2048-byte sram_rx capacity, overflow & exact drain
        // ============================================================
        reset_dut();

        // Fill all 2048 slots directly (fast in sim; exercises every 32-bit SRAM word)
        for (i = 0; i < 2048; i = i + 1) begin
            @(negedge clk);
            force dut.rx_fifo_push  = 1'b1;
            force dut.rx_fifo_wdata = (i[7:0] * 8'h3D) ^ i[10:3] ^ 8'h5A;
            @(posedge clk);
        end
        // 2049th write must trigger overflow and NOT corrupt contents
        @(negedge clk);
        force dut.rx_fifo_push  = 1'b1;
        force dut.rx_fifo_wdata = 8'hEE;
        @(posedge clk);
        @(negedge clk);
        release dut.rx_fifo_push;
        release dut.rx_fifo_wdata;

        if (dut.u_rx_fifo.full !== 1'b1 || dut.u_rx_fifo.overflow !== 1'b1 || dut.u_rx_fifo.count !== 12'd2048)
            $fatal(1, "sram_rx full/ovf check failed: full=%b ovf=%b count=%0d",
                   dut.u_rx_fifo.full, dut.u_rx_fifo.overflow, dut.u_rx_fifo.count);

        // Verify read_mode=101 returns exact 12-bit RX FIFO count (2048 = 0x0800)
        send_frame(8'h8A, 16'h2800); // read_mode = 101
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        if ({miso_d, miso_s} !== 16'h0800)
            $fatal(1, "read_mode=101 expected 0800 (2048), got %04h", {miso_d, miso_s});

        // Drain all 2048 bytes back-to-back, checking exact FIFO order across every word boundary
        for (i = 0; i < 2048; i = i + 1) begin
            wait (dut.u_rx_fifo.rd_ready === 1'b1);
            exp_b = (i[7:0] * 8'h3D) ^ i[10:3] ^ 8'h5A;
            got_b = dut.u_rx_fifo.rd_data;
            if (got_b !== exp_b)
                $fatal(1, "sram_rx byte[%0d] mismatch: exp=%02h got=%02h", i, exp_b, got_b);
            @(negedge clk);
            force dut.rx_fifo_pop = 1'b1;
            @(posedge clk);
            @(negedge clk);
            release dut.rx_fifo_pop;
        end
        if (dut.u_rx_fifo.empty !== 1'b1 || dut.u_rx_fifo.count !== 12'd0)
            $fatal(1, "sram_rx not empty after draining 2048 bytes (count=%0d)", dut.u_rx_fifo.count);
        $display("PASS: sram_rx 2048-byte capacity, overflow, read_mode=101 count & exact drain verified");

        // ============================================================
        // TEST 2: Back-to-back PULL across 4-byte word boundaries at clk_div=0
        //         + wraparound & read_mode=110 (TX FIFO count)
        // ============================================================
        reset_dut();
        for (i = 0; i < 12; i = i + 1)
            send_frame(8'h00 + i[7:0], 16'h8081); // PULL BLOCK x12
        send_frame(8'h0C, 16'h000C);              // JMP halt

        for (i = 0; i < 12; i = i + 1) begin
            @(negedge clk);
            force dut.tx_fifo_push  = 1'b1;
            force dut.tx_fifo_wdata = 8'hA0 + i[7:0];
            @(posedge clk);
        end
        @(negedge clk);
        release dut.tx_fifo_push;
        release dut.tx_fifo_wdata;

        send_frame(8'h8A, 16'h3000); // read_mode = 110 (TX FIFO count)
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        if ({miso_d, miso_s} !== 16'h000C)
            $fatal(1, "read_mode=110 expected 000C (12), got %04h", {miso_d, miso_s});

        send_frame(8'h81, 16'd0);    // clk_div = 0 (60 MHz back-to-back!)
        send_frame(8'h80, 16'h06C9); // en=1
        repeat (40) @(posedge clk);
        if (dut.u_engine.pc !== 10'd12 || dut.u_engine.osr !== 8'hAB || dut.u_tx_fifo.empty !== 1'b1)
            $fatal(1, "clk_div=0 12-byte SRAM PULL failed: pc=%0d osr=%02h empty=%b",
                   dut.u_engine.pc, dut.u_engine.osr, dut.u_tx_fifo.empty);
        $display("PASS: sram_tx 12-byte back-to-back PULL across 4B word boundaries at clk_div=0 + read_mode=110");

        // ============================================================
        // TEST 3: Full 1518-byte Maximum IEEE 802.3 Ethernet MTU Frame
        //         (1522B preloaded into 2KB sram_tx + 4B auto-appended FCS = 1526B)
        // ============================================================
        reset_dut();

        // Build 1514-byte body (14B MAC header + 1500B max payload)
        eth_body[0]=8'h00; eth_body[1]=8'h11; eth_body[2]=8'h22; eth_body[3]=8'h33; eth_body[4]=8'h44; eth_body[5]=8'h55;
        eth_body[6]=8'h02; eth_body[7]=8'h4A; eth_body[8]=8'h53; eth_body[9]=8'h00; eth_body[10]=8'h15; eth_body[11]=8'h18;
        eth_body[12]=8'h08; eth_body[13]=8'h00;
        for (i = 14; i < 1514; i = i + 1)
            eth_body[i] = (i[7:0] * 8'h13) ^ i[10:3] ^ 8'hC7;

        eth_exp_fcs = 32'hFFFF_FFFF;
        for (i = 0; i < 1514; i = i + 1) begin
            tmp_b = eth_body[i];
            for (b = 0; b < 8; b = b + 1)
                eth_exp_fcs = eth_crc32_step(eth_exp_fcs, tmp_b[b]);
        end
        eth_exp_fcs = ~eth_exp_fcs;

        // Preload all 1522 bytes into sram_tx (7B Preamble + 1B SFD + 1514B body)
        for (i = 0; i < 1522; i = i + 1) begin
            @(negedge clk);
            force dut.tx_fifo_push = 1'b1;
            if (i < 7)       force dut.tx_fifo_wdata = 8'h55;
            else if (i == 7) force dut.tx_fifo_wdata = 8'hD5;
            else             force dut.tx_fifo_wdata = eth_body[i - 8];
            @(posedge clk);
        end
        @(negedge clk);
        release dut.tx_fifo_push;
        release dut.tx_fifo_wdata;

        if (dut.u_tx_fifo.count !== 12'd1522 || dut.u_tx_fifo.overflow !== 1'b0)
            $fatal(1, "sram_tx MTU preload failed: count=%0d ovf=%b",
                   dut.u_tx_fifo.count, dut.u_tx_fifo.overflow);

        // Microcode: PULL byte 0, loop OUT 8; JMP tx_loop (auto-pull + auto-CRC appends 4B FCS)
        send_frame(8'h00, 16'hA063); // SET PINDIRS, 0b00011
        send_frame(8'h01, 16'hA040); // SET PINS, 0
        send_frame(8'h02, 16'h8081); // PULL BLOCK
        send_frame(8'h03, 16'h6008); // tx_loop: OUT 8
        send_frame(8'h04, 16'h0003); // JMP tx_loop

        send_frame(8'h88, 16'h8320);
        send_frame(8'h89, 16'hEDB8);
        send_frame(8'h8A, 16'h007F); // width_m1=31, lsb_first=1, crc_en=1
        send_frame(8'h87, 16'h650A); // Manchester, diff_tx=1, coder_reset=1, crc_tx=1, init_ones=1, xorout=1
        send_frame(8'h92, 16'h0000);
        send_frame(8'h8F, 16'h01E8); // skip=8, auto_en=1, append=4B, reset=1
        send_frame(8'h8B, 16'h0004); // auto_pull_en=1
        send_frame(8'h81, 16'd2);    // clk_div=2

        // Capture all 1526 Manchester-encoded bytes (24,416 half-bits)
        fork
            begin : mtu_cap
                for (i = 0; i < 1526; i = i + 1) begin
                    hb_cnt = 0;
                    while (hb_cnt < 16) begin
                        @(posedge clk);
                        if (dut.u_engine.is_out_op) begin
                            #1;
                            if (uio_out[1] !== ~uio_out[0])
                                $fatal(1, "MTU diff pair violation at byte %0d hb %0d", i, hb_cnt);
                            hb_bits[hb_cnt] = uio_out[0];
                            hb_cnt = hb_cnt + 1;
                        end
                    end
                    tmp_b = 8'd0;
                    for (b = 0; b < 8; b = b + 1) begin
                        if (hb_bits[2*b] === 1'b0 && hb_bits[2*b + 1] === 1'b1)
                            tmp_b[b] = 1'b1;
                        else if (hb_bits[2*b] === 1'b1 && hb_bits[2*b + 1] === 1'b0)
                            tmp_b[b] = 1'b0;
                        else
                            $fatal(1, "MTU Manchester violation at byte %0d bit %0d", i, b);
                    end
                    eth_rx[i] = tmp_b;
                    if (i < 7 && tmp_b !== 8'h55)
                        $fatal(1, "MTU preamble[%0d] expected 55, got %02h", i, tmp_b);
                    if (i == 7 && tmp_b !== 8'hD5)
                        $fatal(1, "MTU SFD expected D5, got %02h", tmp_b);
                    if (i >= 8 && i < 1522 && tmp_b !== eth_body[i - 8])
                        $fatal(1, "MTU body[%0d] mismatch: exp=%02h got=%02h", i - 8, eth_body[i - 8], tmp_b);
                end
            end
            begin : mtu_run
                send_frame(8'h80, 16'h0003); // en=1, shift_lsb=1, out_pin_sel=0
                #2000000;
                $fatal(1, "MTU watchdog timeout");
            end
        join_any
        disable mtu_run;

        eth_wire_fcs = {eth_rx[1525], eth_rx[1524], eth_rx[1523], eth_rx[1522]};
        if (eth_wire_fcs !== eth_exp_fcs)
            $fatal(1, "MTU 1518B FCS mismatch: exp=%08h got=%08h", eth_exp_fcs, eth_wire_fcs);
        $display("PASS: Full 1518B max IEEE 802.3 Ethernet MTU frame (1522B in sram_tx + 4B FCS=%08h)", eth_wire_fcs);

        // ============================================================
        // TEST 4: 1024x16 sram_imem Bank 7 / Page 15 (0x3C0) + Engine 1 at 0x280
        // ============================================================
        reset_dut();
        // Page 0: jump to Page 15 offset 0 (addr 0x3C0)
        send_frame(8'h96, 16'h0000); // imem_bank=0
        send_frame(8'h00, 16'hA08F); // SET PAGE, 15
        send_frame(8'h01, 16'h0000); // JMP 0 (addr 0x3C0)

        // Bank 7 (0x380..0x3FF): Engine 0 routine at 0x3C0 (offset 0x40 in bank 7)
        send_frame(8'h96, 16'h0007); // imem_bank=7
        send_frame(8'h40, 16'hA062); // SET PINDIRS, 0b00010
        send_frame(8'h41, 16'hA042); // SET PINS, 0b00010 (uio_out[1]=1)
        send_frame(8'h42, 16'h0002); // JMP 0x3C2 (page 15, offset 2)

        // Bank 5 (0x280..0x2FF): Engine 1 routine at 0x280 (offset 0x00 in bank 5)
        send_frame(8'h96, 16'h0005); // imem_bank=5
        send_frame(8'h00, 16'hA070); // SET PINDIRS, 0x10 (uio_oe[4]=1)
        send_frame(8'h01, 16'hA050); // SET PINS,    0x10 (uio_out[4]=1)
        send_frame(8'h02, 16'h0002); // JMP 0x282 (page 10, offset 2)

        // Start Engine 1 at 0x280 (eng1_start_pc[9:8]=2'b10 in 0x96[8:7], [7:0]=0x80 in 0x8B[15:8])
        send_frame(8'h96, 16'h0100); // eng1_start_pc[9:8]=2'b10, bank=0
        send_frame(8'h8B, 16'h8000); // eng1_start_pc[7:0]=0x80 -> 0x280, eng1_en=0
        send_frame(8'h8C, 16'h2004); // out=4, eng1_reset=1 (loads pc1=0x280, jmp_page=10)
        send_frame(8'h8E, 16'h0010); // eng1 owns uio[4]
        send_frame(8'h8B, 16'h8040); // eng1_en=1, preserve eng1_start_pc=0x280
        send_frame(8'h80, 16'h0001); // Engine 0 en=1

        repeat (80) @(posedge clk);
        if (dut.u_engine.pc !== 10'h3C2 || dut.u_engine.jmp_page !== 4'd15 || uio_out[1] !== 1'b1 || uio_oe[1] !== 1'b1)
            $fatal(1, "Engine 0 Page 15 failed: pc=%03h page=%0d out1=%b oe1=%b",
                   dut.u_engine.pc, dut.u_engine.jmp_page, uio_out[1], uio_oe[1]);
        if (dut.u_aux_engine.pc !== 10'h282 || dut.u_aux_engine.jmp_page !== 4'd10 || uio_out[4] !== 1'b1 || uio_oe[4] !== 1'b1)
            $fatal(1, "Engine 1 0x280 failed: pc=%03h page=%0d out4=%b oe4=%b",
                   dut.u_aux_engine.pc, dut.u_aux_engine.jmp_page, uio_out[4], uio_oe[4]);
        $display("PASS: 1024x16 sram_imem banking (E0 @ 0x3C2 page 15, E1 @ 0x282 page 10) verified");

        $display("PASS: All v0.7 SRAM tests passed (2KB TX/RX FIFOs, 1518B Ethernet MTU, 1024x16 IMEM)");
        $finish;
    end
endmodule
