`timescale 1ns / 1ps

// v0.6 verification at 60 MHz (16.666 ns period = 8.333 ns half-period):
//   1) BLE 1M Advertising Packet TX (Ch 37): 5 raw header bytes (Preamble + AA 0x8E89BED6)
//      + 11-byte PDU + 3-byte auto-appended CRC-24 (0xF2, 0x37, 0x94), PDU+CRC whitened
//      with x^7+x^4+1 seeded at 0x65. Strictly gapless 1.000 us/bit (60 clks/bit).
//   2) Full-packet BLE 1M Advertising RX with 32-bit Access-Address correlator (0x93..0x95):
//      feeds 3 noise bits + raw Preamble (0xAA) + raw AA (0x8E89BED6) + whitened PDU+CRC-24,
//      auto-arms de-whitening & CRC-24 on AA match, verifies exact 0x000000 CRC-24 residue
//      and rx_sync_locked via read_mode=011.
//   3) Exact 64-byte minimum IEEE 802.3 Ethernet MAC frame TX using the 128x8 TX FIFO
//      (7B preamble + 1B SFD + 60B body [14B header + 46B payload] = 68B preloaded,
//      + 4B auto-appended FCS = 64B MAC frame / 72B on wire = 1152 half-bits,
//      strictly gapless 50.0 ns/half-bit, differential pair checked on every half-bit).
//   4) Generic RX sync-word hunt checks: 8-bit LSB-first Ethernet SFD (0xD5) +
//      16-bit MSB-first sync word (0x2DD4).
module tb_ble_eth64_xsim;
    reg clk = 1'b0;
    reg rst_n = 1'b0;
    reg ena = 1'b1;
    reg [7:0] ui_in = 8'h01;
    reg [7:0] uio_in = 8'h00;
    wire [7:0] uo_out;
    wire [7:0] uio_out;
    wire [7:0] uio_oe;

    // 60 MHz clock: period = 16.666 ns (half-period 8.333 ns)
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

    integer i, b, j;
    integer ble_bit_cnt;
    integer eth_hb_cnt;
    time    ble_bit_time [0:151];
    reg     ble_bits     [0:151];
    reg [7:0] ble_raw_pkt [0:15];
    reg [7:0] ble_wire_rx [0:18];
    reg [7:0] ble_exp_wire[0:18];
    reg [7:0] ble_pdu     [0:10];
    reg [23:0] ble_exp_crc;

    reg [7:0] eth_body     [0:59];
    reg [7:0] eth_tx_bytes [0:67];
    reg [7:0] eth_dec_bytes[0:71];
    reg       eth_hb_p     [0:1151];
    reg       eth_hb_n     [0:1151];
    time      eth_hb_time  [0:1151];
    reg [31:0] eth_exp_fcs;
    reg [31:0] eth_wire_fcs;

    reg [7:0] miso_d, miso_s, miso_c;
    reg [15:0] rd_lo, rd_hi;

    // Pure Verilog-2001 packed-vector helpers (iverilog -g2012 safe)
    function [23:0] ble_crc24_step;
        input [23:0] c;
        input        bit_in;
        reg fb;
        begin
            fb = c[0] ^ bit_in;
            ble_crc24_step = {1'b0, c[23:1]} ^ (fb ? 24'hDA6000 : 24'h000000);
        end
    endfunction

    function [6:0] ble_whiten_step;
        input [6:0] s;
        begin
            ble_whiten_step = {1'b0, s[6:1]} ^ (s[0] ? 7'h44 : 7'h00);
        end
    endfunction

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

    reg [6:0] w_ref;
    reg [7:0] w_byte;
    reg [7:0] tmp_b;
    reg [23:0] ble_crc_raw;
    time dt;

    initial begin
        // ============================================================
        // TEST 1: BLE 1M Advertising Packet TX (Ch 37, gapless 1.000 us/bit)
        // ============================================================
        reset_dut();

        // Build ADV_IND-style 11-byte PDU
        ble_pdu[0]  = 8'h40; ble_pdu[1]  = 8'h09;
        ble_pdu[2]  = 8'h01; ble_pdu[3]  = 8'h02; ble_pdu[4]  = 8'h03;
        ble_pdu[5]  = 8'h04; ble_pdu[6]  = 8'h05; ble_pdu[7]  = 8'h06;
        ble_pdu[8]  = 8'h41; ble_pdu[9]  = 8'h42; ble_pdu[10] = 8'h43;

        // Compute expected BLE CRC-24 (reflected poly 0xDA6000, reflected seed 0xAAAAAA, xorout=0)
        ble_exp_crc = 24'hAAAAAA;
        for (i = 0; i < 11; i = i + 1) begin
            tmp_b = ble_pdu[i];
            for (b = 0; b < 8; b = b + 1)
                ble_exp_crc = ble_crc24_step(ble_exp_crc, tmp_b[b]);
        end
        if (ble_exp_crc !== 24'h9437F2)
            $fatal(1, "BLE CRC-24 ref mismatch: %06h", ble_exp_crc);

        // Assemble raw TX FIFO payload (16 bytes: Preamble + AA + 11B PDU)
        ble_raw_pkt[0] = 8'hAA;
        ble_raw_pkt[1] = 8'hD6; ble_raw_pkt[2] = 8'hBE; ble_raw_pkt[3] = 8'h89; ble_raw_pkt[4] = 8'h8E;
        for (i = 0; i < 11; i = i + 1)
            ble_raw_pkt[5 + i] = ble_pdu[i];

        // Compute expected on-wire bytes: first 5 raw, next 11 PDU + 3 CRC-24 whitened (ch 37 = 0x65)
        for (i = 0; i < 5; i = i + 1)
            ble_exp_wire[i] = ble_raw_pkt[i];
        w_ref = 7'h65;
        for (i = 0; i < 14; i = i + 1) begin
            if (i < 11)      tmp_b = ble_pdu[i];
            else if (i == 11) tmp_b = ble_exp_crc[7:0];
            else if (i == 12) tmp_b = ble_exp_crc[15:8];
            else              tmp_b = ble_exp_crc[23:16];
            w_byte = 8'd0;
            for (b = 0; b < 8; b = b + 1) begin
                w_byte[b] = tmp_b[b] ^ w_ref[0];
                w_ref = ble_whiten_step(w_ref);
            end
            ble_exp_wire[5 + i] = w_byte;
        end

        // Load ble_adv_tx program (23 instructions at 0x00..0x16)
        send_frame(8'h00, 16'hA062); // SET PINDIRS, 0b00010
        send_frame(8'h01, 16'hA040); // SET PINS, 0
        send_frame(8'h02, 16'h8081); // PULL BLOCK
        for (i = 0; i < 19; i = i + 1)
            send_frame(8'h03 + i[7:0], 16'h6008); // OUT 8
        send_frame(8'h16, 16'hA040); // SET PINS, 0
        send_frame(8'h17, 16'h0017); // JMP halt

        // Preload 16 bytes into TX FIFO
        for (i = 0; i < 16; i = i + 1)
            send_frame(8'h83, {8'h00, ble_raw_pkt[i]});

        // Configure BLE CRC-24 + Ch 37 whitening + auto-skip 5B + auto-append 3B
        send_frame(8'h88, 16'h6000); // poly[15:0]
        send_frame(8'h89, 16'h00DA); // poly[31:16] -> 0x00DA6000
        send_frame(8'h90, 16'hAAAA); // seed[15:0]
        send_frame(8'h91, 16'h00AA); // seed[31:16] -> 0x00AAAAAA
        send_frame(8'h8A, 16'h0077); // width_m1=23, lsb_first=1, crc_en=1
        send_frame(8'h87, 16'h0500); // NRZ, crc_tx_en=1, crc_xorout=0, coder_reset=1
        // 0x92: seed=0x65, whiten_tx_en=1(bit7), whiten_rx_en=0, whiten_reset=1(bit9), crc_use_seed=1(bit10), whiten_auto_skip=1(bit11)
        send_frame(8'h92, 16'h0EE5);
        // 0x8F: skip_bytes=5, crc_auto_en=1(bit5), append_cnt_m1=2(bits7:6 -> 3B), crc_auto_reset=1(bit8)
        send_frame(8'h8F, 16'h01A5);
        send_frame(8'h8B, 16'h0004); // auto_pull_en=1
        send_frame(8'h81, 16'd59);   // clk_div=59 (60 clks/bit @ 60 MHz = 1.000 us/bit)

        ble_bit_cnt = 0;
        fork
            begin : ble_capture
                while (ble_bit_cnt < 152) begin
                    @(posedge clk);
                    if (dut.u_engine.is_out_op) begin
                        #1;
                        ble_bits[ble_bit_cnt]     = uio_out[1];
                        ble_bit_time[ble_bit_cnt] = $time;
                        ble_bit_cnt = ble_bit_cnt + 1;
                    end
                end
            end
            begin : ble_start
                send_frame(8'h80, 16'h000B); // en=1, shift_lsb=1, out_pin_sel=1
                #500000;
                $fatal(1, "BLE TX watchdog timeout (captured %0d/152 bits)", ble_bit_cnt);
            end
        join_any
        disable ble_start;

        // Verify STRICTLY gapless 1.000 us/bit (60 * 16.666 ns = 999.96 ns) across ALL 151 boundaries
        for (i = 1; i < 152; i = i + 1) begin
            dt = ble_bit_time[i] - ble_bit_time[i-1];
            if (dt < 995 || dt > 1005)
                $fatal(1, "BLE timing gap at bit %0d: dt=%0t ns (expected ~1000 ns)", i, dt);
        end

        // Reconstruct and verify all 19 on-wire bytes (5 raw + 11 whitened PDU + 3 whitened CRC-24)
        for (i = 0; i < 19; i = i + 1) begin
            tmp_b = 8'd0;
            for (b = 0; b < 8; b = b + 1)
                tmp_b[b] = ble_bits[i*8 + b];
            ble_wire_rx[i] = tmp_b;
            if (tmp_b !== ble_exp_wire[i])
                $fatal(1, "BLE wire byte[%0d] expected %02h, got %02h", i, ble_exp_wire[i], tmp_b);
        end
        $display("PASS: BLE 1M Advertising TX Ch37: 19 gapless bytes @ 1.000 us/bit (raw Preamble+AA, whitened PDU+CRC24 F2/37/94)");

        // ============================================================
        // TEST 2: Full-Packet BLE 1M RX (noise + Preamble + AA 0x8E89BED6 -> auto-arm de-whiten + CRC-24)
        // ============================================================
        reset_dut();
        // Program: IN 8 x14 (with auto_push_en=1) -> halt
        // First IN 8 hunts continuously without advancing PC until Access Address matches!
        for (i = 0; i < 14; i = i + 1)
            send_frame(i[7:0], 16'h4008); // IN 8
        send_frame(8'h0E, 16'h000E);      // JMP halt

        send_frame(8'h88, 16'h6000);
        send_frame(8'h89, 16'h00DA);
        send_frame(8'h90, 16'hAAAA);
        send_frame(8'h91, 16'h00AA);
        send_frame(8'h8A, 16'h0077); // width_m1=23, lsb_first=1, crc_en=1
        // WHITEN_CFG: seed=0x65, whiten_rx_en=1(bit8), whiten_reset=1(bit9), crc_use_seed=1(bit10)
        send_frame(8'h92, 16'h0765);
        // CODER_CFG: NRZ, crc_rx_en=1(bit11), crc_xorout=0 (CRC init+enable auto-armed by AA match)
        send_frame(8'h87, 16'h0800);
        // RX_SYNC_WORD = 0x8E89BED6 (BLE advertising Access Address)
        send_frame(8'h93, 16'hBED6);
        send_frame(8'h94, 16'h8E89);
        // RX_SYNC_CFG (0x95): len_m1=31 (32b), rx_sync_en=1(bit5), rx_sync_reset=1(bit6), rx_sync_auto_arm=1(bit7)
        send_frame(8'h95, 16'h00FF);
        send_frame(8'h8B, 16'h0002); // auto_push_en=1
        send_frame(8'h81, 16'd7);    // clk_div=7 (8 clks/bit)

        // Drive 3 leading noise bits + ALL 19 on-wire bytes (Preamble + AA + whitened PDU + CRC-24 = 155 bits)
        fork
            begin : ble_rx_drive
                reg [7:0] drv_b;
                integer   nb;
                reg [2:0] noise_bits;
                noise_bits = 3'b101;
                for (nb = 0; nb < 3; nb = nb + 1) begin
                    uio_in[3] = noise_bits[nb];
                    wait (dut.u_engine.is_in_op);
                    @(posedge clk);
                    @(negedge clk);
                end
                for (i = 0; i < 19; i = i + 1) begin
                    drv_b = ble_wire_rx[i];
                    for (b = 0; b < 8; b = b + 1) begin
                        uio_in[3] = drv_b[b];
                        wait (dut.u_engine.is_in_op);
                        @(posedge clk);
                        @(negedge clk);
                        if ((i < 4 || (i == 4 && b < 7)) && dut.u_engine.rx_sync_locked !== 1'b0)
                            $fatal(1, "BLE RX falsely locked before Access Address end (byte %0d bit %0d)", i, b);
                        if (i == 4 && b == 7 && dut.u_engine.rx_sync_locked !== 1'b1)
                            $fatal(1, "BLE RX failed to lock on exact final bit of Access Address");
                    end
                end
            end
            begin : ble_rx_run
                uio_in[3] = 1'b1;
                repeat (4) @(posedge clk);
                // CTRL: en=1, shift_lsb=1, in_pin_sel=3, sync_bypass=1 (exact lock to TB bit edge)
                send_frame(8'h80, 16'h10C3);
                repeat (1600) @(posedge clk);
            end
        join

        // Confirm rx_sync_locked is visible via read_mode=011 (bit 17 -> miso_d[1])
        send_frame(8'h8A, 16'h1877); // read_mode=011
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        if (miso_d[1] !== 1'b1)
            $fatal(1, "BLE RX rx_sync_locked not set in read_mode=011 (miso_d=%02h)", miso_d);
        send_frame(8'h8A, 16'h0077); // restore read_mode=000 for 0x86 FIFO pops

        // Read back all 14 decoded bytes via 0x86 and verify match to unwhitened PDU + CRC-24
        for (i = 0; i < 14; i = i + 1) begin
            spi_xfer_24(8'h86, 16'h0000, miso_d, miso_s, miso_c);
            if (i < 11)      tmp_b = ble_pdu[i];
            else if (i == 11) tmp_b = ble_exp_crc[7:0];
            else if (i == 12) tmp_b = ble_exp_crc[15:8];
            else              tmp_b = ble_exp_crc[23:16];
            if (miso_d !== tmp_b)
                $fatal(1, "BLE RX dewhitened byte[%0d] expected %02h, got %02h", i, tmp_b, miso_d);
        end

        // Check hardware CRC-24 residue == 0x000000 (read_mode 001 = CRC[15:0], 010 = CRC[31:16])
        send_frame(8'h8A, 16'h0877); // read_mode=001
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        rd_lo = {miso_d, miso_s};
        send_frame(8'h8A, 16'h1077); // read_mode=010
        spi_xfer_24(8'hFF, 16'h0000, miso_d, miso_s, miso_c);
        rd_hi = {miso_d, miso_s};
        ble_crc_raw = {rd_hi[7:0], rd_lo};
        if (ble_crc_raw !== 24'h000000)
            $fatal(1, "BLE RX CRC-24 residue expected 000000, got %06h", ble_crc_raw);
        $display("PASS: Full-packet BLE 1M RX (noise + Preamble + AA 0x8E89BED6) auto-locked, de-whitened 14B, CRC-24 residue=0x000000");

        // ============================================================
        // TEST 3: Exact 64-byte Minimum IEEE 802.3 Ethernet MAC Frame (128x8 TX FIFO)
        // ============================================================
        reset_dut();

        // Build 60-byte Ethernet MAC body (14B header + 46B payload); + 4B FCS = 64B min MAC frame
        eth_body[0]=8'hFF; eth_body[1]=8'hFF; eth_body[2]=8'hFF; eth_body[3]=8'hFF; eth_body[4]=8'hFF; eth_body[5]=8'hFF;
        eth_body[6]=8'h02; eth_body[7]=8'h4A; eth_body[8]=8'h53; eth_body[9]=8'h00; eth_body[10]=8'h01; eth_body[11]=8'h02;
        eth_body[12]=8'h08; eth_body[13]=8'h00;
        for (i = 14; i < 60; i = i + 1)
            eth_body[i] = (i[7:0] * 8'h05) ^ 8'hA3;

        // Body-only IEEE 802.3 CRC-32 (60 bytes)
        eth_exp_fcs = 32'hFFFF_FFFF;
        for (i = 0; i < 60; i = i + 1) begin
            tmp_b = eth_body[i];
            for (b = 0; b < 8; b = b + 1)
                eth_exp_fcs = eth_crc32_step(eth_exp_fcs, tmp_b[b]);
        end
        eth_exp_fcs = ~eth_exp_fcs;

        for (i = 0; i < 7; i = i + 1) eth_tx_bytes[i] = 8'h55;
        eth_tx_bytes[7] = 8'hD5;
        for (i = 0; i < 60; i = i + 1) eth_tx_bytes[8 + i] = eth_body[i];

        // Load eth_64b_tx program (78 instructions at 0x00..0x4D)
        send_frame(8'h00, 16'hA063); // SET PINDIRS, 0b00011
        send_frame(8'h01, 16'hA040); // SET PINS, 0
        send_frame(8'h02, 16'h8081); // PULL BLOCK
        for (i = 0; i < 72; i = i + 1)
            send_frame(8'h03 + i[7:0], 16'h6008); // OUT 8 (7 preamble + 1 SFD + 60 body + 4 FCS)
        send_frame(8'h4B, 16'hA040); // SET PINS, 0
        send_frame(8'h4C, 16'hA081); // SET PAGE, 1
        send_frame(8'h4D, 16'h000D); // JMP halt (page 1, offset 0x0D -> 0x4D)

        // Preload ALL 68 bytes into the 128x8 TX FIFO in a single burst
        for (i = 0; i < 68; i = i + 1)
            send_frame(8'h83, {8'h00, eth_tx_bytes[i]});

        // Verify TX FIFO holds 68 bytes cleanly without full/overflow
        if (dut.u_tx_fifo.count !== 12'd68 || dut.u_tx_fifo.overflow !== 1'b0)
            $fatal(1, "Expected TX FIFO count=68 ovf=0, got count=%0d ovf=%b",
                   dut.u_tx_fifo.count, dut.u_tx_fifo.overflow);

        // Configure 10BASE-T Manchester + diff TX + auto-CRC skip 8B + append 4B FCS
        send_frame(8'h88, 16'h8320);
        send_frame(8'h89, 16'hEDB8);
        send_frame(8'h8A, 16'h007F); // width_m1=31, lsb_first=1, crc_en=1
        // CODER_CFG: Manchester(10), coder_inv=0, diff_tx_en=1(bit3), coder_reset=1(bit8),
        //            crc_tx_en=1(bit10), crc_init_ones=1(bit13), crc_xorout=1(bit14)
        send_frame(8'h87, 16'h650A);
        send_frame(8'h92, 16'h0000); // whitening off, crc_use_seed=0 (legacy all-1s)
        // 0x8F: skip_bytes=8, auto_en=1(bit5), append_cnt_m1=3(bits7:6 -> 4B), reset=1(bit8)
        send_frame(8'h8F, 16'h01E8);
        send_frame(8'h8B, 16'h0004); // auto_pull_en=1
        send_frame(8'h81, 16'd2);    // clk_div=2 (3 clks/half-bit @ 60 MHz = 50.0 ns)

        eth_hb_cnt = 0;
        fork
            begin : eth_capture
                while (eth_hb_cnt < 1152) begin
                    @(posedge clk);
                    if (dut.u_engine.is_out_op) begin
                        #1;
                        eth_hb_p[eth_hb_cnt]    = uio_out[0];
                        eth_hb_n[eth_hb_cnt]    = uio_out[1];
                        eth_hb_time[eth_hb_cnt] = $time;
                        eth_hb_cnt = eth_hb_cnt + 1;
                    end
                end
            end
            begin : eth_start
                send_frame(8'h80, 16'h0003); // en=1, shift_lsb=1, out_pin_sel=0
                #200000;
                $fatal(1, "Eth 64B TX watchdog timeout (captured %0d/1152 half-bits)", eth_hb_cnt);
            end
        join_any
        disable eth_start;

        // Verify STRICTLY gapless 50.0 ns half-bits across ALL 1151 boundaries + differential complementarity
        for (i = 0; i < 1152; i = i + 1) begin
            if (eth_hb_n[i] !== ~eth_hb_p[i])
                $fatal(1, "Eth diff pair violation at half-bit %0d: p=%b n=%b", i, eth_hb_p[i], eth_hb_n[i]);
            if (i > 0) begin
                dt = eth_hb_time[i] - eth_hb_time[i-1];
                if (dt < 49 || dt > 51)
                    $fatal(1, "Eth timing gap at half-bit %0d: dt=%0t ns (expected ~50 ns)", i, dt);
            end
        end

        // Decode IEEE 802.3 Manchester (1 -> 01, 0 -> 10) for all 72 on-wire bytes (8B hdr + 60B body + 4B FCS)
        for (i = 0; i < 72; i = i + 1) begin
            tmp_b = 8'd0;
            for (b = 0; b < 8; b = b + 1) begin
                j = (i*8 + b)*2;
                if (eth_hb_p[j] === 1'b0 && eth_hb_p[j+1] === 1'b1)
                    tmp_b[b] = 1'b1;
                else if (eth_hb_p[j] === 1'b1 && eth_hb_p[j+1] === 1'b0)
                    tmp_b[b] = 1'b0;
                else
                    $fatal(1, "Eth Manchester violation at byte %0d bit %0d: %b%b", i, b, eth_hb_p[j], eth_hb_p[j+1]);
            end
            eth_dec_bytes[i] = tmp_b;
            if (i < 68 && tmp_b !== eth_tx_bytes[i])
                $fatal(1, "Eth byte[%0d] mismatch: exp=%02h got=%02h", i, eth_tx_bytes[i], tmp_b);
        end

        eth_wire_fcs = {eth_dec_bytes[71], eth_dec_bytes[70], eth_dec_bytes[69], eth_dec_bytes[68]};
        if (eth_wire_fcs !== eth_exp_fcs)
            $fatal(1, "Eth 64B FCS mismatch: expected %08h, got %08h", eth_exp_fcs, eth_wire_fcs);
        $display("PASS: Exact 64B minimum IEEE 802.3 MAC frame (60B body + 4B FCS; 72B = 1152 half-bits @ 50.0 ns, zero gaps, FCS=%08h)", eth_wire_fcs);

        // ============================================================
        // TEST 4a: 8-bit LSB-first Ethernet SFD (0xD5) sync-word hunt
        // ============================================================
        reset_dut();
        for (i = 0; i < 4; i = i + 1)
            send_frame(i[7:0], 16'h4008); // IN 8
        send_frame(8'h04, 16'h0004);      // JMP halt
        send_frame(8'h93, 16'h00D5);      // SFD
        send_frame(8'h94, 16'h0000);
        send_frame(8'h95, 16'h00E7);      // len_m1=7 (8b), en=1, reset=1, auto_arm=1
        send_frame(8'h8B, 16'h0002);      // auto_push_en=1
        send_frame(8'h81, 16'd7);
        fork
            begin : sfd_drv
                reg [7:0] sseq [0:7];
                sseq[0]=8'h55; sseq[1]=8'h55; sseq[2]=8'h55; sseq[3]=8'hD5;
                sseq[4]=8'hDE; sseq[5]=8'hAD; sseq[6]=8'hBE; sseq[7]=8'hEF;
                for (i = 0; i < 8; i = i + 1)
                    for (b = 0; b < 8; b = b + 1) begin
                        uio_in[3] = sseq[i][b];
                        wait (dut.u_engine.is_in_op);
                        @(posedge clk);
                        @(negedge clk);
                    end
            end
            begin : sfd_run
                uio_in[3] = 1'b1;
                repeat (4) @(posedge clk);
                send_frame(8'h80, 16'h10C3); // en=1, shift_lsb=1, in=3, sync_bypass=1
                repeat (700) @(posedge clk);
            end
        join
        begin : sfd_chk
            reg [7:0] exp4 [0:3];
            exp4[0]=8'hDE; exp4[1]=8'hAD; exp4[2]=8'hBE; exp4[3]=8'hEF;
            for (i = 0; i < 4; i = i + 1) begin
                spi_xfer_24(8'h86, 16'h0000, miso_d, miso_s, miso_c);
                if (miso_d !== exp4[i])
                    $fatal(1, "SFD sync RX byte[%0d] expected %02h, got %02h", i, exp4[i], miso_d);
            end
        end

        // ============================================================
        // TEST 4b: 16-bit MSB-first sync-word hunt (0x2DD4)
        // ============================================================
        reset_dut();
        for (i = 0; i < 2; i = i + 1)
            send_frame(i[7:0], 16'h4008); // IN 8
        send_frame(8'h02, 16'h0002);      // JMP halt
        send_frame(8'h93, 16'h2DD4);      // 16-bit sync word
        send_frame(8'h94, 16'h0000);
        send_frame(8'h95, 16'h00EF);      // len_m1=15 (16b), en=1, reset=1, auto_arm=1
        send_frame(8'h8B, 16'h0002);      // auto_push_en=1
        send_frame(8'h81, 16'd7);
        fork
            begin : msb_drv
                reg [7:0] mseq [0:4];
                mseq[0]=8'hAA; mseq[1]=8'h2D; mseq[2]=8'hD4; mseq[3]=8'hCA; mseq[4]=8'hFE;
                for (i = 0; i < 5; i = i + 1)
                    for (b = 7; b >= 0; b = b - 1) begin
                        uio_in[3] = mseq[i][b];
                        wait (dut.u_engine.is_in_op);
                        @(posedge clk);
                        @(negedge clk);
                    end
            end
            begin : msb_run
                uio_in[3] = 1'b1;
                repeat (4) @(posedge clk);
                send_frame(8'h80, 16'h10C1); // en=1, shift_lsb=0 (MSB-first), in=3, sync_bypass=1
                repeat (500) @(posedge clk);
            end
        join
        spi_xfer_24(8'h86, 16'h0000, miso_d, miso_s, miso_c);
        if (miso_d !== 8'hCA)
            $fatal(1, "MSB sync RX byte[0] expected CA, got %02h", miso_d);
        spi_xfer_24(8'h86, 16'h0000, miso_d, miso_s, miso_c);
        if (miso_d !== 8'hFE)
            $fatal(1, "MSB sync RX byte[1] expected FE, got %02h", miso_d);
        $display("PASS: RX sync-word hunt verified (8b LSB-first SFD 0xD5 + 16b MSB-first 0x2DD4)");

        // ============================================================
        // TEST 5a: whiten_auto_skip=1 with crc_auto_en=0 must NOT strand whiten_tx_active=0
        // ============================================================
        reset_dut();
        send_frame(8'h8F, 16'h0105); // skip_bytes=5, crc_auto_en=0, crc_auto_reset=1
        send_frame(8'h92, 16'h0AE5); // seed=0x65, tx_en=1, reset=1, whiten_auto_skip=1
        repeat (4) @(posedge clk);
        if (dut.u_engine.whiten_tx_active !== 1'b1)
            $fatal(1, "Fault 1 regression: whiten_tx_active stuck at 0 when crc_auto_en=0 (after whiten_reset)");
        send_frame(8'h8F, 16'h0105); // crc_auto_reset again with crc_auto_en=0
        repeat (4) @(posedge clk);
        if (dut.u_engine.whiten_tx_active !== 1'b1)
            $fatal(1, "Fault 1 regression: whiten_tx_active stuck at 0 when crc_auto_en=0 (after crc_auto_reset)");
        if (dut.u_engine.crc_run_en !== 1'b1)
            $fatal(1, "Fault 1b regression: crc_run_en cleared by crc_auto_reset when crc_auto_en=0");
        // Also confirm crc_auto_reset with crc_auto_en=0 preserves manual crc_run_en=0
        force dut.u_engine.crc_run_en = 1'b0;
        @(posedge clk);
        release dut.u_engine.crc_run_en;
        send_frame(8'h8F, 16'h0105);
        repeat (4) @(posedge clk);
        if (dut.u_engine.crc_run_en !== 1'b0)
            $fatal(1, "Fault 1b regression: crc_auto_reset unexpectedly turned on manual crc_run_en=0");

        // ============================================================
        // TEST 5b: NRZI + bit_stuff_en hunting HDLC 0x7E flag (6 consecutive 1s)
        //          must NOT trip rx_stuff_now or line_err while hunting
        // ============================================================
        reset_dut();
        send_frame(8'h00, 16'h4008); // IN 8
        send_frame(8'h01, 16'h0001); // JMP halt
        send_frame(8'h87, 16'h0111); // NRZI(01), bit_stuff_en=1(bit4), coder_reset=1(bit8), nrzi_init=0
        send_frame(8'h93, 16'h007E); // HDLC flag 0x7E (01111110, 6 consecutive 1s!)
        send_frame(8'h94, 16'h0000);
        send_frame(8'h95, 16'h00E7); // len_m1=7 (8b), en=1, reset=1, auto_arm=1
        send_frame(8'h8B, 16'h0002); // auto_push_en=1
        send_frame(8'h81, 16'd7);
        fork
            begin : hdlc_drv
                reg [7:0] hseq [0:2];
                reg line_lvl;
                integer bi;
                hseq[0] = 8'hFF; // idle noise (8 raw 1s -> would falsely stuff if not suppressed!)
                hseq[1] = 8'h7E; // HDLC flag (6 ones)
                hseq[2] = 8'hA5; // payload byte (LSB-first)
                line_lvl = 1'b0;
                for (i = 0; i < 3; i = i + 1) begin
                    for (bi = 0; bi < 8; bi = bi + 1) begin
                        // NRZI (coder_inv=0): 0 toggles, 1 holds
                        if (hseq[i][bi] == 1'b0)
                            line_lvl = ~line_lvl;
                        uio_in[3] = line_lvl;
                        wait (dut.u_engine.is_in_op);
                        @(posedge clk);
                        @(negedge clk);
                    end
                end
            end
            begin : hdlc_run
                uio_in[3] = 1'b0;
                repeat (4) @(posedge clk);
                send_frame(8'h80, 16'h10C3); // en=1, shift_lsb=1, in=3, sync_bypass=1
                repeat (300) @(posedge clk);
            end
        join
        if (dut.u_engine.rx_sync_locked !== 1'b1 || dut.u_engine.line_err !== 1'b0)
            $fatal(1, "Fault 2 regression: HDLC NRZI sync failed (locked=%b line_err=%b)",
                   dut.u_engine.rx_sync_locked, dut.u_engine.line_err);
        spi_xfer_24(8'h86, 16'h0000, miso_d, miso_s, miso_c);
        if (miso_d !== 8'hA5)
            $fatal(1, "Fault 2 regression: HDLC payload expected A5, got %02h", miso_d);

        // ============================================================
        // TEST 5c: Real 2-FF synchronized (sync_bypass=0) free-running RX sync-word hunt
        //          (NO wait(is_in_op) - external driver runs independently at 16 clks/bit)
        // ============================================================
        reset_dut();
        for (i = 0; i < 2; i = i + 1)
            send_frame(i[7:0], 16'h4008); // IN 8
        send_frame(8'h02, 16'h0002);      // JMP halt
        send_frame(8'h93, 16'h2DD4);      // 16-bit MSB-first sync word
        send_frame(8'h94, 16'h0000);
        send_frame(8'h95, 16'h00EF);      // len_m1=15, en=1, reset=1, auto_arm=1
        send_frame(8'h8B, 16'h0002);      // auto_push_en=1
        send_frame(8'h81, 16'd15);        // clk_div=15 (16 clks/bit)
        uio_in[3] = 1'b1;
        send_frame(8'h80, 16'h00C1);      // en=1, shift_lsb=0, in=3, sync_bypass=0 (2-FF ON!)
        repeat (6) @(posedge clk);        // arbitrary phase offset
        begin : sync2ff_drv
            reg [7:0] fseq [0:4];
            fseq[0]=8'hAA; fseq[1]=8'h2D; fseq[2]=8'hD4; fseq[3]=8'hCA; fseq[4]=8'hFE;
            for (i = 0; i < 5; i = i + 1)
                for (b = 7; b >= 0; b = b - 1) begin
                    uio_in[3] = fseq[i][b];
                    repeat (16) @(posedge clk);
                end
        end
        repeat (48) @(posedge clk);
        if (dut.u_engine.rx_sync_locked !== 1'b1)
            $fatal(1, "Fault 4 regression: 2-FF sync_bypass=0 sync-word hunt failed to lock");
        spi_xfer_24(8'h86, 16'h0000, miso_d, miso_s, miso_c);
        if (miso_d !== 8'hCA)
            $fatal(1, "Fault 4 regression: 2-FF byte[0] expected CA, got %02h", miso_d);
        spi_xfer_24(8'h86, 16'h0000, miso_d, miso_s, miso_c);
        if (miso_d !== 8'hFE)
            $fatal(1, "Fault 4 regression: 2-FF byte[1] expected FE, got %02h", miso_d);

        // ============================================================
        // TEST 5d: bit_stuff_en=1 + whiten_rx_en=1 on valid stuffed 0 bit
        //          with whiten_rx_lfsr[0]==1 must NOT assert false line_err
        // ============================================================
        reset_dut();
        send_frame(8'h00, 16'h4008); // IN 8
        send_frame(8'h01, 16'h0001); // JMP halt
        send_frame(8'h87, 16'h0111); // NRZI(01), bit_stuff_en=1(bit4), thresh=6, coder_reset=1, nrzi_init=0
        send_frame(8'h92, 16'h0301); // seed=0x01 (bit0=1), whiten_rx_en=1(bit8), whiten_reset=1(bit9)
        send_frame(8'h81, 16'd7);
        fork
            begin : stw_drv
                reg [8:0] raw_bits; // 6 ones + 1 valid stuffed 0 + 2 zeros (LSB index 0 sent first)
                reg ll;
                integer bi;
                raw_bits = 9'b00_0_111111;
                ll = 1'b0;
                for (bi = 0; bi < 9; bi = bi + 1) begin
                    if (raw_bits[bi] == 1'b0)
                        ll = ~ll;
                    uio_in[3] = ll;
                    wait (dut.u_engine.is_in_op);
                    @(posedge clk);
                    @(negedge clk);
                end
            end
            begin : stw_run
                uio_in[3] = 1'b0;
                repeat (4) @(posedge clk);
                send_frame(8'h80, 16'h10C3); // en=1, shift_lsb=1, in=3, sync_bypass=1
                repeat (120) @(posedge clk);
            end
        join
        if (dut.u_engine.line_err !== 1'b0)
            $fatal(1, "Fault 3 regression: valid stuffed 0 bit with whiten_rx_en=1 raised false line_err");
        $display("PASS: Audit regression checks 5a-5d (auto_skip w/o crc_auto_en, HDLC NRZI hunt, 2-FF free-running sync, stuff+whiten)");

        $display("PASS: All v0.6 tests passed (BLE 1M Ch37 TX + full-packet RX + 64B min Eth + sync-word hunt)");
        $finish;
    end
endmodule
