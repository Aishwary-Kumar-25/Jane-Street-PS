`timescale 1ns / 1ps

module tb_fifo_sync_xsim;
    reg clk = 1'b0;
    reg rst_n = 1'b0;
    reg ena = 1'b1;
    reg [7:0] ui_in = 8'h01;
    reg [7:0] uio_in = 8'h00;
    wire [7:0] uo_out;
    wire [7:0] uio_out;
    wire [7:0] uio_oe;

    reg [7:0] miso_byte;
    reg [7:0] status_byte;
    reg [7:0] count_byte;
    reg [7:0] expected_tx [0:3];
    reg [7:0] rx_uart_byte = 8'h5A;
    reg loopback_en = 1'b0;
    integer i;
    integer b;

    always #10 clk = ~clk;

    // Optional SPI MOSI->MISO loopback on uio[1]->uio[3]
    wire [7:0] dut_uio_in = loopback_en ? {uio_in[7:4], uio_out[1], uio_in[2:0]} : uio_in;

    tt_um_electronics_club_iitk dut (
        .ui_in  (ui_in),
        .uo_out (uo_out),
        .uio_in (dut_uio_in),
        .uio_out(uio_out),
        .uio_oe (uio_oe),
        .ena    (ena),
        .clk    (clk),
        .rst_n  (rst_n)
    );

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
            loopback_en = 1'b0;
            repeat (10) @(negedge clk);
            rst_n = 1'b1;
            repeat (5) @(negedge clk);
        end
    endtask

    task drive_uart_byte;
        input [7:0] val;
        integer k;
        begin
            // 8 ticks/bit * 16 sys clks/tick = 128 clks per UART bit
            // Start bit (LOW)
            uio_in[3] = 1'b0;
            repeat (128) @(posedge clk);
            // 8 data bits LSB-first
            for (k = 0; k < 8; k = k + 1) begin
                uio_in[3] = val[k];
                repeat (128) @(posedge clk);
            end
            // Stop bit (HIGH)
            uio_in[3] = 1'b1;
            repeat (128) @(posedge clk);
        end
    endtask

    initial begin
        // ============================================================
        // TEST 1: Multi-byte TX/RX FIFOs, PULL/PUSH BLOCK, IRQ, status
        // ============================================================
        reset_dut();

        expected_tx[0] = 8'hA5;
        expected_tx[1] = 8'h3C;
        expected_tx[2] = 8'hF0;
        expected_tx[3] = 8'h19;

        // Program 1: SPI loopback pulling from TX FIFO, pushing to RX FIFO, raising IRQ 1
        send_frame(8'h00, 16'hA067); // SET PINDIRS, 0b00111
        send_frame(8'h01, 16'hA044); // SET PINS, 0b00100 (CS_N=1)
        send_frame(8'h02, 16'h8081); // PULL BLOCK
        send_frame(8'h03, 16'hA040); // SET PINS, 0b00000 (CS_N=0)
        send_frame(8'h04, 16'hA007); // SET X, 7
        send_frame(8'h05, 16'h6200); // OUT side 0
        send_frame(8'h06, 16'h4300); // IN side 1
        send_frame(8'h07, 16'h0245); // JMP X--, 5 side 0
        send_frame(8'h08, 16'hA044); // SET PINS, 0b00100 (CS_N=1)
        send_frame(8'h09, 16'h8001); // PUSH BLOCK
        send_frame(8'h0A, 16'hE001); // IRQ 1
        send_frame(8'h0B, 16'h0002); // JMP 2

        // Enable IRQ for RX non-empty (bit 3) and SW IRQ (bit 5) and OVF (bit 6)
        send_frame(8'h84, 16'h0068);
        if (uo_out[1] !== 1'b0)
            $fatal(1, "HOST_IRQ should be low initially");

        // Verify TX/RX empty flags via NOP peek (0xFF)
        spi_xfer_24(8'hFF, 16'h0000, miso_byte, status_byte, count_byte);
        if (status_byte[0] !== 1'b1 || status_byte[2] !== 1'b1 || count_byte !== 8'd0)
            $fatal(1, "Expected empty FIFOs initially, status=%02h count=%0d", status_byte, count_byte);

        // Enable engine with empty TX FIFO -> should stall at PULL BLOCK (PC=2)
        // Use clk_div=2 (3 sys clks/tick) so output FF + 2-FF input sync settle cleanly between OUT and IN
        loopback_en = 1'b1;
        send_frame(8'h81, 16'h0002); // clk_div = 2 (3 clks/tick)
        send_frame(8'h80, 16'h06C9); // en=1, MSB-first, out=1, in=3, jmp=3, sync_bypass=0
        repeat (40) @(posedge clk);
        if (dut.u_engine.pc !== 10'd2)
            $fatal(1, "Engine did not stall at PULL BLOCK (PC=%0d)", dut.u_engine.pc);

        // Push 4 bytes into TX FIFO; engine should wake up and loop them all back
        for (i = 0; i < 4; i = i + 1)
            send_frame(8'h83, {8'h00, expected_tx[i]});

        repeat (900) @(posedge clk);

        if (uo_out[1] !== 1'b1)
            $fatal(1, "HOST_IRQ did not assert after RX FIFO filled / IRQ 1");

        // Peek status without popping
        spi_xfer_24(8'hFF, 16'h0000, miso_byte, status_byte, count_byte);
        if (status_byte[0] !== 1'b1 || status_byte[2] !== 1'b0 || status_byte[5] !== 1'b1)
            $fatal(1, "Unexpected FIFO/IRQ status after loopback: %02h", status_byte);
        if (count_byte !== 8'd4)
            $fatal(1, "Expected 4 bytes in RX FIFO, saw %0d", count_byte);

        // Atomically read & pop all 4 bytes via 0x86
        for (i = 0; i < 4; i = i + 1) begin
            spi_xfer_24(8'h86, 16'h0000, miso_byte, status_byte, count_byte);
            if (miso_byte !== expected_tx[i])
                $fatal(1, "RX FIFO[%0d] expected %02h, got %02h", i, expected_tx[i], miso_byte);
        end

        // Clear SW IRQ and verify HOST_IRQ drops
        send_frame(8'h84, 16'h006C); // bit2=irq_sw_clr, keep irq_en bits [6,5,3]
        repeat (4) @(posedge clk);
        if (uo_out[1] !== 1'b0)
            $fatal(1, "HOST_IRQ did not clear after draining RX FIFO and clearing irq_sw");

        // ============================================================
        // TEST 2: TX FIFO overflow detection + clear (2048x8 SRAM FIFO)
        // ============================================================
        send_frame(8'h80, 16'h06C8); // Pause engine (en=0)
        for (i = 0; i < 2049; i = i + 1)
            send_frame(8'h83, {8'h00, i[7:0]});

        spi_xfer_24(8'hFF, 16'h0000, miso_byte, status_byte, count_byte);
        if (status_byte[1] !== 1'b1 || status_byte[6] !== 1'b1 || uo_out[1] !== 1'b1)
            $fatal(1, "Expected TX full + TX overflow + HOST_IRQ, status=%02h irq=%b",
                   status_byte, uo_out[1]);

        send_frame(8'h84, 16'h0069); // tx_fifo_clear (bit 0) + irq_en bits
        repeat (4) @(posedge clk);
        spi_xfer_24(8'hFF, 16'h0000, miso_byte, status_byte, count_byte);
        if (status_byte[0] !== 1'b1 || status_byte[6] !== 1'b0 || uo_out[1] !== 1'b0)
            $fatal(1, "TX FIFO clear did not reset empty/overflow flags, status=%02h", status_byte);

        // ============================================================
        // TEST 3: 2-FF sync & falling-edge resync UART RX (0x5A)
        // ============================================================
        reset_dut();
        uio_in[3] = 1'b1; // UART idle HIGH

        // Verify 2-FF synchronizer adds latency when sync_bypass=0
        send_frame(8'h80, 16'h06C8); // sync_bypass=0
        uio_in[3] = 1'b0;
        @(posedge clk);
        if (dut.u_engine.pin_in[3] !== 1'b1)
            $fatal(1, "Expected 2-FF sync to hold previous value on cycle 1");
        repeat (3) @(posedge clk);
        if (dut.u_engine.pin_in[3] !== 1'b0)
            $fatal(1, "Expected 2-FF sync to propagate new value after 2+ cycles");
        uio_in[3] = 1'b1;
        repeat (5) @(posedge clk);

        // Program 2: UART RX (8N1 LSB-first, 8 ticks/bit, clk_div=15)
        send_frame(8'h00, 16'h3C03); // WAIT 0, 3 [7]  (delay=7, pol=0, pin=3)
        send_frame(8'h01, 16'hA807); // SET X, 7  [2]  (delay=2 -> center of bit 0)
        send_frame(8'h02, 16'h5800); // IN        [6]  (1+6=7 ticks)
        send_frame(8'h03, 16'h0042); // JMP X--, 2     (1 tick -> 8 ticks/bit)
        send_frame(8'h04, 16'h8001); // PUSH BLOCK
        send_frame(8'h05, 16'h2083); // WAIT 1, 3      (wait stop bit HIGH)
        send_frame(8'h06, 16'h0000); // JMP 0

        send_frame(8'h81, 16'h000F); // clk_div = 15 (16 sys clks/tick)
        send_frame(8'h85, 16'h000F); // resync_div_reload = 15
        send_frame(8'h84, 16'h0008); // irq_en_rx_ne = 1
        // CTRL: en=1, shift_lsb=1, out=1, in=3, jmp=3, sync_bypass=0, resync_mode=01 (falling)
        send_frame(8'h80, 16'h26CB);

        // Introduce arbitrary phase offset before sending UART byte
        repeat (17) @(posedge clk);
        drive_uart_byte(rx_uart_byte);
        repeat (40) @(posedge clk);

        if (uo_out[1] !== 1'b1)
            $fatal(1, "HOST_IRQ did not assert after UART RX byte pushed to FIFO");

        spi_xfer_24(8'h86, 16'h0000, miso_byte, status_byte, count_byte);
        if (miso_byte !== rx_uart_byte)
            $fatal(1, "UART RX expected %02h, got %02h", rx_uart_byte, miso_byte);

        // ============================================================
        // TEST 4: Back-to-back PULL at clk_div=0, delay=0 (no double-pop)
        // ============================================================
        reset_dut();
        send_frame(8'h00, 16'h8081); // PULL BLOCK
        send_frame(8'h01, 16'h8081); // PULL BLOCK
        send_frame(8'h02, 16'h8081); // PULL BLOCK
        send_frame(8'h03, 16'h0003); // JMP 3 (halt)

        send_frame(8'h83, 16'h0011);
        send_frame(8'h83, 16'h0022);
        send_frame(8'h83, 16'h0033);
        send_frame(8'h81, 16'h0000); // clk_div = 0 (back-to-back every single clock!)

        // Enable and check OSR gets 0x11 -> 0x22 -> 0x33 sequentially, then halts at PC=3
        send_frame(8'h80, 16'h06C9);
        repeat (20) @(posedge clk);
        if (dut.u_engine.pc !== 10'd3)
            $fatal(1, "Back-to-back PULL did not reach halt PC=3 (PC=%0d)", dut.u_engine.pc);
        if (dut.u_engine.osr !== 8'h33)
            $fatal(1, "Back-to-back PULL final OSR expected 33, got %02h", dut.u_engine.osr);
        if (dut.u_tx_fifo.empty !== 1'b1)
            $fatal(1, "TX FIFO should be empty after 3 back-to-back PULLs");

        // ============================================================
        // TEST 5: Back-to-back PUSH BLOCK into full RX FIFO (no overflow)
        // ============================================================
        reset_dut();
        // Pre-fill RX FIFO with 15 bytes via engine pushing at clk_div=0
        send_frame(8'h00, 16'h8001); // PUSH BLOCK
        send_frame(8'h01, 16'h8001); // PUSH BLOCK
        send_frame(8'h02, 16'h0002); // JMP 2 (halt)
        send_frame(8'h81, 16'h0000); // clk_div = 0

        // Seed 2047 entries using forced writes inside testbench to test 2048-deep SRAM boundary precisely
        for (i = 0; i < 2047; i = i + 1) begin
            @(negedge clk);
            force dut.rx_fifo_push  = 1'b1;
            force dut.rx_fifo_wdata = i[7:0];
            @(posedge clk);
        end
        @(negedge clk);
        release dut.rx_fifo_push;
        release dut.rx_fifo_wdata;
        if (dut.u_rx_fifo.count !== 12'd2047)
            $fatal(1, "Expected RX FIFO count=2047 before boundary test, got %0d", dut.u_rx_fifo.count);

        // Enable engine: 1st PUSH fills slot 2048; 2nd PUSH BLOCK MUST stall at PC=1 without rx_ovf!
        send_frame(8'h80, 16'h06C9);
        repeat (20) @(posedge clk);
        if (dut.u_engine.pc !== 10'd1)
            $fatal(1, "2nd back-to-back PUSH BLOCK failed to stall at PC=1 (PC=%0d)", dut.u_engine.pc);
        if (dut.u_rx_fifo.full !== 1'b1 || dut.u_rx_fifo.overflow !== 1'b0)
            $fatal(1, "RX FIFO boundary failed: full=%b ovf=%b count=%0d",
                   dut.u_rx_fifo.full, dut.u_rx_fifo.overflow, dut.u_rx_fifo.count);

        // ============================================================
        // TEST 6: 0x86 RX_FIFO_POP race safety (empty at cs_falling)
        // ============================================================
        reset_dut();
        // Start 0x86 frame while RX FIFO is empty; push 0xAB mid-frame
        fork
            begin
                spi_xfer_24(8'h86, 16'h0000, miso_byte, status_byte, count_byte);
            end
            begin
                repeat (80) @(posedge clk);
                @(negedge clk);
                force dut.rx_fifo_push  = 1'b1;
                force dut.rx_fifo_wdata = 8'hAB;
                @(posedge clk);
                @(negedge clk);
                release dut.rx_fifo_push;
                release dut.rx_fifo_wdata;
            end
        join

        if (dut.u_rx_fifo.count !== 12'd1)
            $fatal(1, "0x86 race bug: mid-frame pushed byte was lost (count=%0d)", dut.u_rx_fifo.count);
        spi_xfer_24(8'h86, 16'h0000, miso_byte, status_byte, count_byte);
        if (miso_byte !== 8'hAB || dut.u_rx_fifo.count !== 12'd0)
            $fatal(1, "Expected 0xAB preserved after empty 0x86, got %02h count=%0d",
                   miso_byte, dut.u_rx_fifo.count);

        // ============================================================
        // TEST 7: sync_bypass=1 + resync_hit divider reload + multi-phase UART RX
        // ============================================================
        reset_dut();
        uio_in[3] = 1'b1;
        send_frame(8'h80, 16'h16C8); // sync_bypass=1
        @(negedge clk);
        uio_in[3] = 1'b0;
        #1;
        if (dut.u_engine.pin_in[3] !== 1'b0)
            $fatal(1, "sync_bypass=1 did not pass raw uio_in immediately");
        uio_in[3] = 1'b1;

        // Reload UART RX program with sync_bypass=0 and falling-edge resync across 4 phase offsets
        send_frame(8'h00, 16'h3C03); // WAIT 0, 3 [7]
        send_frame(8'h01, 16'hA807); // SET X, 7  [2]
        send_frame(8'h02, 16'h5800); // IN        [6]
        send_frame(8'h03, 16'h0042); // JMP X--, 2
        send_frame(8'h04, 16'h8001); // PUSH BLOCK
        send_frame(8'h05, 16'h2083); // WAIT 1, 3
        send_frame(8'h06, 16'h0000); // JMP 0
        send_frame(8'h81, 16'h000F); // clk_div = 15
        send_frame(8'h85, 16'h000F); // resync_div_reload = 15
        send_frame(8'h80, 16'h26CB); // en=1, shift_lsb=1, sync_bypass=0, resync_mode=01

        for (b = 0; b < 4; b = b + 1) begin
            repeat (b * 4 + 3) @(posedge clk);
            drive_uart_byte(8'hC3 ^ (b[7:0] * 8'h11));
            repeat (32) @(posedge clk);
            spi_xfer_24(8'h86, 16'h0000, miso_byte, status_byte, count_byte);
            if (miso_byte !== (8'hC3 ^ (b[7:0] * 8'h11)))
                $fatal(1, "Multi-phase UART RX[%0d] expected %02h, got %02h",
                       b, (8'hC3 ^ (b[7:0] * 8'h11)), miso_byte);
        end

        $display("PASS: All Upgrade 1 & 2 tests passed (incl. back-to-back FIFO, 0x86 race, sync_bypass, multi-phase UART RX)");

        // Test 8: Same-cycle tx_load + PULL must NOT drop the TX FIFO byte
        reset_dut();
        send_frame(8'h00, 16'h8081); // PULL BLOCK
        send_frame(8'h01, 16'h0001); // JMP 1 (halt)
        send_frame(8'h83, 16'h00D4); // Push 0xD4 into TX FIFO
        send_frame(8'h81, 16'h0000); // clk_div = 0
        @(negedge clk);
        force dut.tx_load = 1'b1;
        force dut.tx_data = 8'h77;
        force dut.en      = 1'b1;
        @(posedge clk);
        #1;
        release dut.tx_load;
        release dut.tx_data;
        release dut.en;
        if (dut.u_engine.osr !== 8'h77 || dut.u_tx_fifo.count !== 12'd1)
            $fatal(1, "tx_load + PULL collision dropped byte: osr=%02h tx_count=%0d",
                   dut.u_engine.osr, dut.u_tx_fifo.count);
        $display("PASS: tx_load + PULL collision preserved TX FIFO byte (osr=0x77, count=1)");
        $finish;
    end
endmodule
