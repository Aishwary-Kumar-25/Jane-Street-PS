`timescale 1ns / 1ps

module tb_v04_xsim;
    reg clk = 1'b0;
    reg rst_n = 1'b0;
    reg ena = 1'b1;
    reg [7:0] ui_in = 8'h01;
    reg [7:0] uio_in = 8'h00;
    wire [7:0] uo_out;
    wire [7:0] uio_out;
    wire [7:0] uio_oe;

    reg [7:0]  miso_b;
    reg [7:0]  st_b;
    reg [7:0]  cnt_b;
    reg [23:0] tx_stream;
    reg [15:0] rx_stream;
    reg [7:0]  e0_bits;
    reg [7:0]  e1_bits;
    integer i;
    integer e0_idx;
    integer e1_idx;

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

    // Watchdog timeout
    initial begin
        #5000000;
        $fatal(1, "WATCHDOG TIMEOUT in tb_v04_xsim (pc0=%0d, pc1=%0d)", dut.u_engine.pc, dut.u_aux_engine.pc);
    end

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
        // TEST 1: 256x16 IMEM banking + SET PAGE + cross-page JMP
        // ============================================================
        reset_dut();
        // Bank 0 (addresses 0..127)
        send_frame(8'h00, 16'hA083); // SET PAGE, 3
        send_frame(8'h01, 16'h0005); // JMP {3, 5} = 0xC5 (197)
        // Switch to bank 1 (addresses 128..255)
        send_frame(8'h8B, 16'h0001); // imem_bank = 1
        send_frame(8'h45, 16'hA01A); // addr 0xC5: SET X, 0x1A
        send_frame(8'h46, 16'h0006); // addr 0xC6: JMP {3, 6} = 0xC6 (halt)
        send_frame(8'h8B, 16'h0000); // back to bank 0

        send_frame(8'h81, 16'h0000); // clk_div = 0
        send_frame(8'h80, 16'h06C9); // en = 1
        repeat (20) @(posedge clk);
        if (dut.u_engine.pc !== 10'h0C6 || dut.u_engine.reg_x !== 8'h1A)
            $fatal(1, "Cross-page JMP failed: pc=%02h reg_x=%02h", dut.u_engine.pc, dut.u_engine.reg_x);
        $display("  [OK] Test 1: 256x16 IMEM bank + SET PAGE + cross-page JMP (pc=0x%02h, X=0x%02h)",
                 dut.u_engine.pc, dut.u_engine.reg_x);

        // ============================================================
        // TEST 2: Gapless OUT 8 + auto-pull streaming 3 bytes
        // ============================================================
        reset_dut();
        send_frame(8'h00, 16'hA062); // SET PINDIRS, 0b00010 (uio[1] output)
        send_frame(8'h01, 16'h6008); // OUT 8
        send_frame(8'h02, 16'h6008); // OUT 8
        send_frame(8'h03, 16'h6008); // OUT 8
        send_frame(8'h04, 16'h0004); // JMP 4 (halt)

        send_frame(8'h82, 16'h00A5); // OSR = 0xA5 (byte 0)
        send_frame(8'h83, 16'h003C); // TX FIFO byte 1
        send_frame(8'h83, 16'h0081); // TX FIFO byte 2
        send_frame(8'h8B, 16'h0004); // auto_pull_en = 1
        send_frame(8'h81, 16'h0001); // clk_div = 1

        tx_stream = 24'd0;
        fork
            begin
                send_frame(8'h80, 16'h06CB); // en=1, shift_lsb=1, out=1
            end
            begin
                for (i = 0; i < 24; i = i + 1) begin
                    @(posedge clk);
                    while (!dut.u_engine.is_out_op) @(posedge clk);
                    #1;
                    tx_stream[i] = uio_out[1];
                end
            end
        join
        if (tx_stream !== 24'h81_3C_A5)
            $fatal(1, "Gapless OUT 8 + auto-pull expected 813CA5, got %06h", tx_stream);
        if (dut.u_tx_fifo.empty !== 1'b1)
            $fatal(1, "TX FIFO not empty after auto-pull streaming");
        $display("  [OK] Test 2: Gapless OUT 8 + auto-pull = 0x%06h", tx_stream);

        // ============================================================
        // TEST 3: Gapless IN 8 + auto-push streaming 2 bytes -> RX FIFO
        // ============================================================
        reset_dut();
        send_frame(8'h00, 16'h4008); // IN 8
        send_frame(8'h01, 16'h4008); // IN 8
        send_frame(8'h02, 16'h0002); // JMP 2 (halt)
        send_frame(8'h8B, 16'h0002); // auto_push_en = 1
        send_frame(8'h81, 16'h0001); // clk_div = 1

        rx_stream = 16'hD2_69;
        fork
            begin
                send_frame(8'h80, 16'h16CB); // en=1, shift_lsb=1, in=3, sync_bypass=1
            end
            begin
                for (i = 0; i < 16; i = i + 1) begin
                    uio_in[3] = rx_stream[i];
                    @(posedge clk);
                    while (!dut.u_engine.is_in_op) @(posedge clk);
                end
            end
        join
        repeat (10) @(posedge clk);
        if (dut.u_rx_fifo.count !== 12'd2)
            $fatal(1, "Auto-push expected rx_fifo count=2, got %0d", dut.u_rx_fifo.count);
        spi_xfer_24(8'h86, 16'h0000, miso_b, st_b, cnt_b);
        if (miso_b !== 8'h69)
            $fatal(1, "Auto-push byte 0 expected 69, got %02h", miso_b);
        spi_xfer_24(8'h86, 16'h0000, miso_b, st_b, cnt_b);
        if (miso_b !== 8'hD2)
            $fatal(1, "Auto-push byte 1 expected D2, got %02h", miso_b);
        $display("  [OK] Test 3: Gapless IN 8 + auto-push = 0x69, 0xD2");

        // ============================================================
        // TEST 4: Concurrent dual-engine sharing 256x16 IMEM + read_mode=100 guard
        // ============================================================
        reset_dut();
        // Engine 0 program in bank 0 (addr 0): sends 0x55 on uio[1]
        send_frame(8'h00, 16'hA062); // SET PINDIRS, 0b00010 (uio[1])
        send_frame(8'h01, 16'h6008); // OUT 8
        send_frame(8'h02, 16'h0002); // JMP 2 (halt)

        // Engine 1 program in bank 1 (addr 0x80): sends 0xC3 on uio[4] (distinct from Engine 0's 0x55)
        send_frame(8'h8B, 16'h8001); // imem_bank = 1, PRESERVE eng1_start_pc = 0x80!
        send_frame(8'h00, 16'hA070); // addr 0x80: SET PINDIRS, 0b10000 (uio[4])
        send_frame(8'h01, 16'h6008); // addr 0x81: OUT 8
        send_frame(8'h02, 16'h0002); // addr 0x82: JMP {2, 2} = 0x82 (halt)

        send_frame(8'h82, 16'h0055); // Engine 0 OSR = 0x55
        send_frame(8'h81, 16'h0001); // Engine 0 clk_div = 1
        send_frame(8'h8D, 16'h0002); // Engine 1 clk_div = 2 (different rate!)
        send_frame(8'h8C, 16'h2004); // out=4, eng1_reset=1 (loads start_pc=0x80, jmp_page=2)
        send_frame(8'h8E, 16'hC310); // Engine 1 OSR=0xC3, eng1_pin_mask=8'h10 (owns uio[4] only)

        // Prove reset loaded upper bank address BEFORE enabling
        if (dut.u_aux_engine.pc !== 10'h080 || dut.u_aux_engine.jmp_page !== 4'd2)
            $fatal(1, "Engine 1 failed to reset to upper bank 0x80 (pc=%02h, jmp_page=%0d)",
                   dut.u_aux_engine.pc, dut.u_aux_engine.jmp_page);

        e0_bits = 8'd0;
        e1_bits = 8'd0;
        fork
            begin
                // Start Engine 1 at PC=0x80 (start_pc=0x80, eng1_shift_lsb=1, eng1_en=1)
                send_frame(8'h8B, 16'h80C0);
                // Start Engine 0 at PC=0
                send_frame(8'h80, 16'h06CB);
            end
            begin
                for (e0_idx = 0; e0_idx < 8; e0_idx = e0_idx + 1) begin
                    @(posedge clk);
                    while (!dut.u_engine.is_out_op) @(posedge clk);
                    #1;
                    if (uio_oe[1] !== 1'b1)
                        $fatal(1, "Engine 0 uio_oe[1] not asserted during OUT 8");
                    e0_bits[e0_idx] = uio_out[1];
                end
            end
            begin
                for (e1_idx = 0; e1_idx < 8; e1_idx = e1_idx + 1) begin
                    @(posedge clk);
                    while (!(dut.u_aux_engine.en && dut.u_aux_engine.instr_ready &&
                             dut.u_aux_engine.div_cnt == 16'd0 &&
                             dut.u_aux_engine.delay_cnt == 3'd0 && dut.u_aux_engine.instr[15:13] == 3'b011))
                        @(posedge clk);
                    if (dut.u_aux_engine.pc !== 10'h081)
                        $fatal(1, "Engine 1 did not execute OUT 8 from upper bank 0x81 (pc=%02h)",
                               dut.u_aux_engine.pc);
                    #1;
                    if (uio_oe[4] !== 1'b1)
                        $fatal(1, "Engine 1 uio_oe[4] not asserted during OUT 8");
                    e1_bits[e1_idx] = uio_out[4];
                end
            end
        join

        if (e0_bits !== 8'h55 || e1_bits !== 8'hC3)
            $fatal(1, "Dual-engine mismatch: e0=%02h (exp 55), e1=%02h (exp C3)", e0_bits, e1_bits);

        repeat (8) @(posedge clk);
        if (dut.u_aux_engine.pc !== 10'h082 || dut.u_aux_engine.jmp_page !== 4'd2)
            $fatal(1, "Engine 1 did not halt in upper bank 0x82 (pc=%02h, jmp_page=%0d)",
                   dut.u_aux_engine.pc, dut.u_aux_engine.jmp_page);

        // Verify read_mode=100 returns eng1_rx_data and blocks 0x86 pop of rx_fifo
        @(negedge clk);
        force dut.rx_fifo_push  = 1'b1;
        force dut.rx_fifo_wdata = 8'h99;
        @(posedge clk);
        @(negedge clk);
        release dut.rx_fifo_push;
        release dut.rx_fifo_wdata;
        send_frame(8'h8A, 16'h2000); // read_mode = 100
        send_frame(8'h86, 16'h0000); // MUST NOT pop 0x99
        if (dut.u_rx_fifo.count !== 12'd1)
            $fatal(1, "0x86 popped rx_fifo while read_mode=100");
        $display("  [OK] Test 4: Dual-engine upper-bank verified (e0=0x%02h oe[1]=1, e1=0x%02h pc1=0x%02h oe[4]=1) + read_mode=100 guard",
                 e0_bits, e1_bits, dut.u_aux_engine.pc);

        // ============================================================
        // TEST 5: cnt_reset strict priority over active engine
        // ============================================================
        reset_dut();
        send_frame(8'h00, 16'h6008); // OUT 8
        send_frame(8'h01, 16'h0001); // JMP 1
        send_frame(8'h81, 16'h0000); // clk_div = 0
        send_frame(8'h80, 16'h06CB); // en = 1
        repeat (3) @(posedge clk);
        @(negedge clk);
        force dut.u_engine.pc = 10'd0;
        force dut.u_engine.cnt_reset = 1'b1;
        force dut.u_engine.jmp_page_init = 4'b0010;
        @(posedge clk);
        #1;
        release dut.u_engine.pc;
        release dut.u_engine.cnt_reset;
        release dut.u_engine.jmp_page_init;
        if (dut.u_engine.rep_rem !== 5'd0 || dut.u_engine.osr_bit_cnt !== 3'd0 ||
            dut.u_engine.isr_bit_cnt !== 3'd0 || dut.u_engine.jmp_page !== 4'b0010 ||
            dut.u_engine.pc !== 10'd0)
            $fatal(1, "cnt_reset priority failed");
        $display("  [OK] Test 5: cnt_reset strict priority over active OUT 8");

        $display("PASS: All Upgrade 5 & 6 tests passed");
        $finish;
    end
endmodule
