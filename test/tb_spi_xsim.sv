`timescale 1ns / 1ps

module tb_spi_xsim;
    reg clk = 1'b0;
    reg rst_n = 1'b0;
    reg ena = 1'b1;
    reg [7:0] ui_in = 8'h01;
    reg [7:0] uio_in = 8'h00;
    wire [7:0] uo_out;
    wire [7:0] uio_out;
    wire [7:0] uio_oe;

    reg monitor_spi = 1'b0;
    reg previous_sck = 1'b0;
    integer bits_seen = 0;
    reg [7:0] captured = 8'h00;
    reg spi_receive_enable = 1'b0;
    reg [7:0] rx_pattern = 8'h96;
    integer miso_index = 0;

    reg [15:0] spi_program [0:8];
    integer i;

    always #10 clk = ~clk;

    tt_um_electronics_club_iitk dut (
        .ui_in(ui_in),
        .uo_out(uo_out),
        .uio_in(uio_in),
        .uio_out(uio_out),
        .uio_oe(uio_oe),
        .ena(ena),
        .clk(clk),
        .rst_n(rst_n)
    );

    always @(posedge clk) begin
        if (!rst_n) begin
            previous_sck <= 1'b0;
            bits_seen <= 0;
            captured <= 8'h00;
        end else begin
            if (monitor_spi && !previous_sck && uio_out[0] && !uio_out[2]) begin
                captured <= {captured[6:0], uio_out[1]};
                bits_seen <= bits_seen + 1;
            end
            previous_sck <= uio_out[0];
        end
    end

    always @(negedge uio_out[0]) begin
        if (spi_receive_enable && !uio_out[2]) begin
            if (miso_index < 7) begin
                miso_index = miso_index + 1;
                uio_in[3] = rx_pattern[7-miso_index];
            end else begin
                uio_in[3] = 1'b0;
            end
        end
    end

    task send_frame;
        input [7:0] command;
        input [15:0] data;
        reg [23:0] frame;
        integer bit_index;
        begin
            frame = {command, data};
            @(negedge clk);
            ui_in = 8'h00;
            repeat (4) @(negedge clk);

            for (bit_index = 23; bit_index >= 0; bit_index = bit_index - 1) begin
                ui_in = {5'b00000, frame[bit_index], 1'b0, 1'b0};
                repeat (4) @(negedge clk);
                ui_in = {5'b00000, frame[bit_index], 1'b1, 1'b0};
                repeat (4) @(negedge clk);
            end

            ui_in = 8'h00;
            repeat (4) @(negedge clk);
            ui_in = 8'h01;
            repeat (4) @(negedge clk);
        end
    endtask

    task read_rx_byte;
        output [7:0] received;
        integer bit_index;
        begin
            received = 8'h00;
            @(negedge clk);
            ui_in = 8'h00;
            repeat (4) @(negedge clk);

            // Drive MOSI=1 (command 0xFF, unmapped NOP) so rx_data shifts out without touching IMEM
            for (bit_index = 23; bit_index >= 0; bit_index = bit_index - 1) begin
                ui_in = 8'h04;
                repeat (4) @(negedge clk);
                ui_in = 8'h06;
                repeat (4) @(negedge clk);
                if (bit_index >= 16)
                    received = {received[6:0], uo_out[0]};
            end

            ui_in = 8'h00;
            repeat (4) @(negedge clk);
            ui_in = 8'h01;
            repeat (4) @(negedge clk);
        end
    endtask

    initial begin
        spi_program[0] = 16'hA067;
        spi_program[1] = 16'hA044;
        spi_program[2] = 16'hA040;
        spi_program[3] = 16'hA007;
        spi_program[4] = 16'h6200;
        spi_program[5] = 16'h4300;
        spi_program[6] = 16'h0244;
        spi_program[7] = 16'hA044;
        spi_program[8] = 16'h0008;

        repeat (10) @(negedge clk);
        rst_n = 1'b1;
        repeat (5) @(negedge clk);

        for (i = 0; i < 9; i = i + 1)
            send_frame(i[7:0], spi_program[i]);

        send_frame(8'h3F, 16'h1234);
        send_frame(8'h81, 16'h0001);
        send_frame(8'h82, 16'h00A5);

        for (i = 0; i < 9; i = i + 1) begin
            if (dut.sram_imem.i_SRAM_1P_behavioral_bm_bist.memory[i] !== spi_program[i])
                $fatal(1, "IMEM[%0d] expected %04h, got %04h",
                       i, spi_program[i], dut.sram_imem.i_SRAM_1P_behavioral_bm_bist.memory[i]);
        end
        if (dut.sram_imem.i_SRAM_1P_behavioral_bm_bist.memory[63] !== 16'h1234)
            $fatal(1, "IMEM[63] write failed, got %04h", dut.sram_imem.i_SRAM_1P_behavioral_bm_bist.memory[63]);
        if (dut.u_loader.clk_div !== 16'h0001)
            $fatal(1, "Clock divider write failed, got %04h", dut.u_loader.clk_div);

        uio_in[3] = rx_pattern[7];
        miso_index = 0;
        spi_receive_enable = 1'b1;
        monitor_spi = 1'b1;
        send_frame(8'h80, 16'h06C9);
        if (dut.u_loader.en !== 1'b1 ||
            dut.u_loader.shift_lsb !== 1'b0 ||
            dut.u_loader.side_pindirs !== 1'b0 ||
            dut.u_loader.out_pin_sel !== 3'd1 ||
            dut.u_loader.in_pin_sel !== 3'd3 ||
            dut.u_loader.jmp_pin_sel !== 3'd3)
            $fatal(1, "Control register was not decoded correctly");

        repeat (180) @(negedge clk);
        monitor_spi = 1'b0;
        spi_receive_enable = 1'b0;

        if (bits_seen != 8)
            $fatal(1, "Expected 8 SCK rising edges, saw %0d", bits_seen);
        if (captured !== 8'hA5)
            $fatal(1, "Expected MOSI byte A5, got %02h", captured);
        if (dut.u_engine.isr !== rx_pattern)
            $fatal(1, "Expected engine RX byte %02h, got %02h",
                   rx_pattern, dut.u_engine.isr);
        if (uio_out[2] !== 1'b1)
            $fatal(1, "SPI chip-select did not return high");
        if (uio_oe[2:0] !== 3'b111)
            $fatal(1, "SPI pins were not configured as outputs");

        read_rx_byte(captured);
        if (captured !== rx_pattern)
            $fatal(1, "Expected host to read RX byte %02h, got %02h",
                   rx_pattern, captured);
        if (dut.sram_imem.i_SRAM_1P_behavioral_bm_bist.memory[0] !== spi_program[0])
            $fatal(1, "read_rx_byte corrupted IMEM[0]: expected %04h, got %04h",
                   spi_program[0], dut.sram_imem.i_SRAM_1P_behavioral_bm_bist.memory[0]);

        $display("PASS: SPI host loaded code, transmitted 0xA5, and read RX byte %02h",
                 captured);
        $finish;
    end
endmodule
