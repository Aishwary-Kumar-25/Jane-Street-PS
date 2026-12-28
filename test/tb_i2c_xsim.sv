`timescale 1ns / 1ps

module tb_i2c_xsim;
    reg clk = 1'b0;
    reg rst_n = 1'b0;
    reg ena = 1'b1;
    reg [7:0] ui_in = 8'h01;
    wire [7:0] uio_in;
    wire [7:0] uo_out;
    wire [7:0] uio_out;
    wire [7:0] uio_oe;

    reg slave_ack_low = 1'b0;
    reg i2c_monitor = 1'b0;
    reg start_seen = 1'b0;
    reg stop_seen = 1'b0;
    reg ack_seen = 1'b0;
    reg test_done = 1'b0;
    integer sample_count = 0;
    reg [7:0] sampled_data = 8'h00;

    reg [15:0] i2c_program [0:13];
    reg [7:0] i2c_data = 8'hA6;
    integer i;

    always #10 clk = ~clk;

    assign uio_in[0] = uio_oe[0] ? 1'b0 : 1'b1;
    assign uio_in[1] = (uio_oe[1] || slave_ack_low) ? 1'b0 : 1'b1;
    assign uio_in[7:2] = 6'b000000;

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

    always @(negedge uio_in[1]) begin
        if (i2c_monitor && uio_in[0]) begin
            if (start_seen)
                $fatal(1, "Unexpected repeated I2C START condition");
            if (!uio_oe[1] || uio_oe[0])
                $fatal(1, "START did not pull SDA low while releasing SCL");
            start_seen = 1'b1;
        end
    end

    always @(posedge uio_in[0]) begin
        if (i2c_monitor && start_seen && !stop_seen) begin
            if (uio_oe[0])
                $fatal(1, "I2C SCL was driven high instead of released");

            if (sample_count < 8) begin
                sampled_data = {sampled_data[6:0], uio_in[1]};
                sample_count = sample_count + 1;
            end else if (sample_count == 8) begin
                ack_seen = !uio_in[1];
                sample_count = sample_count + 1;
            end else if (sample_count == 9) begin
                if (uio_in[1] !== 1'b0)
                    $fatal(1, "SDA was not held low for the STOP setup");
            end else begin
                $fatal(1, "Unexpected extra I2C SCL pulse");
            end
        end
    end

    always @(negedge uio_in[0]) begin
        if (i2c_monitor && start_seen) begin
            if (sample_count == 8)
                slave_ack_low = 1'b1;
            else if (sample_count == 9)
                slave_ack_low = 1'b0;
        end
    end

    always @(posedge uio_in[1]) begin
        if (i2c_monitor && start_seen && uio_in[0]) begin
            if (uio_oe[1] || uio_oe[0])
                $fatal(1, "STOP did not release SDA and SCL");
            stop_seen = 1'b1;
        end
    end

    task send_frame;
        input [7:0] command;
        input [15:0] data;
        reg [23:0] frame;
        integer frame_bit;
        begin
            frame = {command, data};
            @(negedge clk);
            ui_in = 8'h00;
            repeat (4) @(negedge clk);

            for (frame_bit = 23; frame_bit >= 0; frame_bit = frame_bit - 1) begin
                ui_in = {5'b00000, frame[frame_bit], 1'b0, 1'b0};
                repeat (4) @(negedge clk);
                ui_in = {5'b00000, frame[frame_bit], 1'b1, 1'b0};
                repeat (4) @(negedge clk);
            end

            ui_in = 8'h00;
            repeat (4) @(negedge clk);
            ui_in = 8'h01;
            repeat (4) @(negedge clk);
        end
    endtask

    initial begin
        wait (i2c_monitor);
        repeat (1000) @(posedge clk);
        if (!test_done)
            $fatal(1, "Timed out waiting for I2C transaction to finish");
    end

    initial begin
        i2c_program[0] = 16'hA040;
        i2c_program[1] = 16'hA860;
        i2c_program[2] = 16'hA862;
        i2c_program[3] = 16'hAA07;
        i2c_program[4] = 16'h6660;
        i2c_program[5] = 16'hEB00;
        i2c_program[6] = 16'h0644;
        i2c_program[7] = 16'hA461;
        i2c_program[8] = 16'h4B00;
        i2c_program[9] = 16'hE600;
        i2c_program[10] = 16'hA463;
        i2c_program[11] = 16'hA862;
        i2c_program[12] = 16'hA860;
        i2c_program[13] = 16'h000D;

        repeat (10) @(negedge clk);
        rst_n = 1'b1;
        repeat (5) @(negedge clk);

        for (i = 0; i < 14; i = i + 1)
            send_frame(i[7:0], i2c_program[i]);
        send_frame(8'h81, 16'h0000);
        send_frame(8'h82, {8'h00, i2c_data});

        if (dut.sram_imem.i_SRAM_1P_behavioral_bm_bist.memory[13] !== i2c_program[13])
            $fatal(1, "I2C program was not loaded completely");

        i2c_monitor = 1'b1;
        fork
            begin
                send_frame(8'h80, 16'h064D); // Open-drain SCL, SDA output/input
            end
            begin
                wait (stop_seen);
            end
        join

        i2c_monitor = 1'b0;
        if (!start_seen)
            $fatal(1, "I2C START condition was not generated");
        if (sample_count != 9)
            $fatal(1, "Expected 8 data clocks and 1 ACK clock, saw %0d", sample_count);
        if (sampled_data !== i2c_data)
            $fatal(1, "Expected I2C data %02h, observed %02h", i2c_data, sampled_data);
        if (!ack_seen)
            $fatal(1, "Slave ACK was not sampled low");
        if (!stop_seen)
            $fatal(1, "I2C STOP condition was not generated");
        if (dut.u_engine.isr[0] !== 1'b0)
            $fatal(1, "I2C ACK input was not captured by the engine");
        if (uio_oe[1:0] !== 2'b00)
            $fatal(1, "I2C bus was not released after STOP");

        $display("PASS: I2C transmitted 0x%02h, sampled ACK, and generated START/STOP",
                 sampled_data);
        test_done = 1'b1;
        $finish;
    end
endmodule
