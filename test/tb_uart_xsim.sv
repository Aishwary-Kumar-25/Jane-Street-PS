`timescale 1ns / 1ps

module tb_uart_xsim;
    localparam integer CLOCKS_PER_ENGINE_TICK = 54;
    localparam integer CLOCKS_PER_UART_BIT = 8 * CLOCKS_PER_ENGINE_TICK;

    reg clk = 1'b0;
    reg rst_n = 1'b0;
    reg ena = 1'b1;
    reg [7:0] ui_in = 8'h01;
    reg [7:0] uio_in = 8'h00;
    wire [7:0] uo_out;
    wire [7:0] uio_out;
    wire [7:0] uio_oe;

    reg uart_monitor = 1'b0;
    reg previous_tx = 1'b0;
    integer transition_count = 0;
    time transition_time [0:15];
    reg transition_value [0:15];

    reg [15:0] uart_program [0:7];
    reg [7:0] uart_data = 8'h65;
    reg [7:0] sampled_data;
    integer i;
    integer bit_index;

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

    always @(uio_out[1]) begin
        if (uart_monitor && uio_out[1] !== previous_tx) begin
            if (transition_count >= 16)
                $fatal(1, "Too many UART output transitions");
            transition_time[transition_count] = $time;
            transition_value[transition_count] = uio_out[1];
            transition_count = transition_count + 1;
            previous_tx = uio_out[1];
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
        uart_program[0] = 16'hA062; // SET PINDIRS, 2
        uart_program[1] = 16'hBC42; // SET PINS, 2 [7] (idle high)
        uart_program[2] = 16'hA007; // SET X, 7
        uart_program[3] = 16'hBC40; // SET PINS, 0 [7] (start bit)
        uart_program[4] = 16'h7800; // OUT [6]
        uart_program[5] = 16'h0044; // JMP X--, 4
        uart_program[6] = 16'hBC42; // SET PINS, 2 [7] (stop bit)
        uart_program[7] = 16'h0007; // JMP 7

        repeat (10) @(negedge clk);
        rst_n = 1'b1;
        repeat (5) @(negedge clk);

        for (i = 0; i < 8; i = i + 1)
            send_frame(i[7:0], uart_program[i]);
        send_frame(8'h81, 16'h0035); // 54 system clocks per engine tick
        send_frame(8'h82, {8'h00, uart_data});

        if (dut.sram_imem.i_SRAM_1P_behavioral_bm_bist.memory[4] !== uart_program[4])
            $fatal(1, "UART program was not loaded into instruction memory");
        if (dut.u_loader.clk_div !== 16'h0035)
            $fatal(1, "UART clock divider was not loaded");

        uart_monitor = 1'b1;
        fork
            begin
                send_frame(8'h80, 16'h06CB); // Enable, LSB-first, TX pin 1
            end
            begin
                wait (uio_out[1] === 1'b1);
                @(negedge uio_out[1]);

                repeat (CLOCKS_PER_UART_BIT / 2) @(posedge clk);
                if (uio_out[1] !== 1'b0)
                    $fatal(1, "UART start bit was not low");

                sampled_data = 8'h00;
                for (bit_index = 0; bit_index < 8; bit_index = bit_index + 1) begin
                    repeat (CLOCKS_PER_UART_BIT) @(posedge clk);
                    sampled_data[bit_index] = uio_out[1];
                end

                repeat (CLOCKS_PER_UART_BIT) @(posedge clk);
                if (uio_out[1] !== 1'b1)
                    $fatal(1, "UART stop bit was not high");
            end
        join
        uart_monitor = 1'b0;

        if (sampled_data !== uart_data)
            $fatal(1, "Expected UART byte %02h LSB-first, sampled %02h",
                   uart_data, sampled_data);
        if (transition_count != 9)
            $fatal(1, "Expected 9 UART transitions, saw %0d", transition_count);
        if (transition_value[0] !== 1'b1 || transition_value[1] !== 1'b0 ||
            transition_value[2] !== 1'b1 || transition_value[3] !== 1'b0 ||
            transition_value[4] !== 1'b1 || transition_value[5] !== 1'b0 ||
            transition_value[6] !== 1'b1 || transition_value[7] !== 1'b0 ||
            transition_value[8] !== 1'b1)
            $fatal(1, "UART output transition levels were incorrect");

        if (transition_time[2] - transition_time[1] != CLOCKS_PER_UART_BIT * 20 ||
            transition_time[3] - transition_time[2] != CLOCKS_PER_UART_BIT * 20 ||
            transition_time[4] - transition_time[3] != CLOCKS_PER_UART_BIT * 20 ||
            transition_time[5] - transition_time[4] != CLOCKS_PER_UART_BIT * 20 ||
            transition_time[6] - transition_time[5] != CLOCKS_PER_UART_BIT * 40 ||
            transition_time[7] - transition_time[6] != CLOCKS_PER_UART_BIT * 40 ||
            transition_time[8] - transition_time[7] != CLOCKS_PER_UART_BIT * 20)
            $fatal(1, "UART transitions did not follow divided 8-tick bit periods");

        if (uio_oe[1] !== 1'b1)
            $fatal(1, "UART TX pin was not configured as an output");

        $display("PASS: UART transmitted 0x%02h LSB-first at ~115.74 kbaud",
                 sampled_data);
        $finish;
    end
endmodule
