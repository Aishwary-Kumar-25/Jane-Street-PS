`default_nettype none

// v1.2 General-purpose hardware peripherals:
//   1) 1..4-byte masked RX pattern matcher / frame filter (cmds 0x9D..0xA1)
//      Watches the live RX byte stream (rx_push && !rx_full) with a 32-bit
//      sliding window, per-bit mask (1=must match, 0=wildcard), and selectable
//      match length (1..4 bytes). Generates sticky pat_hit, 8-bit saturating
//      pat_match_cnt, optional host_irq, and optional trace_buffer trigger.
//   2) 24-bit programmable protocol timer / timeout watchdog (cmds 0xA2..0xA3)
//      Counts exact 60 MHz ticks (16.67 ns/tick, up to ~279.6 ms). Supports
//      one-shot, periodic auto-reload, and idle/timeout watchdog mode (reloads
//      on rx_push | tx_byte_done). Generates sticky timer_done, optional
//      host_irq, and optional trace_buffer trigger.
module pattern_timer (
    input  wire        clk,
    input  wire        rst_n,

    // Pattern matcher config (cmds 0x9D..0xA1)
    input  wire [31:0] pat_val,
    input  wire [31:0] pat_mask,
    input  wire [1:0]  pat_len_m1,   // 0..3 -> 1..4 bytes
    input  wire        pat_en,
    input  wire        pat_clr,      // 1-cycle strobe

    // Live RX byte stream & activity pulses
    input  wire        rx_valid,     // rx_fifo_push && !rx_fifo_full
    input  wire [7:0]  rx_byte,
    input  wire        tx_act,       // tx_byte_done

    // Pattern matcher status outputs
    output reg         pat_hit,
    output reg  [7:0]  pat_match_cnt,

    // 24-bit protocol timer config (cmds 0xA2..0xA3)
    input  wire [23:0] timer_reload,
    input  wire        timer_en,
    input  wire        timer_start,       // 1-cycle strobe
    input  wire        timer_auto_reload,
    input  wire        timer_rst_on_act,
    input  wire        timer_clr,         // 1-cycle strobe

    // Timer status outputs
    output reg         timer_done,
    output reg         timer_running
);

    // ------------------------------------------------------------------
    // 1) 1..4-byte masked sliding-window RX pattern matcher
    // ------------------------------------------------------------------
    reg [23:0] shift_win;
    reg [2:0]  valid_cnt;

    wire [31:0] next_win   = {shift_win, rx_byte};
    wire [2:0]  next_valid = (valid_cnt < 3'd4) ? (valid_cnt + 3'd1) : 3'd4;
    wire [2:0]  req_len    = {1'b0, pat_len_m1} + 3'd1;

    reg [31:0] len_mask;
    always @(*) begin
        case (pat_len_m1)
            2'd0:    len_mask = 32'h0000_00FF;
            2'd1:    len_mask = 32'h0000_FFFF;
            2'd2:    len_mask = 32'h00FF_FFFF;
            default: len_mask = 32'hFFFF_FFFF;
        endcase
    end

    wire pat_match_now = pat_en && rx_valid && (next_valid >= req_len) &&
                         (((next_win ^ pat_val) & pat_mask & len_mask) == 32'd0);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            shift_win     <= 24'd0;
            valid_cnt     <= 3'd0;
            pat_hit       <= 1'b0;
            pat_match_cnt <= 8'd0;
        end else if (pat_clr) begin
            shift_win     <= 24'd0;
            valid_cnt     <= 3'd0;
            pat_hit       <= 1'b0;
            pat_match_cnt <= 8'd0;
        end else if (rx_valid) begin
            shift_win <= next_win[23:0];
            valid_cnt <= next_valid;
            if (pat_match_now) begin
                pat_hit <= 1'b1;
                if (pat_match_cnt != 8'hFF)
                    pat_match_cnt <= pat_match_cnt + 8'd1;
            end
        end
    end

    // ------------------------------------------------------------------
    // 2) 24-bit programmable protocol timer / timeout watchdog
    // ------------------------------------------------------------------
    reg [23:0] timer_cnt;
    wire       act_pulse = rx_valid | tx_act;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            timer_cnt     <= 24'd0;
            timer_done    <= 1'b0;
            timer_running <= 1'b0;
        end else if (timer_start) begin
            timer_cnt     <= timer_reload;
            timer_done    <= 1'b0;
            timer_running <= 1'b1;
        end else if (timer_clr) begin
            timer_done    <= 1'b0;
            timer_running <= 1'b0;
        end else if (timer_en && timer_running) begin
            if (timer_rst_on_act && act_pulse) begin
                timer_cnt <= timer_reload;
            end else if (timer_cnt == 24'd0) begin
                timer_done <= 1'b1;
                if (timer_auto_reload) begin
                    timer_cnt <= timer_reload;
                end else begin
                    timer_running <= 1'b0;
                end
            end else begin
                timer_cnt <= timer_cnt - 24'd1;
            end
        end
    end

endmodule
