`default_nettype none

// On-chip 512x16 (1 KB) 60 MHz trace buffer / logic analyzer controller
// backed by an external RM_IHPSG13_1P_512x16_c2_bm_bist SRAM macro.
//
// Trigger modes (trig_mode):
//   3'd0: immediate (captures right after arm)
//   3'd1: trig_pin rising edge
//   3'd2: trig_pin falling edge
//   3'd3: trig_pin either edge
//   3'd4: rx_sync_locked high
//   3'd5: line_err high
//   3'd6: irq_sw high
//   3'd7: external trigger (pattern matcher / protocol timer, when enabled)
//
// Sample rate: every (trace_div + 1) clock cycles; trace_div=0 -> full 60 MHz.
// Readback: pulsing rd_req with rd_addr[8:0] reads 1 word into trace_rdata[15:0]
//           one clock later (active when not actively writing).
module trace_buffer (
    input  wire        clk,
    input  wire        rst_n,

    // Host control (cmd 0x98)
    input  wire        arm,
    input  wire        stop,
    input  wire [2:0]  trig_mode,
    input  wire [2:0]  trig_pin_sel,
    input  wire [7:0]  trace_div,

    // Host readback (cmd 0x99)
    input  wire        rd_req,
    input  wire [8:0]  rd_addr,
    output reg  [15:0] trace_rdata,

    // Live signals to sample & trigger on
    input  wire [15:0] sample_data,
    input  wire [7:0]  trig_pins,
    input  wire        rx_sync_locked,
    input  wire        line_err,
    input  wire        irq_sw,
    input  wire        ext_trig,

    // Status telemetry
    output wire        trace_armed,
    output wire        trace_done,
    output reg  [9:0]  trace_waddr,

    // External 512x16 SRAM macro interface (active-high A_BM)
    output wire        sram_men,
    output wire        sram_wen,
    output wire        sram_ren,
    output wire [8:0]  sram_addr,
    output wire [15:0] sram_din,
    output wire [15:0] sram_bm,
    input  wire [15:0] sram_dout
);

    localparam [1:0] ST_IDLE      = 2'd0;
    localparam [1:0] ST_ARMED     = 2'd1;
    localparam [1:0] ST_CAPTURING = 2'd2;
    localparam [1:0] ST_DONE      = 2'd3;

    reg [1:0] state;
    reg [7:0] div_cnt;
    reg [7:0] prev_trig_pins;
    reg       rd_pending;

    wire cur_pin  = trig_pins[trig_pin_sel];
    wire prev_pin = prev_trig_pins[trig_pin_sel];
    wire pin_rise = ~prev_pin &  cur_pin;
    wire pin_fall =  prev_pin & ~cur_pin;

    reg trig_hit;
    always @(*) begin
        case (trig_mode)
            3'd0:    trig_hit = 1'b1;
            3'd1:    trig_hit = pin_rise;
            3'd2:    trig_hit = pin_fall;
            3'd3:    trig_hit = pin_rise | pin_fall;
            3'd4:    trig_hit = rx_sync_locked;
            3'd5:    trig_hit = line_err;
            3'd6:    trig_hit = irq_sw;
            default: trig_hit = ext_trig;
        endcase
    end

    wire start_cap  = (state == ST_ARMED) && trig_hit;
    wire do_wr_cap  = (state == ST_CAPTURING) && (div_cnt == 8'd0) && !trace_waddr[9];
    wire do_write   = !arm && !stop && (start_cap || do_wr_cap);
    wire do_read    = !arm && !do_write && rd_req;

    assign trace_armed = (state == ST_ARMED);
    assign trace_done  = (state == ST_DONE);

    assign sram_men  = do_write | do_read;
    assign sram_wen  = do_write;
    assign sram_ren  = do_read;
    assign sram_addr = do_write ? trace_waddr[8:0] : rd_addr;
    assign sram_din  = sample_data;
    assign sram_bm   = 16'hFFFF;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= ST_IDLE;
            div_cnt        <= 8'd0;
            trace_waddr    <= 10'd0;
            prev_trig_pins <= 8'd0;
            rd_pending     <= 1'b0;
            trace_rdata    <= 16'd0;
        end else begin
            prev_trig_pins <= trig_pins;

            if (rd_pending) begin
                trace_rdata <= sram_dout;
            end
            rd_pending <= do_read;

            if (arm) begin
                state       <= ST_ARMED;
                div_cnt     <= 8'd0;
                trace_waddr <= 10'd0;
            end else if (stop) begin
                state <= ST_DONE;
            end else begin
                case (state)
                    ST_ARMED: begin
                        if (trig_hit) begin
                            // Sample 0 captured immediately on trigger cycle
                            trace_waddr <= 10'd1;
                            div_cnt     <= trace_div;
                            state       <= ST_CAPTURING;
                        end
                    end

                    ST_CAPTURING: begin
                        if (div_cnt != 8'd0) begin
                            div_cnt <= div_cnt - 8'd1;
                        end else begin
                            div_cnt <= trace_div;
                            if (trace_waddr == 10'd511) begin
                                trace_waddr <= 10'd512;
                                state       <= ST_DONE;
                            end else begin
                                trace_waddr <= trace_waddr + 10'd1;
                            end
                        end
                    end

                    default: ;
                endcase
            end
        end
    end

endmodule
