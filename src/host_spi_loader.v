`default_nettype none

module host_spi_loader (
    input  wire        clk,
    input  wire        rst_n,

    // Host SPI pins (from RP2350)
    input  wire        spi_cs_n,
    input  wire        spi_sclk,
    input  wire        spi_mosi,
    output wire        spi_miso,

    // Engine 0 control & configuration outputs
    output reg         en,
    output reg  [15:0] clk_div,
    output reg         shift_lsb,
    output reg         side_pindirs,
    output reg  [2:0]  out_pin_sel,
    output reg  [2:0]  in_pin_sel,
    output reg  [2:0]  jmp_pin_sel,
    output reg         sync_bypass,
    output reg  [1:0]  resync_mode,
    output reg  [15:0] resync_div_reload,

    // Extended engine config & IMEM banking (cmds 0x8B, 0x96)
    output reg  [2:0]  imem_bank,
    output reg         auto_push_en,
    output reg         auto_pull_en,
    output reg         cnt_reset,
    output reg  [3:0]  jmp_page_init,

    // Gapless CRC header-skip & auto-append config (cmd 0x8F)
    output reg  [4:0]  crc_skip_bytes,
    output reg         crc_auto_en,
    output reg  [1:0]  crc_append_cnt_m1,
    output reg         crc_auto_reset,

    // Auxiliary Engine 1 config (cmds 0x8B..0x8E, 0x96)
    output reg         eng1_en,
    output reg         eng1_shift_lsb,
    output reg  [9:0]  eng1_start_pc,
    output reg  [2:0]  eng1_out_pin_sel,
    output reg  [2:0]  eng1_in_pin_sel,
    output reg  [2:0]  eng1_jmp_pin_sel,
    output reg  [2:0]  eng1_side_pin_sel,
    output reg         eng1_reset,
    output reg  [15:0] eng1_clk_div,
    output reg  [7:0]  eng1_pin_mask,
    output reg         eng1_tx_load,
    output reg  [7:0]  eng1_tx_data,
    input  wire [7:0]  eng1_rx_data,

    // Line coder & bit-stuffer configuration (cmd 0x87)
    output reg  [1:0]  line_mode,
    output reg         coder_inv,
    output reg         diff_tx_en,
    output reg         bit_stuff_en,
    output reg  [2:0]  stuff_thresh,
    output reg         coder_reset,
    output reg         nrzi_init,
    output reg         crc_tx_en,
    output reg         crc_rx_en,
    input  wire        line_err,

    // Configurable CRC engine control (cmds 0x87..0x8A, 0x90..0x92)
    output reg         crc_init_strobe,
    output reg         crc_init_ones,
    output reg         crc_use_seed,
    output reg  [31:0] crc_seed,
    output reg         crc_xorout,
    output reg  [31:0] crc_poly,
    output reg  [4:0]  crc_width_m1,
    output reg         crc_lsb_first,
    output reg         crc_en,
    output reg         crc_host_step,
    output reg         crc_host_step_val,
    input  wire [31:0] crc_out,

    // BLE 7-bit data whitening LFSR config (cmd 0x92)
    output reg  [6:0]  whiten_seed,
    output reg         whiten_tx_en,
    output reg         whiten_rx_en,
    output reg         whiten_reset,
    output reg         whiten_auto_skip,

    // Extended protocol primitives (cmd 0x97): CAN bidir stuffing, glitch filter, 2-pin match & arb detect
    output reg         stuff_bidir,
    output reg         glitch_filter_en,
    output reg  [1:0]  pair_match_val,
    output reg         arb_check_en,
    input  wire        arb_lost,

    // Programmable 7-bit LFSR scrambler/whitening polynomial (cmd 0x9C, reset = 7'h44 BLE)
    output reg  [6:0]  whiten_poly,

    // On-chip 512x16 trace buffer / logic analyzer (cmds 0x98..0x99)
    output reg         trace_arm,
    output reg         trace_stop,
    output reg  [2:0]  trace_trig_mode,
    output reg  [2:0]  trace_trig_pin_sel,
    output reg  [7:0]  trace_div,
    output reg         trace_rd_req,
    output reg  [8:0]  trace_rd_addr,
    input  wire [15:0] trace_rdata,

    // Internal loopback crossbar (cmd 0x9A)
    output reg         loop_e0_to_e0,
    output reg         loop_e0_to_e1,
    output reg         loop_e1_to_e0,
    output reg  [7:0]  loop_pin_mask,

    // Telemetry & single-step debug control (cmd 0x9B)
    output reg         dbg_step,
    output reg         dbg_halt,
    output reg         dbg_cnt_clear,
    output reg  [2:0]  dbg_mux_sel,
    output reg         dbg_ext_sel,
    input  wire [15:0] dbg_word,

    // Hardware pattern matcher / frame filter (cmds 0x9D..0xA1)
    output reg  [31:0] pat_val,
    output reg  [31:0] pat_mask,
    output reg  [1:0]  pat_len_m1,
    output reg         pat_en,
    output reg         pat_clr,
    output reg         pat_trig_en,
    input  wire        pat_hit,

    // 24-bit programmable protocol timer / timeout watchdog (cmds 0xA2..0xA3)
    output reg  [23:0] timer_reload,
    output reg         timer_en,
    output reg         timer_start,
    output reg         timer_auto_reload,
    output reg         timer_rst_on_act,
    output reg         timer_clr,
    output reg         timer_trig_en,
    input  wire        timer_done,
    input  wire        timer_running,

    // Programmable 1..32-bit RX sync-word / Access-Address correlator (cmds 0x93..0x95)
    output reg  [31:0] rx_sync_word,
    output reg  [4:0]  rx_sync_len_m1,
    output reg         rx_sync_en,
    output reg         rx_sync_reset,
    output reg         rx_sync_auto_arm,
    output reg         rx_sync_seed_stuff,
    input  wire        rx_sync_locked,

    // Shared 1024x16 instruction memory write port
    output reg         imem_we,
    output reg  [9:0]  imem_addr,
    output reg  [15:0] imem_wdata,

    // Legacy direct OSR load + RX fallback
    output reg         tx_load,
    output reg  [7:0]  tx_data,
    input  wire [7:0]  rx_data,

    // TX/RX FIFO host ports
    output reg         tx_fifo_push,
    output reg  [7:0]  tx_fifo_wdata,
    output reg         rx_fifo_pop,
    input  wire [7:0]  rx_fifo_rdata,
    output reg         tx_fifo_clear,
    output reg         rx_fifo_clear,

    // Status & IRQ control
    input  wire        tx_fifo_empty,
    input  wire        tx_fifo_full,
    input  wire [11:0] tx_fifo_count,
    input  wire        rx_fifo_empty,
    input  wire        rx_fifo_full,
    input  wire [11:0] rx_fifo_count,
    input  wire        tx_ovf,
    input  wire        rx_ovf,
    input  wire        irq_sw,
    output reg         irq_sw_clr,
    output wire        host_irq
);

    // 2-FF / 3-FF synchronizers for external SPI signals (ASIC-safe CDC)
    reg [2:0] cs_sync;
    reg [2:0] sclk_sync;
    reg [1:0] mosi_sync;

    // IRQ enable mask (cmd 0x84, 0xA1, 0xA3)
    reg irq_en_rx_ne;
    reg irq_en_tx_empty;
    reg irq_en_sw;
    reg irq_en_ovf;
    reg pat_irq_en;
    reg timer_irq_en;

    // MISO readback mux selector (cmd 0x8A[13:11]) & debug/trace mux (cmd 0x9B[6])
    reg [2:0] read_mode;
    reg       read_dbg_not_trace;

    wire cs_active  = ~cs_sync[1];
    wire cs_falling = cs_sync[2] & ~cs_sync[1];
    wire sclk_rise  = ~sclk_sync[2] & sclk_sync[1];
    wire sclk_fall  = sclk_sync[2] & ~sclk_sync[1];
    wire mosi_bit   = mosi_sync[1];

    reg [22:0] rx_shift;
    reg [23:0] tx_shift;
    reg [4:0]  bit_cnt;
    reg        rx_pop_armed; // Prevents 0x86 from popping unseen bytes or mid-frame pushes

    assign spi_miso = tx_shift[23];

    wire [7:0]  frame_cmd  = rx_shift[22:15];
    wire [15:0] frame_data = {rx_shift[14:0], mosi_bit};

    assign host_irq = (irq_en_rx_ne    & ~rx_fifo_empty) |
                      (irq_en_tx_empty &  tx_fifo_empty) |
                      (irq_en_sw       &  irq_sw)        |
                      (irq_en_ovf      & (tx_ovf | rx_ovf)) |
                      (pat_irq_en      &  pat_hit)       |
                      (timer_irq_en    &  timer_done);

    wire [7:0] status_byte = {
        rx_ovf,
        tx_ovf,
        irq_sw,
        host_irq,
        rx_fifo_full,
        rx_fifo_empty,
        tx_fifo_full,
        tx_fifo_empty
    };

    // Return RX FIFO head byte when available; otherwise fall back to legacy ISR byte
    wire [7:0] readback_byte     = rx_fifo_empty ? rx_data : rx_fifo_rdata;
    wire [7:0] rx_fifo_count_sat = (rx_fifo_count > 12'd255) ? 8'hFF : rx_fifo_count[7:0];

    reg [23:0] miso_load_val;
    always @(*) begin
        case (read_mode)
            3'b001:  miso_load_val = {crc_out[15:0],  status_byte};
            3'b010:  miso_load_val = {crc_out[31:16], status_byte};
            3'b011:  miso_load_val = {2'd0, timer_running, timer_done, pat_hit, arb_lost, rx_sync_locked, line_err, status_byte, rx_fifo_count_sat};
            3'b100:  miso_load_val = {eng1_rx_data,   status_byte, rx_fifo_count_sat};
            3'b101:  miso_load_val = {4'd0, rx_fifo_count, status_byte};
            3'b110:  miso_load_val = {4'd0, tx_fifo_count, status_byte};
            3'b111:  miso_load_val = {read_dbg_not_trace ? dbg_word : trace_rdata, status_byte};
            default: miso_load_val = {readback_byte,  status_byte, rx_fifo_count_sat};
        endcase
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cs_sync           <= 3'b111;
            sclk_sync         <= 3'b000;
            mosi_sync         <= 2'b00;
            rx_shift          <= 23'd0;
            tx_shift          <= 24'd0;
            bit_cnt           <= 5'd0;
            rx_pop_armed      <= 1'b0;
            en                <= 1'b0;
            clk_div           <= 16'd0;
            shift_lsb         <= 1'b0;
            side_pindirs      <= 1'b0;
            out_pin_sel       <= 3'd1;
            in_pin_sel        <= 3'd3;
            jmp_pin_sel       <= 3'd3;
            sync_bypass       <= 1'b0;
            resync_mode       <= 2'b00;
            resync_div_reload <= 16'd0;
            imem_bank         <= 3'd0;
            auto_push_en      <= 1'b0;
            auto_pull_en      <= 1'b0;
            cnt_reset         <= 1'b0;
            jmp_page_init     <= 4'd0;
            crc_skip_bytes    <= 5'd0;
            crc_auto_en       <= 1'b0;
            crc_append_cnt_m1 <= 2'd0;
            crc_auto_reset    <= 1'b0;
            eng1_en           <= 1'b0;
            eng1_shift_lsb    <= 1'b0;
            eng1_start_pc     <= 10'd128;
            eng1_out_pin_sel  <= 3'd4;
            eng1_in_pin_sel   <= 3'd5;
            eng1_jmp_pin_sel  <= 3'd5;
            eng1_side_pin_sel <= 3'd6;
            eng1_reset        <= 1'b0;
            eng1_clk_div      <= 16'd0;
            eng1_pin_mask     <= 8'h00;
            eng1_tx_load      <= 1'b0;
            eng1_tx_data      <= 8'd0;
            line_mode         <= 2'b00;
            coder_inv         <= 1'b0;
            diff_tx_en        <= 1'b0;
            bit_stuff_en      <= 1'b0;
            stuff_thresh      <= 3'd6;
            coder_reset       <= 1'b0;
            nrzi_init         <= 1'b0;
            crc_tx_en         <= 1'b0;
            crc_rx_en         <= 1'b0;
            crc_init_strobe   <= 1'b0;
            crc_init_ones     <= 1'b0;
            crc_use_seed      <= 1'b0;
            crc_seed          <= 32'd0;
            crc_xorout        <= 1'b0;
            crc_poly          <= 32'd0;
            crc_width_m1      <= 5'd15;
            crc_lsb_first     <= 1'b0;
            crc_en            <= 1'b0;
            crc_host_step     <= 1'b0;
            crc_host_step_val <= 1'b0;
            whiten_seed       <= 7'd0;
            whiten_tx_en      <= 1'b0;
            whiten_rx_en      <= 1'b0;
            whiten_reset      <= 1'b0;
            whiten_auto_skip  <= 1'b0;
            stuff_bidir       <= 1'b0;
            glitch_filter_en  <= 1'b0;
            pair_match_val    <= 2'b00; // Default 2'b00 = USB SE0 for backward compatibility
            arb_check_en      <= 1'b0;
            whiten_poly       <= 7'h44; // Default x^7 + x^4 + 1 (BLE) for backward compatibility
            trace_arm          <= 1'b0;
            trace_stop         <= 1'b0;
            trace_trig_mode    <= 3'd0;
            trace_trig_pin_sel <= 3'd0;
            trace_div          <= 8'd0;
            trace_rd_req       <= 1'b0;
            trace_rd_addr      <= 9'd0;
            loop_e0_to_e0      <= 1'b0;
            loop_e0_to_e1      <= 1'b0;
            loop_e1_to_e0      <= 1'b0;
            loop_pin_mask      <= 8'd0;
            dbg_step           <= 1'b0;
            dbg_halt           <= 1'b0;
            dbg_cnt_clear      <= 1'b0;
            dbg_mux_sel        <= 3'd0;
            dbg_ext_sel        <= 1'b0;
            read_dbg_not_trace <= 1'b0;
            pat_val            <= 32'd0;
            pat_mask           <= 32'hFFFF_FFFF;
            pat_len_m1         <= 2'd0;
            pat_en             <= 1'b0;
            pat_clr            <= 1'b0;
            pat_irq_en         <= 1'b0;
            pat_trig_en        <= 1'b0;
            timer_reload       <= 24'd0;
            timer_en           <= 1'b0;
            timer_start        <= 1'b0;
            timer_auto_reload  <= 1'b0;
            timer_rst_on_act   <= 1'b0;
            timer_clr          <= 1'b0;
            timer_irq_en       <= 1'b0;
            timer_trig_en      <= 1'b0;
            rx_sync_word      <= 32'd0;
            rx_sync_len_m1    <= 5'd31;
            rx_sync_en        <= 1'b0;
            rx_sync_reset      <= 1'b0;
            rx_sync_auto_arm   <= 1'b0;
            rx_sync_seed_stuff <= 1'b0;
            read_mode         <= 3'b000;
            imem_we           <= 1'b0;
            imem_addr         <= 10'd0;
            imem_wdata        <= 16'd0;
            tx_load           <= 1'b0;
            tx_data           <= 8'd0;
            tx_fifo_push      <= 1'b0;
            tx_fifo_wdata     <= 8'd0;
            rx_fifo_pop       <= 1'b0;
            tx_fifo_clear     <= 1'b0;
            rx_fifo_clear     <= 1'b0;
            irq_sw_clr        <= 1'b0;
            irq_en_rx_ne      <= 1'b0;
            irq_en_tx_empty   <= 1'b0;
            irq_en_sw         <= 1'b0;
            irq_en_ovf        <= 1'b0;
        end else begin
            // Default single-cycle strobes low
            imem_we         <= 1'b0;
            tx_load         <= 1'b0;
            tx_fifo_push    <= 1'b0;
            rx_fifo_pop     <= 1'b0;
            tx_fifo_clear   <= 1'b0;
            rx_fifo_clear   <= 1'b0;
            irq_sw_clr      <= 1'b0;
            coder_reset     <= 1'b0;
            cnt_reset       <= 1'b0;
            crc_auto_reset  <= 1'b0;
            whiten_reset    <= 1'b0;
            rx_sync_reset   <= 1'b0;
            eng1_reset      <= 1'b0;
            eng1_tx_load    <= 1'b0;
            crc_init_strobe <= 1'b0;
            crc_host_step   <= 1'b0;
            trace_arm       <= 1'b0;
            trace_stop      <= 1'b0;
            trace_rd_req    <= 1'b0;
            dbg_step        <= 1'b0;
            dbg_cnt_clear   <= 1'b0;
            pat_clr         <= 1'b0;
            timer_start     <= 1'b0;
            timer_clr       <= 1'b0;

            // Synchronize SPI inputs
            cs_sync   <= {cs_sync[1:0], spi_cs_n};
            sclk_sync <= {sclk_sync[1:0], spi_sclk};
            mosi_sync <= {mosi_sync[0], spi_mosi};

            if (cs_falling) begin
                bit_cnt      <= 5'd0;
                // Only arm 0x86 pop when MISO shifts out the RX FIFO head byte (read_mode == 3'b000)
                rx_pop_armed <= (read_mode == 3'b000) && ~rx_fifo_empty;
                tx_shift     <= miso_load_val;
            end else if (cs_active) begin
                if (sclk_rise) begin
                    rx_shift <= {rx_shift[21:0], mosi_bit};
                    if (bit_cnt == 5'd23) begin
                        bit_cnt <= 5'd0;
                        // 0x00..0x7F: Write shared 1024x16 IMEM at {imem_bank[2:0], frame_cmd[6:0]}
                        if (frame_cmd[7] == 1'b0) begin
                            imem_we    <= 1'b1;
                            imem_addr  <= {imem_bank, frame_cmd[6:0]};
                            imem_wdata <= frame_data;
                        end else begin
                            case (frame_cmd)
                                8'h80: begin
                                    en           <= frame_data[0];
                                    shift_lsb    <= frame_data[1];
                                    side_pindirs <= frame_data[2];
                                    out_pin_sel  <= frame_data[5:3];
                                    in_pin_sel   <= frame_data[8:6];
                                    jmp_pin_sel  <= frame_data[11:9];
                                    sync_bypass  <= frame_data[12];
                                    resync_mode  <= frame_data[14:13];
                                end
                                8'h81: clk_div <= frame_data;
                                8'h82: begin
                                    tx_load <= 1'b1;
                                    tx_data <= frame_data[7:0];
                                end
                                8'h83: begin
                                    tx_fifo_push  <= 1'b1;
                                    tx_fifo_wdata <= frame_data[7:0];
                                end
                                8'h84: begin
                                    tx_fifo_clear   <= frame_data[0];
                                    rx_fifo_clear   <= frame_data[1];
                                    irq_sw_clr      <= frame_data[2];
                                    irq_en_rx_ne    <= frame_data[3];
                                    irq_en_tx_empty <= frame_data[4];
                                    irq_en_sw       <= frame_data[5];
                                    irq_en_ovf      <= frame_data[6];
                                end
                                8'h85: resync_div_reload <= frame_data;
                                8'h86: begin
                                    if (rx_pop_armed) begin
                                        rx_fifo_pop <= 1'b1;
                                    end
                                end
                                8'h87: begin
                                    line_mode       <= frame_data[1:0];
                                    coder_inv       <= frame_data[2];
                                    diff_tx_en      <= frame_data[3];
                                    bit_stuff_en    <= frame_data[4];
                                    stuff_thresh    <= frame_data[7:5];
                                    coder_reset     <= frame_data[8];
                                    nrzi_init       <= frame_data[9];
                                    crc_tx_en       <= frame_data[10];
                                    crc_rx_en       <= frame_data[11];
                                    crc_init_strobe <= frame_data[12];
                                    crc_init_ones   <= frame_data[13];
                                    crc_xorout      <= frame_data[14];
                                end
                                8'h88: crc_poly[15:0]  <= frame_data;
                                8'h89: crc_poly[31:16] <= frame_data;
                                8'h8A: begin
                                    crc_width_m1      <= frame_data[4:0];
                                    crc_lsb_first     <= frame_data[5];
                                    crc_en            <= frame_data[6];
                                    crc_host_step     <= frame_data[7];
                                    crc_host_step_val <= frame_data[8];
                                    read_mode         <= frame_data[13:11];
                                end
                                8'h8B: begin
                                    imem_bank[0]       <= frame_data[0];
                                    auto_push_en       <= frame_data[1];
                                    auto_pull_en       <= frame_data[2];
                                    cnt_reset          <= frame_data[3];
                                    jmp_page_init[1:0] <= frame_data[5:4];
                                    eng1_en            <= frame_data[6];
                                    eng1_shift_lsb     <= frame_data[7];
                                    eng1_start_pc[7:0] <= frame_data[15:8];
                                end
                                8'h8C: begin
                                    eng1_out_pin_sel  <= frame_data[2:0];
                                    eng1_in_pin_sel   <= frame_data[5:3];
                                    eng1_jmp_pin_sel  <= frame_data[8:6];
                                    eng1_side_pin_sel <= frame_data[11:9];
                                    eng1_reset        <= frame_data[13];
                                end
                                8'h8D: eng1_clk_div <= frame_data;
                                8'h8E: begin
                                    eng1_pin_mask <= frame_data[7:0];
                                    eng1_tx_data  <= frame_data[15:8];
                                    eng1_tx_load  <= 1'b1;
                                end
                                8'h8F: begin
                                    // 0x8F: Gapless CRC header-skip & auto-append config
                                    crc_skip_bytes    <= frame_data[4:0];
                                    crc_auto_en       <= frame_data[5];
                                    crc_append_cnt_m1 <= frame_data[7:6];
                                    crc_auto_reset    <= frame_data[8];
                                end
                                8'h90: crc_seed[15:0]  <= frame_data;
                                8'h91: crc_seed[31:16] <= frame_data;
                                8'h92: begin
                                    // 0x92: BLE 7-bit whitening (x^7+x^4+1) & custom CRC seed enable
                                    whiten_seed      <= frame_data[6:0];
                                    whiten_tx_en     <= frame_data[7];
                                    whiten_rx_en     <= frame_data[8];
                                    whiten_reset     <= frame_data[9];
                                    crc_use_seed     <= frame_data[10];
                                    whiten_auto_skip <= frame_data[11];
                                end
                                8'h93: rx_sync_word[15:0]  <= frame_data;
                                8'h94: rx_sync_word[31:16] <= frame_data;
                                8'h95: begin
                                    // 0x95: RX sync-word / Access-Address correlator config
                                    rx_sync_len_m1     <= frame_data[4:0];
                                    rx_sync_en         <= frame_data[5];
                                    rx_sync_reset      <= frame_data[6];
                                    rx_sync_auto_arm   <= frame_data[7];
                                    rx_sync_seed_stuff <= frame_data[8];
                                end
                                8'h96: begin
                                    // 0x96: Extended 1024x16 IMEM bank / 4-bit page / 10-bit eng1_start_pc
                                    imem_bank          <= frame_data[2:0];
                                    jmp_page_init      <= frame_data[6:3];
                                    eng1_start_pc[9:8] <= frame_data[8:7];
                                end
                                8'h97: begin
                                    // 0x97: Extended protocol primitives (CAN bidir stuffing, glitch filter, 2-pin match, arb detect)
                                    stuff_bidir      <= frame_data[0];
                                    glitch_filter_en <= frame_data[1];
                                    pair_match_val   <= frame_data[10:9];
                                    arb_check_en     <= frame_data[11];
                                end
                                8'h98: begin
                                    // 0x98: Trace buffer config / arm / stop
                                    trace_arm          <= frame_data[0];
                                    trace_stop         <= frame_data[1];
                                    trace_trig_mode    <= frame_data[4:2];
                                    trace_trig_pin_sel <= frame_data[7:5];
                                    trace_div          <= frame_data[15:8];
                                end
                                8'h99: begin
                                    // 0x99: Trace buffer readback address (launches 1-cycle SRAM read)
                                    trace_rd_addr <= frame_data[8:0];
                                    trace_rd_req  <= 1'b1;
                                end
                                8'h9A: begin
                                    // 0x9A: Internal loopback crossbar config
                                    loop_e0_to_e0 <= frame_data[0];
                                    loop_e0_to_e1 <= frame_data[1];
                                    loop_e1_to_e0 <= frame_data[2];
                                    loop_pin_mask <= frame_data[10:3];
                                end
                                8'h9B: begin
                                    // 0x9B: Telemetry & single-step debug control
                                    dbg_step           <= frame_data[0];
                                    dbg_halt           <= frame_data[1];
                                    dbg_cnt_clear      <= frame_data[2];
                                    dbg_mux_sel        <= frame_data[5:3];
                                    read_dbg_not_trace <= frame_data[6];
                                    dbg_ext_sel        <= frame_data[7];
                                end
                                8'h9C: begin
                                    // 0x9C: Programmable 7-bit LFSR scrambler polynomial (reset = 7'h44)
                                    whiten_poly <= frame_data[6:0];
                                end
                                8'h9D: pat_val[15:0]  <= frame_data;
                                8'h9E: pat_val[31:16] <= frame_data;
                                8'h9F: pat_mask[15:0]  <= frame_data;
                                8'hA0: pat_mask[31:16] <= frame_data;
                                8'hA1: begin
                                    // 0xA1: Pattern matcher control
                                    pat_en      <= frame_data[0];
                                    pat_len_m1  <= frame_data[2:1];
                                    pat_clr     <= frame_data[3];
                                    pat_irq_en  <= frame_data[4];
                                    pat_trig_en <= frame_data[5];
                                end
                                8'hA2: timer_reload[15:0] <= frame_data;
                                8'hA3: begin
                                    // 0xA3: Protocol timer / watchdog reload[23:16] + control
                                    timer_reload[23:16] <= frame_data[7:0];
                                    timer_en            <= frame_data[8];
                                    timer_start         <= frame_data[9];
                                    timer_auto_reload   <= frame_data[10];
                                    timer_rst_on_act    <= frame_data[11];
                                    timer_clr           <= frame_data[12];
                                    timer_irq_en        <= frame_data[13];
                                    timer_trig_en       <= frame_data[14];
                                end
                                default: ;
                            endcase
                        end
                    end else begin
                        bit_cnt <= bit_cnt + 5'd1;
                    end
                end

                if (sclk_fall) begin
                    tx_shift <= {tx_shift[22:0], 1'b0};
                end
            end
        end
    end

endmodule
