`default_nettype none

module tt_um_electronics_club_iitk (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (1=output, 0=input)
    input  wire       ena,      // Always 1 when the design is powered
    input  wire       clk,      // 60 MHz nominal clock (exact USB LS 1.5 Mbps, 10BASE-T, BLE 1M)
    input  wire       rst_n     // Active-low reset
);

    wire        en;
    wire [15:0] clk_div;
    wire        shift_lsb;
    wire        side_pindirs;
    wire [2:0]  out_pin_sel;
    wire [2:0]  in_pin_sel;
    wire [2:0]  jmp_pin_sel;
    wire        sync_bypass;
    wire [1:0]  resync_mode;
    wire [15:0] resync_div_reload;

    // Extended engine config & IMEM banking
    wire        imem_bank;
    wire        auto_push_en;
    wire        auto_pull_en;
    wire        cnt_reset;
    wire [1:0]  jmp_page_init;
    wire [4:0]  crc_skip_bytes;
    wire        crc_auto_en;
    wire [1:0]  crc_append_cnt_m1;
    wire        crc_auto_reset;

    // Auxiliary Engine 1 config & I/O
    wire        eng1_en;
    wire        eng1_shift_lsb;
    wire [7:0]  eng1_start_pc;
    wire [2:0]  eng1_out_pin_sel;
    wire [2:0]  eng1_in_pin_sel;
    wire [2:0]  eng1_jmp_pin_sel;
    wire [2:0]  eng1_side_pin_sel;
    wire        eng1_reset;
    wire [15:0] eng1_clk_div;
    wire [7:0]  eng1_pin_mask;
    wire        eng1_tx_load;
    wire [7:0]  eng1_tx_data;
    wire [7:0]  eng1_rx_data;
    wire [7:0]  e0_pc;
    wire [15:0] e0_instr;
    wire        e0_instr_ready;
    wire [7:0]  aux_pc;
    wire [15:0] aux_instr;
    wire        e1_instr_ready;
    wire [7:0]  pin_in_sync;
    wire [7:0]  eng0_uio_out;
    wire [7:0]  eng0_uio_oe;
    wire [7:0]  eng1_uio_out;
    wire [7:0]  eng1_uio_oe;

    // Line coder & bit-stuffer config
    wire [1:0]  line_mode;
    wire        coder_inv;
    wire        diff_tx_en;
    wire        bit_stuff_en;
    wire [2:0]  stuff_thresh;
    wire        coder_reset;
    wire        nrzi_init;
    wire        crc_tx_en;
    wire        crc_rx_en;
    wire        line_err;

    // Configurable CRC engine wires
    wire        crc_init_strobe;
    wire        crc_init_ones;
    wire        crc_use_seed;
    wire [31:0] crc_seed;
    wire        crc_xorout;
    wire [31:0] crc_poly;
    wire [4:0]  crc_width_m1;
    wire        crc_lsb_first;
    wire        crc_en;
    wire        crc_host_step;
    wire        crc_host_step_val;
    wire        crc_eng_bit_en;
    wire        crc_eng_bit_val;
    wire        crc_eng_init;
    wire [31:0] crc_out;
    wire [31:0] crc_next_out;

    // BLE 7-bit data whitening LFSR wires
    wire [6:0]  whiten_seed;
    wire        whiten_tx_en;
    wire        whiten_rx_en;
    wire        whiten_reset;
    wire        whiten_auto_skip;

    // Programmable 1..32-bit RX sync-word / Access-Address correlator wires
    wire [31:0] rx_sync_word;
    wire [4:0]  rx_sync_len_m1;
    wire        rx_sync_en;
    wire        rx_sync_reset;
    wire        rx_sync_auto_arm;
    wire        rx_sync_locked;

    wire        crc_bit_en  = crc_host_step | crc_eng_bit_en;
    wire        crc_bit_val = crc_host_step ? crc_host_step_val : crc_eng_bit_val;
    wire        crc_init_any = crc_init_strobe | crc_eng_init;

    wire        imem_we;
    wire [7:0]  imem_addr;
    wire [15:0] imem_wdata;

    wire        tx_load;
    wire [7:0]  tx_data;
    wire [7:0]  rx_data;

    // TX FIFO (host -> engine)
    wire        tx_fifo_push;
    wire [7:0]  tx_fifo_wdata;
    wire        tx_fifo_pop;
    wire [7:0]  tx_fifo_rdata;
    wire        tx_fifo_clear;
    wire        tx_fifo_empty;
    wire        tx_fifo_full;
    wire [7:0]  tx_fifo_count;
    wire        tx_ovf;

    // RX FIFO (engine -> host)
    wire        rx_fifo_push;
    wire [7:0]  rx_fifo_wdata;
    wire        rx_fifo_pop;
    wire [7:0]  rx_fifo_rdata;
    wire        rx_fifo_clear;
    wire        rx_fifo_empty;
    wire        rx_fifo_full;
    wire [7:0]  rx_fifo_count;
    wire        rx_ovf;

    wire        irq_sw;
    wire        irq_sw_clr;
    wire        host_miso;
    wire        host_irq;

    host_spi_loader u_loader (
        .clk               (clk),
        .rst_n             (rst_n),
        .spi_cs_n          (ui_in[0]),
        .spi_sclk          (ui_in[1]),
        .spi_mosi          (ui_in[2]),
        .spi_miso          (host_miso),
        .en                (en),
        .clk_div           (clk_div),
        .shift_lsb         (shift_lsb),
        .side_pindirs      (side_pindirs),
        .out_pin_sel       (out_pin_sel),
        .in_pin_sel        (in_pin_sel),
        .jmp_pin_sel       (jmp_pin_sel),
        .sync_bypass       (sync_bypass),
        .resync_mode       (resync_mode),
        .resync_div_reload (resync_div_reload),
        .imem_bank         (imem_bank),
        .auto_push_en      (auto_push_en),
        .auto_pull_en      (auto_pull_en),
        .cnt_reset         (cnt_reset),
        .jmp_page_init     (jmp_page_init),
        .crc_skip_bytes    (crc_skip_bytes),
        .crc_auto_en       (crc_auto_en),
        .crc_append_cnt_m1 (crc_append_cnt_m1),
        .crc_auto_reset    (crc_auto_reset),
        .eng1_en           (eng1_en),
        .eng1_shift_lsb    (eng1_shift_lsb),
        .eng1_start_pc     (eng1_start_pc),
        .eng1_out_pin_sel  (eng1_out_pin_sel),
        .eng1_in_pin_sel   (eng1_in_pin_sel),
        .eng1_jmp_pin_sel  (eng1_jmp_pin_sel),
        .eng1_side_pin_sel (eng1_side_pin_sel),
        .eng1_reset        (eng1_reset),
        .eng1_clk_div      (eng1_clk_div),
        .eng1_pin_mask     (eng1_pin_mask),
        .eng1_tx_load      (eng1_tx_load),
        .eng1_tx_data      (eng1_tx_data),
        .eng1_rx_data      (eng1_rx_data),
        .line_mode         (line_mode),
        .coder_inv         (coder_inv),
        .diff_tx_en        (diff_tx_en),
        .bit_stuff_en      (bit_stuff_en),
        .stuff_thresh      (stuff_thresh),
        .coder_reset       (coder_reset),
        .nrzi_init         (nrzi_init),
        .crc_tx_en         (crc_tx_en),
        .crc_rx_en         (crc_rx_en),
        .line_err          (line_err),
        .crc_init_strobe   (crc_init_strobe),
        .crc_init_ones     (crc_init_ones),
        .crc_use_seed      (crc_use_seed),
        .crc_seed          (crc_seed),
        .crc_xorout        (crc_xorout),
        .crc_poly          (crc_poly),
        .crc_width_m1      (crc_width_m1),
        .crc_lsb_first     (crc_lsb_first),
        .crc_en            (crc_en),
        .crc_host_step     (crc_host_step),
        .crc_host_step_val (crc_host_step_val),
        .crc_out           (crc_out),
        .whiten_seed       (whiten_seed),
        .whiten_tx_en      (whiten_tx_en),
        .whiten_rx_en      (whiten_rx_en),
        .whiten_reset      (whiten_reset),
        .whiten_auto_skip  (whiten_auto_skip),
        .rx_sync_word      (rx_sync_word),
        .rx_sync_len_m1    (rx_sync_len_m1),
        .rx_sync_en        (rx_sync_en),
        .rx_sync_reset     (rx_sync_reset),
        .rx_sync_auto_arm  (rx_sync_auto_arm),
        .rx_sync_locked    (rx_sync_locked),
        .imem_we           (imem_we),
        .imem_addr         (imem_addr),
        .imem_wdata        (imem_wdata),
        .tx_load           (tx_load),
        .tx_data           (tx_data),
        .rx_data           (rx_data),
        .tx_fifo_push      (tx_fifo_push),
        .tx_fifo_wdata     (tx_fifo_wdata),
        .rx_fifo_pop       (rx_fifo_pop),
        .rx_fifo_rdata     (rx_fifo_rdata),
        .tx_fifo_clear     (tx_fifo_clear),
        .rx_fifo_clear     (rx_fifo_clear),
        .tx_fifo_empty     (tx_fifo_empty),
        .tx_fifo_full      (tx_fifo_full),
        .rx_fifo_empty     (rx_fifo_empty),
        .rx_fifo_full      (rx_fifo_full),
        .rx_fifo_count     (rx_fifo_count),
        .tx_ovf            (tx_ovf),
        .rx_ovf            (rx_ovf),
        .irq_sw            (irq_sw),
        .irq_sw_clr        (irq_sw_clr),
        .host_irq          (host_irq)
    );

    crc_engine u_crc (
        .clk         (clk),
        .rst_n       (rst_n),
        .en          (crc_en),
        .init_strobe (crc_init_any),
        .init_ones   (crc_init_ones),
        .use_seed    (crc_use_seed),
        .seed        (crc_seed),
        .lsb_first   (crc_lsb_first),
        .xorout      (crc_xorout),
        .width_m1    (crc_width_m1),
        .poly        (crc_poly),
        .bit_en      (crc_bit_en),
        .bit_in      (crc_bit_val),
        .crc_out     (crc_out),
        .crc_next_out(crc_next_out)
    );

    sync_fifo #(
        .DATA_W (8),
        .DEPTH  (128),
        .ADDR_W (7)
    ) u_tx_fifo (
        .clk      (clk),
        .rst_n    (rst_n),
        .clear    (tx_fifo_clear),
        .wr_en    (tx_fifo_push),
        .wr_data  (tx_fifo_wdata),
        .rd_en    (tx_fifo_pop),
        .rd_data  (tx_fifo_rdata),
        .full     (tx_fifo_full),
        .empty    (tx_fifo_empty),
        .count    (tx_fifo_count),
        .overflow (tx_ovf)
    );

    sync_fifo #(
        .DATA_W (8),
        .DEPTH  (128),
        .ADDR_W (7)
    ) u_rx_fifo (
        .clk      (clk),
        .rst_n    (rst_n),
        .clear    (rx_fifo_clear),
        .wr_en    (rx_fifo_push),
        .wr_data  (rx_fifo_wdata),
        .rd_en    (rx_fifo_pop),
        .rd_data  (rx_fifo_rdata),
        .full     (rx_fifo_full),
        .empty    (rx_fifo_empty),
        .count    (rx_fifo_count),
        .overflow (rx_ovf)
    );

    // --------------------------------------------------------
    // Shared 256x16 IHP SRAM Macro + 1-cycle Read Arbiter
    // --------------------------------------------------------
    reg        sram_rsp_valid;
    reg        sram_rsp_for_aux;
    reg [7:0]  sram_rsp_addr;

    reg        e0_instr_valid;
    reg [7:0]  e0_fetched_pc;
    reg [15:0] e0_instr_q;

    reg        e1_instr_valid;
    reg [7:0]  e1_fetched_pc;
    reg [15:0] e1_instr_q;

    wire [15:0] sram_dout;

    wire e0_sram_hit = sram_rsp_valid && !sram_rsp_for_aux && (sram_rsp_addr == e0_pc);
    wire e1_sram_hit = sram_rsp_valid &&  sram_rsp_for_aux && (sram_rsp_addr == aux_pc);

    assign e0_instr_ready = (e0_instr_valid && (e0_fetched_pc == e0_pc)) || e0_sram_hit;
    assign e1_instr_ready = (e1_instr_valid && (e1_fetched_pc == aux_pc)) || e1_sram_hit;
    assign e0_instr       = e0_sram_hit ? sram_dout : e0_instr_q;
    assign aux_instr      = e1_sram_hit ? sram_dout : e1_instr_q;

    wire e0_need_fetch = !e0_instr_ready;
    wire e1_need_fetch = eng1_en && !e1_instr_ready;

    // Priority: 1) host IMEM write, 2) Engine 0 fetch, 3) Engine 1 fetch
    wire       sram_we    = imem_we;
    wire       sram_rd_e0 = !imem_we && e0_need_fetch;
    wire       sram_rd_e1 = !imem_we && !e0_need_fetch && e1_need_fetch;
    wire       sram_men   = sram_we | sram_rd_e0 | sram_rd_e1;
    wire       sram_ren   = !sram_we && (sram_rd_e0 | sram_rd_e1);
    wire [7:0] sram_addr  = sram_we ? imem_addr : (sram_rd_e0 ? e0_pc : aux_pc);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sram_rsp_valid   <= 1'b0;
            sram_rsp_for_aux <= 1'b0;
            sram_rsp_addr    <= 8'd0;
            e0_instr_valid   <= 1'b0;
            e0_fetched_pc    <= 8'd0;
            e0_instr_q       <= 16'd0;
            e1_instr_valid   <= 1'b0;
            e1_fetched_pc    <= 8'd0;
            e1_instr_q       <= 16'd0;
        end else if (imem_we) begin
            // Invalidate cached instructions on host write
            sram_rsp_valid <= 1'b0;
            e0_instr_valid <= 1'b0;
            e1_instr_valid <= 1'b0;
        end else begin
            // Capture completed SRAM read from previous cycle
            if (sram_rsp_valid) begin
                if (sram_rsp_for_aux) begin
                    e1_instr_q     <= sram_dout;
                    e1_fetched_pc  <= sram_rsp_addr;
                    e1_instr_valid <= 1'b1;
                end else begin
                    e0_instr_q     <= sram_dout;
                    e0_fetched_pc  <= sram_rsp_addr;
                    e0_instr_valid <= 1'b1;
                end
            end

            // Track newly launched SRAM read
            sram_rsp_valid   <= sram_ren;
            sram_rsp_for_aux <= sram_rd_e1;
            sram_rsp_addr    <= sram_rd_e0 ? e0_pc : aux_pc;
        end
    end

    // Instance name "sram" matches MACROS and PDN_MACRO_CONNECTIONS in src/config.json
    RM_IHPSG13_1P_256x16_c2_bm_bist sram (
        .A_CLK      (clk),
        .A_MEN      (sram_men),
        .A_WEN      (sram_we),
        .A_REN      (sram_ren),
        .A_ADDR     (sram_addr),
        .A_DIN      (imem_wdata),
        .A_DLY      (1'b1),      // mandatory tie-high per IHP macro datasheet
        .A_DOUT     (sram_dout),
        .A_BM       (16'hFFFF),
        .A_BIST_CLK (1'b0),
        .A_BIST_EN  (1'b0),
        .A_BIST_MEN (1'b0),
        .A_BIST_WEN (1'b0),
        .A_BIST_REN (1'b0),
        .A_BIST_ADDR(8'd0),
        .A_BIST_DIN (16'd0),
        .A_BIST_BM  (16'd0)
    );

    proto_engine u_engine (
        .clk               (clk),
        .rst_n             (rst_n),
        .en                (en),
        .clk_div           (clk_div),
        .shift_lsb         (shift_lsb),
        .side_pindirs      (side_pindirs),
        .out_pin_sel       (out_pin_sel),
        .in_pin_sel        (in_pin_sel),
        .jmp_pin_sel       (jmp_pin_sel),
        .sync_bypass       (sync_bypass),
        .resync_mode       (resync_mode),
        .resync_div_reload (resync_div_reload),
        .auto_push_en      (auto_push_en),
        .auto_pull_en      (auto_pull_en),
        .cnt_reset         (cnt_reset),
        .jmp_page_init     (jmp_page_init),
        .crc_skip_bytes    (crc_skip_bytes),
        .crc_auto_en       (crc_auto_en),
        .crc_append_cnt_m1 (crc_append_cnt_m1),
        .crc_auto_reset    (crc_auto_reset),
        .whiten_seed       (whiten_seed),
        .whiten_tx_en      (whiten_tx_en),
        .whiten_rx_en      (whiten_rx_en),
        .whiten_reset      (whiten_reset),
        .whiten_auto_skip  (whiten_auto_skip),
        .rx_sync_word      (rx_sync_word),
        .rx_sync_len_m1    (rx_sync_len_m1),
        .rx_sync_en        (rx_sync_en),
        .rx_sync_reset     (rx_sync_reset),
        .rx_sync_auto_arm  (rx_sync_auto_arm),
        .rx_sync_locked    (rx_sync_locked),
        .line_mode         (line_mode),
        .coder_inv         (coder_inv),
        .diff_tx_en        (diff_tx_en),
        .bit_stuff_en      (bit_stuff_en),
        .stuff_thresh      (stuff_thresh),
        .coder_reset       (coder_reset),
        .nrzi_init         (nrzi_init),
        .crc_tx_en         (crc_tx_en),
        .crc_rx_en         (crc_rx_en),
        .line_err          (line_err),
        .crc_eng_bit_en    (crc_eng_bit_en),
        .crc_eng_bit_val   (crc_eng_bit_val),
        .crc_eng_init      (crc_eng_init),
        .crc_out_in        (crc_out),
        .crc_next_out_in   (crc_next_out),
        .pc                (e0_pc),
        .instr             (e0_instr),
        .instr_ready       (e0_instr_ready),
        .pin_in_out        (pin_in_sync),
        .tx_load           (tx_load),
        .tx_data           (tx_data),
        .rx_data           (rx_data),
        .tx_fifo_pop       (tx_fifo_pop),
        .tx_fifo_rdata     (tx_fifo_rdata),
        .tx_fifo_empty     (tx_fifo_empty),
        .rx_fifo_push      (rx_fifo_push),
        .rx_fifo_wdata     (rx_fifo_wdata),
        .rx_fifo_full      (rx_fifo_full),
        .irq_sw_clr        (irq_sw_clr),
        .irq_sw            (irq_sw),
        .uio_in            (uio_in),
        .uio_out           (eng0_uio_out),
        .uio_oe            (eng0_uio_oe)
    );

    aux_engine u_aux_engine (
        .clk          (clk),
        .rst_n        (rst_n),
        .en           (eng1_en),
        .eng_reset    (eng1_reset),
        .start_pc     (eng1_start_pc),
        .clk_div      (eng1_clk_div),
        .shift_lsb    (eng1_shift_lsb),
        .out_pin_sel  (eng1_out_pin_sel),
        .in_pin_sel   (eng1_in_pin_sel),
        .jmp_pin_sel  (eng1_jmp_pin_sel),
        .side_pin_sel (eng1_side_pin_sel),
        .tx_load      (eng1_tx_load),
        .tx_data      (eng1_tx_data),
        .pc           (aux_pc),
        .instr        (aux_instr),
        .instr_ready  (e1_instr_ready),
        .pin_in       (pin_in_sync),
        .uio_out      (eng1_uio_out),
        .uio_oe       (eng1_uio_oe),
        .rx_data      (eng1_rx_data)
    );

    // Per-pin ownership mux: eng1_pin_mask[p]=1 assigns uio[p] to Engine 1, 0 to Engine 0
    assign uio_out = (eng1_uio_out & eng1_pin_mask) | (eng0_uio_out & ~eng1_pin_mask);
    assign uio_oe  = (eng1_uio_oe  & eng1_pin_mask) | (eng0_uio_oe  & ~eng1_pin_mask);

    // Output assignments
    assign uo_out[0]   = host_miso;
    assign uo_out[1]   = host_irq;
    assign uo_out[7:2] = 6'b000000;

    // Prevent unused-signal lint warnings in Tiny Tapeout precheck
    wire _unused = &{ena, ui_in[7:3], tx_fifo_count, imem_bank, 1'b0};

endmodule
