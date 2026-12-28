`default_nettype none

module proto_engine (
    input  wire        clk,
    input  wire        rst_n,        // Active-low reset (ASIC standard)
    input  wire        en,           // 1 = run engine, 0 = paused

    // Configuration registers (driven by host_spi_loader)
    input  wire [15:0] clk_div,           // 0 = full speed; N = 1 tick every (N+1) clocks
    input  wire        shift_lsb,         // 0 = MSB-first (SPI/I2C), 1 = LSB-first (UART/USB/Eth)
    input  wire        side_pindirs,      // 0 = side-set drives uio_out[0], 1 = drives uio_oe[0]
    input  wire [2:0]  out_pin_sel,       // Which uio pin OUT drives
    input  wire [2:0]  in_pin_sel,        // Which uio pin IN/edge-resync samples
    input  wire [2:0]  jmp_pin_sel,       // Which uio pin JMP PIN/!PIN checks
    input  wire        sync_bypass,       // 0 = 2-FF synchronized uio_in (safe), 1 = raw uio_in
    input  wire [1:0]  resync_mode,       // 00=off, 01=falling, 10=rising, 11=both edges on in_pin_sel
    input  wire [15:0] resync_div_reload, // div_cnt reload value on edge resync

    // Auto-push / auto-pull & counter reset (cmd 0x8B)
    input  wire        auto_push_en,      // Auto-push ISR -> RX FIFO every 8 decoded RX bits
    input  wire        auto_pull_en,      // Auto-pull TX FIFO -> OSR every 8 payload TX bits
    input  wire        cnt_reset,         // Strobe: reset rep_rem, osr/isr bit counts, jmp_page
    input  wire [3:0]  jmp_page_init,     // Value loaded into jmp_page on cnt_reset

    // Gapless CRC header-skip & auto-append config (cmd 0x8F)
    input  wire [4:0]  crc_skip_bytes,    // Initial TX bytes skipped before auto-init & enable CRC
    input  wire        crc_auto_en,       // Enable gapless CRC skip + auto-append
    input  wire [1:0]  crc_append_cnt_m1, // Number of CRC bytes to append minus 1 (0..3 -> 1..4 bytes)
    input  wire        crc_auto_reset,    // Strobe: reload skip counter, clear append state

    // 7-bit LFSR data whitening / scrambler config (cmd 0x92, poly cmd 0x9C default 7'h44)
    input  wire [6:0]  whiten_seed,       // LFSR init seed (BLE: {1'b1, ch[5:0]})
    input  wire [6:0]  whiten_poly,       // Galois LFSR tap mask (default 7'h44 = x^7+x^4+1)
    input  wire        whiten_tx_en,      // Enable TX whitening (pre-line-coding, post-CRC)
    input  wire        whiten_rx_en,      // Enable RX de-whitening (post-line-coding, pre-CRC/ISR)
    input  wire        whiten_reset,      // Strobe: reload TX/RX whitening LFSRs from whiten_seed
    input  wire        whiten_auto_skip,  // Gate TX whitening with crc_skip_bytes & stay on for CRC append

    // Extended protocol primitives (cmd 0x97)
    input  wire        stuff_bidir,       // 0=1s-stuffing (USB/HDLC), 1=bidirectional 0/1 stuffing (CAN)
    input  wire        glitch_filter_en,  // 1=3-sample majority voter on synchronized uio_in
    input  wire [1:0]  pair_match_val,    // 2-pin pattern for WAIT/JMP pair match (default 2'b00 = USB SE0)
    input  wire        arb_check_en,      // 1=flag arb_lost if engine drove recessive 1 & sampled 0
    output reg         arb_lost,          // Sticky bus contention/arbitration-loss flag (cleared by coder_reset)

    // Programmable 1..32-bit RX sync-word / Access-Address correlator (cmds 0x93..0x95)
    input  wire [31:0] rx_sync_word,      // Target sync word / BLE Access Address
    input  wire [4:0]  rx_sync_len_m1,    // Match length minus 1 (0..31 -> 1..32 bits)
    input  wire        rx_sync_en,        // Hunt for sync word on OP_IN before capturing payload
    input  wire        rx_sync_reset,     // Strobe: clear shift register and disarm rx_sync_locked
    input  wire        rx_sync_auto_arm,  // On match: arm CRC (init+enable) & whitening & reset isr_bit_cnt
    input  wire        rx_sync_seed_stuff,// 1=seed ones_cnt_rx/last_bit_rx from matched sync bit (e.g. CAN SOF)
    output reg         rx_sync_locked,    // High once sync word matched (cleared by rx_sync_reset)

    // Line coder & bit-stuffer configuration (cmd 0x87)
    input  wire [1:0]  line_mode,         // 00=NRZ/bypass, 01=NRZI, 10=Manchester
    input  wire        coder_inv,         // Polarity inversion for NRZI / Manchester
    input  wire        diff_tx_en,        // 1 = also drive complementary out_pin_sel ^ 1
    input  wire        bit_stuff_en,      // 1 = TX bit-stuff / RX bit-unstuff (1s stuffing)
    input  wire [2:0]  stuff_thresh,      // Consecutive 1s before stuffed 0 (0 treated as 6)
    input  wire        coder_reset,       // Strobe: reset coder state & line_err
    input  wire        nrzi_init,         // Initial NRZI line level loaded on coder_reset
    input  wire        crc_tx_en,         // Feed raw (pre-stuff/pre-encode) TX bits to CRC
    input  wire        crc_rx_en,         // Feed decoded (post-unstuff/post-decode) RX bits to CRC
    output reg         line_err,          // Sticky RX bit-stuff or Manchester violation flag

    // CRC engine feed (combinational pulse on payload bit transfer)
    output wire        crc_eng_bit_en,
    output wire        crc_eng_bit_val,
    output wire        crc_eng_init,
    input  wire [31:0] crc_out_in,
    input  wire [31:0] crc_next_out_in,

    // External shared 1024x16 IHP SRAM instruction fetch port
    output reg  [9:0]  pc,
    input  wire [15:0] instr,
    input  wire        instr_ready,
    output wire [7:0]  pin_in_out,

    // Legacy direct OSR load + RX data interface
    input  wire        tx_load,
    input  wire [7:0]  tx_data,
    output wire [7:0]  rx_data,

    // Engine <-> FIFO interfaces (combinational strobes so back-to-back PUSH/PULL at clk_div=0 see updated state)
    output wire        tx_fifo_pop,
    input  wire [7:0]  tx_fifo_rdata,
    input  wire        tx_fifo_ready,
    input  wire        tx_fifo_empty,

    output wire        rx_fifo_push,
    output wire [7:0]  rx_fifo_wdata,
    input  wire        rx_fifo_full,

    // Software IRQ latch (set by OP_IRQ, cleared by host)
    input  wire        irq_sw_clr,
    output reg         irq_sw,

    // Tiny Tapeout bidirectional protocol bus
    input  wire [7:0]  uio_in,
    output reg  [7:0]  uio_out,
    output reg  [7:0]  uio_oe,

    // Read-only telemetry & byte-completion strobes (v0.9 debug)
    output wire [7:0]  dbg_reg_x,
    output wire [7:0]  dbg_reg_y,
    output wire [7:0]  dbg_osr,
    output wire [3:0]  dbg_jmp_page,
    output wire        dbg_se0,
    output wire        tx_byte_done,
    output wire        rx_byte_done
);

    // --------------------------------------------------------
    // Opcodes (3'b110 = JMPY: JMP Y-- / JMP SE0 / JMP !SE0)
    // --------------------------------------------------------
    localparam [2:0] OP_JMP  = 3'b000;
    localparam [2:0] OP_WAIT = 3'b001;
    localparam [2:0] OP_IN   = 3'b010;
    localparam [2:0] OP_OUT  = 3'b011;
    localparam [2:0] OP_FIFO = 3'b100; // operand[7]: 0=PUSH, 1=PULL; operand[0]: 1=BLOCK
    localparam [2:0] OP_SET  = 3'b101; // dst 3'b100: jmp_page; dst 3'b101: CRC gate/init/load OSR
    localparam [2:0] OP_JMPY = 3'b110; // operand[7:6]: 00=Y--, 01=!SE0, 10=SE0
    localparam [2:0] OP_IRQ  = 3'b111; // operand=0 -> NOP; operand[7]=1 -> clear irq_sw; else set irq_sw

    localparam [1:0] MODE_NRZ   = 2'b00;
    localparam [1:0] MODE_NRZI  = 2'b01;
    localparam [1:0] MODE_MANCH = 2'b10;

    // --------------------------------------------------------
    // Internal Registers (instruction memory lives in external IHP SRAM macro)
    // --------------------------------------------------------
    reg [3:0]  jmp_page;
    reg [15:0] div_cnt;
    reg [2:0]  delay_cnt;
    reg [4:0]  rep_rem;
    reg [2:0]  osr_bit_cnt;
    reg [2:0]  isr_bit_cnt;
    reg [7:0]  reg_x;
    reg [7:0]  reg_y;
    reg [7:0]  osr;
    reg [7:0]  isr;

    // Line coder / bit-stuffer state
    reg       nrzi_tx_state;
    reg       nrzi_rx_prev;
    reg [2:0] ones_cnt_tx;
    reg [2:0] ones_cnt_rx;
    reg       last_bit_tx;
    reg       last_bit_rx;
    reg       manch_tx_phase;
    reg       manch_rx_phase;
    reg       manch_rx_first;
    reg       arb_driving_rec;
    reg       crc_run_en; // Microcode CRC gate (default 1 for v0.3 compatibility; controlled by SET CRC / auto-CRC)
    reg [4:0] crc_skip_rem;
    reg       crc_appending;
    reg [1:0] crc_append_rem;
    reg [1:0] crc_append_idx;
    reg [6:0]  whiten_tx_lfsr;
    reg [6:0]  whiten_rx_lfsr;
    reg        whiten_tx_active;
    reg [31:0] rx_sync_sh;
    reg [5:0]  rx_sync_bits;

    // 2-FF input synchronizer + optional 3-sample majority-vote glitch filter
    reg [7:0]  uio_sync1;
    reg [7:0]  uio_sync2;
    reg [7:0]  uio_sync3;
    reg [7:0]  uio_sync4;
    reg        prev_in_pin;

    wire [7:0] uio_filt   = (uio_sync2 & uio_sync3) | (uio_sync3 & uio_sync4) | (uio_sync2 & uio_sync4);
    wire [7:0] pin_in     = sync_bypass ? uio_in : (glitch_filter_en ? uio_filt : uio_sync2);
    wire       cur_in_pin = pin_in[in_pin_sel];
    wire       pin_se0    = ({pin_in[in_pin_sel ^ 3'd1], pin_in[in_pin_sel]} == pair_match_val);
    wire       in_fall    =  prev_in_pin & ~cur_in_pin;
    wire       in_rise    = ~prev_in_pin &  cur_in_pin;
    wire       resync_hit = (resync_mode[0] & in_fall) | (resync_mode[1] & in_rise);

    assign pin_in_out = pin_in;
    assign rx_data    = isr;

    // Decode current instruction from external SRAM fetch
    wire [2:0]  opcode   = instr[15:13];
    wire [2:0]  delay    = instr[12:10];
    wire        side_en  = instr[9];
    wire        side_val = instr[8];
    wire [7:0]  operand  = instr[7:0];

    // Next output payload bit based on shift direction
    wire out_bit = shift_lsb ? osr[0] : osr[7];

    wire [2:0] eff_stuff_thresh = (stuff_thresh == 3'd0) ? 3'd6 : stuff_thresh;

    // Execution tick qualifier (resets and SRAM fetch readiness gate execution)
    wire exec_tick  = en && instr_ready && !coder_reset && !cnt_reset && !crc_auto_reset && !whiten_reset && !rx_sync_reset && !resync_hit &&
                      (div_cnt == 16'd0) && (delay_cnt == 3'd0);
    wire is_out_op  = exec_tick && (opcode == OP_OUT);
    wire is_in_op   = exec_tick && (opcode == OP_IN);
    wire is_push_op = exec_tick && (opcode == OP_FIFO) && (operand[7] == 1'b0);
    wire is_pull_op = exec_tick && (opcode == OP_FIFO) && (operand[7] == 1'b1);

    // Programmable 7-bit Galois LFSR scrambler/whitening steps (LSB-first output bit [0])
    wire [6:0] whiten_tx_next = {1'b0, whiten_tx_lfsr[6:1]} ^ (whiten_tx_lfsr[0] ? whiten_poly : 7'h00);
    wire [6:0] whiten_rx_next = {1'b0, whiten_rx_lfsr[6:1]} ^ (whiten_rx_lfsr[0] ? whiten_poly : 7'h00);
    wire       tx_whiten_bit  = (whiten_tx_en && whiten_tx_active) ? whiten_tx_lfsr[0] : 1'b0;
    wire       tx_whitened    = out_bit ^ tx_whiten_bit;

    // TX bit-stuff / Manchester phase decoding (supports 1s-stuffing and CAN bidirectional 0/1 stuffing)
    wire tx_stuff_now   = (line_mode != MODE_MANCH) && bit_stuff_en && (ones_cnt_tx == eff_stuff_thresh);
    wire tx_stuff_val   = stuff_bidir ? ~last_bit_tx : 1'b0;
    wire tx_payload_bit = tx_stuff_now ? tx_stuff_val : tx_whitened;
    wire tx_nrzi_toggle = coder_inv ? tx_payload_bit : ~tx_payload_bit;
    wire tx_nrzi_next   = tx_nrzi_toggle ? ~nrzi_tx_state : nrzi_tx_state;
    // IEEE 802.3 Manchester (coder_inv=0): 1 => L->H, 0 => H->L
    wire tx_manch_bit   = (manch_tx_phase == 1'b0) ? ~(tx_whitened ^ coder_inv) : (tx_whitened ^ coder_inv);

    reg tx_line_bit;
    always @(*) begin
        case (line_mode)
            MODE_NRZ:   tx_line_bit = tx_payload_bit;
            MODE_NRZI:  tx_line_bit = tx_nrzi_next;
            MODE_MANCH: tx_line_bit = tx_manch_bit;
            default:    tx_line_bit = tx_payload_bit;
        endcase
    end

    // RX decode helpers
    wire rx_sync_hunting   = rx_sync_en && !rx_sync_locked;
    wire rx_nrzi_bit       = (cur_in_pin != nrzi_rx_prev) ? coder_inv : ~coder_inv;
    wire rx_manch_err      = (manch_rx_first == cur_in_pin);
    wire rx_manch_bit      = cur_in_pin ^ coder_inv; // L->H (01) => 1, H->L (10) => 0 when coder_inv=0
    wire rx_stuff_now      = !rx_sync_hunting && (line_mode != MODE_MANCH) && bit_stuff_en &&
                             (ones_cnt_rx == eff_stuff_thresh);

    reg rx_line_dec_bit;
    always @(*) begin
        case (line_mode)
            MODE_NRZ:   rx_line_dec_bit = cur_in_pin;
            MODE_NRZI:  rx_line_dec_bit = rx_nrzi_bit;
            MODE_MANCH: rx_line_dec_bit = rx_manch_bit;
            default:    rx_line_dec_bit = cur_in_pin;
        endcase
    end
    wire rx_whiten_en_eff  = whiten_rx_en && !rx_sync_hunting;
    wire rx_whiten_bit     = rx_whiten_en_eff ? whiten_rx_lfsr[0] : 1'b0;
    wire rx_dec_bit        = rx_line_dec_bit ^ rx_whiten_bit;

    wire [31:0] rx_sync_mask     = (rx_sync_len_m1 == 5'd31)
        ? 32'hFFFF_FFFF
        : ((32'd1 << (rx_sync_len_m1 + 5'd1)) - 32'd1);
    wire [31:0] next_rx_sync_sh  = shift_lsb ? {rx_line_dec_bit, rx_sync_sh[31:1]}
                                             : {rx_sync_sh[30:0], rx_line_dec_bit};
    wire [31:0] rx_sync_cand     = shift_lsb ? (next_rx_sync_sh >> (5'd31 - rx_sync_len_m1))
                                             : (next_rx_sync_sh & rx_sync_mask);
    wire        rx_sync_eq       = (rx_sync_cand == (rx_sync_word & rx_sync_mask));

    wire is_out_payload_bit = is_out_op && ((line_mode == MODE_MANCH) ? (manch_tx_phase == 1'b1) : !tx_stuff_now);
    wire is_in_payload_bit  = is_in_op  && ((line_mode == MODE_MANCH) ? (manch_rx_phase == 1'b1) : !rx_stuff_now);
    wire rx_sync_match      = rx_sync_hunting && is_in_payload_bit &&
                              (rx_sync_bits >= {1'b0, rx_sync_len_m1}) && rx_sync_eq;

    wire tx_crc_fire = crc_tx_en && crc_run_en && is_out_payload_bit;
    wire rx_crc_fire = crc_rx_en && crc_run_en && is_in_payload_bit && !rx_sync_hunting;

    wire crc_auto_init         = crc_auto_en && is_out_payload_bit && (osr_bit_cnt == 3'd7) && (crc_skip_rem == 5'd1);
    wire crc_auto_append_start = crc_auto_en && is_out_payload_bit && (osr_bit_cnt == 3'd7) &&
                                 (crc_skip_rem == 5'd0) && !crc_appending && tx_fifo_empty && !tx_load && crc_run_en;
    wire crc_auto_append_next  = crc_auto_en && is_out_payload_bit && (osr_bit_cnt == 3'd7) &&
                                 crc_appending && (crc_append_rem != 2'd0) && !tx_load;

    assign crc_eng_bit_en  = tx_crc_fire | rx_crc_fire;
    assign crc_eng_bit_val = tx_crc_fire ? out_bit : rx_dec_bit;
    assign crc_eng_init    = (exec_tick && (opcode == OP_SET) &&
                             (operand[7:5] == 3'b101) && (operand[2] == 1'b0) && operand[1]) ||
                             crc_auto_init || (rx_sync_match && rx_sync_auto_arm);

    // Auto-push / auto-pull qualifiers
    wire       tx_avail       = !tx_fifo_empty && tx_fifo_ready;
    wire [7:0] next_isr       = shift_lsb ? {rx_dec_bit, isr[7:1]} : {isr[6:0], rx_dec_bit};
    wire       auto_pull_fire = auto_pull_en && !crc_appending && is_out_payload_bit &&
                                (osr_bit_cnt == 3'd7) && tx_avail && !tx_load;
    wire       auto_push_fire = auto_push_en && is_in_payload_bit && !rx_sync_hunting && (isr_bit_cnt == 3'd7);

    // Combinational FIFO strobes (exact same-cycle update on back-to-back PUSH/PULL even at clk_div=0)
    // Skip pop if legacy host tx_load overrides OSR on the same cycle.
    assign rx_fifo_push  = (is_push_op && !(operand[0] && rx_fifo_full)) || auto_push_fire;
    assign rx_fifo_wdata = auto_push_fire ? next_isr : isr;
    assign tx_fifo_pop   = ((is_pull_op && tx_avail) || auto_pull_fire) && !tx_load;

    // --------------------------------------------------------
    // Core Execution Engine
    // --------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pc             <= 10'd0;
            jmp_page       <= 4'd0;
            div_cnt        <= 16'd0;
            delay_cnt      <= 3'd0;
            rep_rem        <= 5'd0;
            osr_bit_cnt    <= 3'd0;
            isr_bit_cnt    <= 3'd0;
            reg_x          <= 8'd0;
            reg_y          <= 8'd0;
            osr            <= 8'd0;
            isr            <= 8'd0;
            nrzi_tx_state  <= 1'b0;
            nrzi_rx_prev   <= 1'b0;
            ones_cnt_tx    <= 3'd0;
            ones_cnt_rx    <= 3'd0;
            last_bit_tx    <= 1'b0;
            last_bit_rx    <= 1'b0;
            manch_tx_phase <= 1'b0;
            manch_rx_phase <= 1'b0;
            manch_rx_first <= 1'b0;
            crc_run_en     <= 1'b1;
            crc_skip_rem   <= 5'd0;
            crc_appending  <= 1'b0;
            crc_append_rem <= 2'd0;
            crc_append_idx <= 2'd0;
            whiten_tx_lfsr <= 7'd0;
            whiten_rx_lfsr <= 7'd0;
            whiten_tx_active <= 1'b0;
            rx_sync_sh       <= 32'd0;
            rx_sync_bits     <= 6'd0;
            rx_sync_locked   <= 1'b0;
            line_err         <= 1'b0;
            arb_driving_rec  <= 1'b0;
            arb_lost         <= 1'b0;
            uio_sync1      <= 8'd0;
            uio_sync2      <= 8'd0;
            uio_sync3      <= 8'd0;
            uio_sync4      <= 8'd0;
            prev_in_pin    <= 1'b0;
            irq_sw         <= 1'b0;
            uio_out        <= 8'd0;
            uio_oe         <= 8'd0;
        end else begin
            // Always synchronize external protocol inputs
            uio_sync1   <= uio_in;
            uio_sync2   <= uio_sync1;
            uio_sync3   <= uio_sync2;
            uio_sync4   <= uio_sync3;
            prev_in_pin <= cur_in_pin;

            if (coder_reset) begin
                nrzi_tx_state  <= nrzi_init;
                nrzi_rx_prev   <= nrzi_init;
                ones_cnt_tx    <= 3'd0;
                ones_cnt_rx    <= 3'd0;
                last_bit_tx    <= 1'b0;
                last_bit_rx    <= 1'b0;
                manch_tx_phase <= 1'b0;
                manch_rx_phase <= 1'b0;
                manch_rx_first <= 1'b0;
                line_err       <= 1'b0;
                arb_driving_rec <= 1'b0;
                arb_lost        <= 1'b0;
            end

            if (cnt_reset) begin
                rep_rem     <= 5'd0;
                osr_bit_cnt <= 3'd0;
                isr_bit_cnt <= 3'd0;
                jmp_page    <= jmp_page_init;
            end

            if (crc_auto_reset) begin
                crc_skip_rem   <= crc_skip_bytes;
                crc_appending  <= 1'b0;
                crc_append_rem <= 2'd0;
                crc_append_idx <= 2'd0;
                if (crc_auto_en)
                    crc_run_en <= (crc_skip_bytes == 5'd0);
                if (whiten_auto_skip && crc_auto_en) begin
                    whiten_tx_lfsr   <= whiten_seed;
                    whiten_tx_active <= (crc_skip_bytes == 5'd0);
                end
            end

            if (whiten_reset) begin
                whiten_tx_lfsr   <= whiten_seed;
                whiten_rx_lfsr   <= whiten_seed;
                whiten_tx_active <= (whiten_auto_skip && crc_auto_en) ? (crc_skip_bytes == 5'd0) : 1'b1;
            end

            if (rx_sync_reset) begin
                rx_sync_sh     <= 32'd0;
                rx_sync_bits   <= 6'd0;
                rx_sync_locked <= 1'b0;
            end

            if (irq_sw_clr) begin
                irq_sw <= 1'b0;
            end

            if (tx_load) begin
                osr         <= tx_data;
                osr_bit_cnt <= 3'd0;
            end

            if (en && !coder_reset && !cnt_reset && !crc_auto_reset && !whiten_reset && !rx_sync_reset) begin
                // Edge/phase resync resets the divider to align sampling with incoming edges
                if (resync_hit) begin
                    div_cnt <= resync_div_reload;
                end else if (div_cnt != 16'd0) begin
                    div_cnt <= div_cnt - 16'd1;
                end else begin
                    div_cnt <= clk_div;

                    // Cycle Delay Counter
                    if (delay_cnt != 3'd0) begin
                        delay_cnt <= delay_cnt - 3'd1;
                    end else if (instr_ready) begin
                        // Generic multi-drop arbitration/contention check (CAN / I2C / 1-Wire)
                        if (arb_check_en && arb_driving_rec && !cur_in_pin)
                            arb_lost <= 1'b1;
                        if (!arb_check_en || (opcode != OP_OUT))
                            arb_driving_rec <= 1'b0;

                        // Side-set: drives uio_out[0] (side_pindirs=0) or uio_oe[0] (side_pindirs=1)
                        if (side_en) begin
                            if (side_pindirs)
                                uio_oe[0]  <= ~side_val;
                            else
                                uio_out[0] <= side_val;
                        end

                        case (opcode)
                            OP_WAIT: begin
                                // operand[6]=1: WAIT SE0 (pol=1) / !SE0 (pol=0); else wait pin_in[idx] == pol
                                if (operand[6]) begin
                                    if (pin_se0 == operand[7]) begin
                                        delay_cnt <= delay;
                                        pc        <= pc + 10'd1;
                                    end
                                end else if (pin_in[operand[2:0]] == operand[7]) begin
                                    delay_cnt <= delay;
                                    pc        <= pc + 10'd1;
                                end
                            end

                            OP_SET: begin
                                delay_cnt <= delay;
                                pc        <= pc + 10'd1;
                                case (operand[7:5])
                                    3'b000: reg_x        <= {3'b000, operand[4:0]};
                                    3'b001: reg_y        <= {3'b000, operand[4:0]};
                                    3'b010: uio_out[4:0] <= operand[4:0];
                                    3'b011: uio_oe[4:0]  <= operand[4:0];
                                    3'b100: jmp_page     <= operand[3:0];
                                    3'b101: begin
                                        // SET CRC, imm5:
                                        //   bit2=0: bit0 -> crc_run_en, bit1 -> 1-cycle crc_eng_init pulse
                                        //   bit2=1: freeze CRC and load crc_out byte bit[1:0] into OSR
                                        if (operand[2]) begin
                                            crc_run_en  <= 1'b0;
                                            osr_bit_cnt <= 3'd0;
                                            case (operand[1:0])
                                                2'd0: osr <= crc_out_in[7:0];
                                                2'd1: osr <= crc_out_in[15:8];
                                                2'd2: osr <= crc_out_in[23:16];
                                                2'd3: osr <= crc_out_in[31:24];
                                            endcase
                                        end else begin
                                            crc_run_en <= operand[0];
                                        end
                                    end
                                    default: ;
                                endcase
                            end

                            OP_OUT: begin
                                // Track recessive output (1) for next-tick arbitration-loss check
                                if (arb_check_en)
                                    arb_driving_rec <= tx_line_bit;

                                // Drive primary output pin (or open-drain OE) + optional complementary pair
                                if (operand[7:5] == 3'b011) begin
                                    uio_oe[out_pin_sel] <= ~tx_line_bit;
                                    if (diff_tx_en)
                                        uio_oe[out_pin_sel ^ 3'd1] <= tx_line_bit;
                                end else begin
                                    uio_out[out_pin_sel] <= tx_line_bit;
                                    if (diff_tx_en)
                                        uio_out[out_pin_sel ^ 3'd1] <= ~tx_line_bit;
                                end

                                if (line_mode == MODE_MANCH && manch_tx_phase == 1'b0) begin
                                    // Hold first half-bit; stay on OP_OUT for second half-bit
                                    manch_tx_phase <= 1'b1;
                                end else if (line_mode != MODE_MANCH && tx_stuff_now) begin
                                    // Inserted stuffed bit (0 for USB/HDLC, ~last_bit_tx for CAN bidir)
                                    nrzi_tx_state <= (line_mode == MODE_NRZI) ? tx_nrzi_next : nrzi_tx_state;
                                    if (stuff_bidir) begin
                                        last_bit_tx <= tx_stuff_val;
                                        ones_cnt_tx <= 3'd1; // Stuffed bit itself starts the next run (CAN spec!)
                                    end else begin
                                        ones_cnt_tx <= 3'd0;
                                    end
                                end else begin
                                    // Payload bit completed
                                    if (line_mode == MODE_MANCH)
                                        manch_tx_phase <= 1'b0;
                                    else if (line_mode == MODE_NRZI)
                                        nrzi_tx_state <= tx_nrzi_next;

                                    if (line_mode != MODE_MANCH) begin
                                        if (stuff_bidir) begin
                                            if (ones_cnt_tx != 3'd0 && tx_whitened == last_bit_tx)
                                                ones_cnt_tx <= ones_cnt_tx + 3'd1;
                                            else
                                                ones_cnt_tx <= 3'd1;
                                            last_bit_tx <= tx_whitened;
                                        end else begin
                                            if (tx_whitened)
                                                ones_cnt_tx <= ones_cnt_tx + 3'd1;
                                            else
                                                ones_cnt_tx <= 3'd0;
                                        end
                                    end

                                    if (whiten_tx_en && whiten_tx_active)
                                        whiten_tx_lfsr <= whiten_tx_next;

                                    // Gapless CRC skip counter update on byte boundaries
                                    if (crc_auto_en && (osr_bit_cnt == 3'd7) && (crc_skip_rem != 5'd0)) begin
                                        crc_skip_rem <= crc_skip_rem - 5'd1;
                                        if (crc_skip_rem == 5'd1) begin
                                            crc_run_en <= 1'b1;
                                            if (whiten_auto_skip) begin
                                                whiten_tx_lfsr   <= whiten_seed;
                                                whiten_tx_active <= 1'b1;
                                            end
                                        end
                                    end

                                    // Auto-append CRC / auto-pull on 8th payload bit, or normal OSR shift
                                    if (!tx_load) begin
                                        if (crc_auto_append_start) begin
                                            osr            <= crc_next_out_in[7:0];
                                            osr_bit_cnt    <= 3'd0;
                                            crc_run_en     <= 1'b0;
                                            crc_appending  <= (crc_append_cnt_m1 != 2'd0);
                                            crc_append_rem <= crc_append_cnt_m1;
                                            crc_append_idx <= 2'd1;
                                        end else if (crc_auto_append_next) begin
                                            osr_bit_cnt    <= 3'd0;
                                            crc_append_rem <= crc_append_rem - 2'd1;
                                            crc_append_idx <= crc_append_idx + 2'd1;
                                            if (crc_append_rem == 2'd1)
                                                crc_appending <= 1'b0;
                                            case (crc_append_idx)
                                                2'd1: osr <= crc_out_in[15:8];
                                                2'd2: osr <= crc_out_in[23:16];
                                                2'd3: osr <= crc_out_in[31:24];
                                                default: osr <= crc_out_in[7:0];
                                            endcase
                                        end else if (auto_pull_fire) begin
                                            osr         <= tx_fifo_rdata;
                                            osr_bit_cnt <= 3'd0;
                                        end else begin
                                            if (shift_lsb)
                                                osr <= {1'b0, osr[7:1]};
                                            else
                                                osr <= {osr[6:0], 1'b0};
                                            osr_bit_cnt <= osr_bit_cnt + 3'd1;
                                        end
                                    end

                                    // Bit-count repeat handling (operand[4:0] == 0 or 1 -> 1 bit)
                                    if (rep_rem != 5'd0) begin
                                        if (rep_rem == 5'd1) begin
                                            rep_rem   <= 5'd0;
                                            delay_cnt <= delay;
                                            pc        <= pc + 10'd1;
                                        end else begin
                                            rep_rem <= rep_rem - 5'd1;
                                        end
                                    end else if (operand[4:0] > 5'd1) begin
                                        rep_rem <= operand[4:0] - 5'd1;
                                    end else begin
                                        delay_cnt <= delay;
                                        pc        <= pc + 10'd1;
                                    end
                                end
                            end

                            OP_IN: begin
                                if (line_mode == MODE_MANCH && manch_rx_phase == 1'b0) begin
                                    manch_rx_first <= cur_in_pin;
                                    manch_rx_phase <= 1'b1;
                                end else if (line_mode != MODE_MANCH && rx_stuff_now) begin
                                    // Strip expected stuffed bit (0 for USB/HDLC, ~last_bit_rx for CAN bidir)
                                    if (line_mode == MODE_NRZI)
                                        nrzi_rx_prev <= cur_in_pin;
                                    if (stuff_bidir) begin
                                        if (rx_line_dec_bit != ~last_bit_rx)
                                            line_err <= 1'b1;
                                        last_bit_rx <= rx_line_dec_bit;
                                        ones_cnt_rx <= 3'd1; // Stuffed bit starts the next run (CAN spec!)
                                    end else begin
                                        ones_cnt_rx <= 3'd0;
                                        if (rx_line_dec_bit != 1'b0)
                                            line_err <= 1'b1;
                                    end
                                end else begin
                                    // Decoded payload bit completed
                                    if (line_mode == MODE_MANCH) begin
                                        manch_rx_phase <= 1'b0;
                                        if (rx_manch_err && !rx_sync_hunting)
                                            line_err <= 1'b1;
                                    end else begin
                                        if (line_mode == MODE_NRZI)
                                            nrzi_rx_prev <= cur_in_pin;
                                        if (rx_sync_hunting) begin
                                            ones_cnt_rx <= 3'd0;
                                        end else if (stuff_bidir) begin
                                            if (ones_cnt_rx != 3'd0 && rx_line_dec_bit == last_bit_rx)
                                                ones_cnt_rx <= ones_cnt_rx + 3'd1;
                                            else
                                                ones_cnt_rx <= 3'd1;
                                            last_bit_rx <= rx_line_dec_bit;
                                        end else if (rx_line_dec_bit) begin
                                            ones_cnt_rx <= ones_cnt_rx + 3'd1;
                                        end else begin
                                            ones_cnt_rx <= 3'd0;
                                        end
                                    end

                                    if (rx_sync_hunting) begin
                                        // Hunt for target sync word / Access Address without advancing PC or shifting ISR
                                        rx_sync_sh <= next_rx_sync_sh;
                                        if (rx_sync_bits != 6'd32)
                                            rx_sync_bits <= rx_sync_bits + 6'd1;
                                        if (rx_sync_match) begin
                                            rx_sync_locked <= 1'b1;
                                            if (rx_sync_seed_stuff) begin
                                                ones_cnt_rx <= (stuff_bidir || rx_line_dec_bit) ? 3'd1 : 3'd0;
                                                last_bit_rx <= rx_line_dec_bit;
                                            end else begin
                                                ones_cnt_rx <= 3'd0;
                                            end
                                            if (rx_sync_auto_arm) begin
                                                isr_bit_cnt    <= 3'd0;
                                                whiten_rx_lfsr <= whiten_seed;
                                                crc_run_en     <= 1'b1;
                                            end
                                        end
                                    end else begin
                                        if (whiten_rx_en)
                                            whiten_rx_lfsr <= whiten_rx_next;

                                        isr <= next_isr;
                                        if (auto_push_fire)
                                            isr_bit_cnt <= 3'd0;
                                        else
                                            isr_bit_cnt <= isr_bit_cnt + 3'd1;

                                        // Bit-count repeat handling (operand[4:0] == 0 or 1 -> 1 bit)
                                        if (rep_rem != 5'd0) begin
                                            if (rep_rem == 5'd1) begin
                                                rep_rem   <= 5'd0;
                                                delay_cnt <= delay;
                                                pc        <= pc + 10'd1;
                                            end else begin
                                                rep_rem <= rep_rem - 5'd1;
                                            end
                                        end else if (operand[4:0] > 5'd1) begin
                                            rep_rem <= operand[4:0] - 5'd1;
                                        end else begin
                                            delay_cnt <= delay;
                                            pc        <= pc + 10'd1;
                                        end
                                    end
                                end
                            end

                            OP_FIFO: begin
                                if (operand[7] == 1'b0) begin
                                    // PUSH: move ISR into RX FIFO (stall if full & BLOCK)
                                    if (!(operand[0] && rx_fifo_full)) begin
                                        isr         <= 8'd0;
                                        isr_bit_cnt <= 3'd0;
                                        delay_cnt   <= delay;
                                        pc          <= pc + 10'd1;
                                    end
                                end else begin
                                    // PULL: move TX FIFO head into OSR (wait if SRAM head word is prefetching)
                                    if (!tx_fifo_empty && !tx_fifo_ready) begin
                                        // Hold PC for 1 cycle while sram_fifo_2k fetches head word
                                    end else if (!(operand[0] && tx_fifo_empty)) begin
                                        if (tx_avail) begin
                                            if (!tx_load) begin
                                                osr         <= tx_fifo_rdata;
                                                osr_bit_cnt <= 3'd0;
                                            end
                                        end else if (!tx_load) begin
                                            osr         <= 8'd0;
                                            osr_bit_cnt <= 3'd0;
                                        end
                                        delay_cnt <= delay;
                                        pc        <= pc + 10'd1;
                                    end
                                end
                            end

                            OP_JMP: begin
                                delay_cnt <= delay;
                                pc        <= pc + 10'd1; // Default fall-through
                                case (operand[7:6])
                                    2'b00: pc <= {jmp_page, operand[5:0]}; // Always
                                    2'b01: begin                           // X-- != 0
                                        if (reg_x != 8'd0) begin
                                            reg_x <= reg_x - 8'd1;
                                            pc    <= {jmp_page, operand[5:0]};
                                        end
                                    end
                                    2'b10: begin                           // !PIN
                                        if (pin_in[jmp_pin_sel] == 1'b0)
                                            pc <= {jmp_page, operand[5:0]};
                                    end
                                    2'b11: begin                           // PIN
                                        if (pin_in[jmp_pin_sel] == 1'b1)
                                            pc <= {jmp_page, operand[5:0]};
                                    end
                                endcase
                            end

                            OP_JMPY: begin
                                delay_cnt <= delay;
                                pc        <= pc + 10'd1;
                                case (operand[7:6])
                                    2'b00: begin                           // Y-- != 0
                                        if (reg_y != 8'd0) begin
                                            reg_y <= reg_y - 8'd1;
                                            pc    <= {jmp_page, operand[5:0]};
                                        end
                                    end
                                    2'b01: begin                           // !SE0
                                        if (!pin_se0)
                                            pc <= {jmp_page, operand[5:0]};
                                    end
                                    2'b10: begin                           // SE0
                                        if (pin_se0)
                                            pc <= {jmp_page, operand[5:0]};
                                    end
                                    default: ;
                                endcase
                            end

                            OP_IRQ: begin
                                delay_cnt <= delay;
                                pc        <= pc + 10'd1;
                                if (operand != 8'd0) begin
                                    if (operand[7])
                                        irq_sw <= 1'b0;
                                    else
                                        irq_sw <= 1'b1;
                                end
                            end

                            default: begin
                                delay_cnt <= delay;
                                pc        <= pc + 10'd1;
                            end
                        endcase
                    end
                end
            end
        end
    end

    // Read-only debug telemetry taps
    assign dbg_reg_x    = reg_x;
    assign dbg_reg_y    = reg_y;
    assign dbg_osr      = osr;
    assign dbg_jmp_page = jmp_page;
    assign dbg_se0      = pin_se0;
    assign tx_byte_done = is_out_payload_bit && (osr_bit_cnt == 3'd7);
    assign rx_byte_done = is_in_payload_bit && !rx_sync_hunting && (isr_bit_cnt == 3'd7);

    // Reserved/unused bits kept for readability
    wire _unused = &{crc_next_out_in[31:8], 1'b0};

endmodule
