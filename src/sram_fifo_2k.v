`default_nettype none

// 2048 x 8-bit (2 KB) FWFT synchronous FIFO backed by an external single-port
// RM_IHPSG13_1P_512x32_c2_bm_bist SRAM macro (active-high byte mask A_BM).
// Uses a 32-bit head word cache + 32-bit next-word prefetch buffer so:
//   - Byte writes always succeed in 1 cycle (strict priority over prefetch).
//   - Consecutive reads run at 1 byte/clock with write-through coherency.
//   - rd_ready indicates when rd_data holds the valid head byte.
module sram_fifo_2k (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clear,

    input  wire        wr_en,
    input  wire [7:0]  wr_data,

    input  wire        rd_en,
    output reg  [7:0]  rd_data,
    output wire        rd_ready,

    output wire        full,
    output wire        empty,
    output reg  [11:0] count,
    output reg         overflow,

    // External RM_IHPSG13_1P_512x32_c2_bm_bist port
    output wire        sram_men,
    output wire        sram_wen,
    output wire        sram_ren,
    output wire [8:0]  sram_addr,
    output wire [31:0] sram_din,
    output wire [31:0] sram_bm,
    input  wire [31:0] sram_dout
);

    reg [10:0] wr_ptr;
    reg [10:0] rd_ptr;

    reg        head_valid;
    reg [8:0]  head_waddr;
    reg [31:0] head_word;

    reg        pref_valid;
    reg [8:0]  pref_waddr;
    reg [31:0] pref_word;

    reg        sram_rd_valid;
    reg [8:0]  sram_rd_waddr;

    assign full  = count[11];
    assign empty = (count == 12'd0);

    wire do_wr = wr_en && !full;
    wire do_rd = rd_en && !empty;

    wire [8:0]  wr_waddr       = wr_ptr[10:2];
    wire [8:0]  rd_waddr       = rd_ptr[10:2];
    wire [8:0]  next_waddr     = rd_waddr + 9'd1;
    wire        do_rd_wrap     = do_rd && (rd_ptr[1:0] == 2'd3);
    wire [8:0]  new_rd_waddr   = do_rd_wrap ? next_waddr : rd_waddr;
    wire [8:0]  new_next_waddr = new_rd_waddr + 9'd1;

    wire head_hit       = head_valid && (head_waddr == rd_waddr);
    wire pref_hit_wrap  = pref_valid && (pref_waddr == new_rd_waddr);
    wire sram_rsp_fresh = sram_rd_valid && !(do_wr && (wr_waddr == sram_rd_waddr));

    assign rd_ready = !empty && head_hit;

    always @(*) begin
        case (rd_ptr[1:0])
            2'd0:    rd_data = head_word[7:0];
            2'd1:    rd_data = head_word[15:8];
            2'd2:    rd_data = head_word[23:16];
            default: rd_data = head_word[31:24];
        endcase
    end

    // Strict SRAM port priority: 1) write, 2) head-word fill, 3) next-word prefetch
    wire need_head = !empty && !head_hit && !(sram_rd_valid && (sram_rd_waddr == rd_waddr));
    wire need_pref = (count > 12'd4) && head_hit &&
                     !(pref_valid && (pref_waddr == next_waddr)) &&
                     !(sram_rd_valid && (sram_rd_waddr == next_waddr));

    assign sram_wen  = do_wr;
    assign sram_ren  = !do_wr && (need_head || need_pref);
    assign sram_men  = sram_wen | sram_ren;
    assign sram_addr = do_wr ? wr_waddr : (need_head ? rd_waddr : next_waddr);
    assign sram_din  = {4{wr_data}};
    assign sram_bm   = (wr_ptr[1:0] == 2'd0) ? 32'h0000_00FF :
                       (wr_ptr[1:0] == 2'd1) ? 32'h0000_FF00 :
                       (wr_ptr[1:0] == 2'd2) ? 32'h00FF_0000 :
                                               32'hFF00_0000;

    wire promote_pref = do_rd_wrap && pref_hit_wrap;
    wire promote_sram = do_rd_wrap && !pref_hit_wrap && sram_rsp_fresh && (sram_rd_waddr == new_rd_waddr);
    wire head_alive_after_rd = do_rd_wrap ? (promote_pref || promote_sram) : head_hit;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr        <= 11'd0;
            rd_ptr        <= 11'd0;
            count         <= 12'd0;
            overflow      <= 1'b0;
            head_valid    <= 1'b0;
            head_waddr    <= 9'd0;
            head_word     <= 32'd0;
            pref_valid    <= 1'b0;
            pref_waddr    <= 9'd0;
            pref_word     <= 32'd0;
            sram_rd_valid <= 1'b0;
            sram_rd_waddr <= 9'd0;
        end else if (clear) begin
            wr_ptr        <= 11'd0;
            rd_ptr        <= 11'd0;
            count         <= 12'd0;
            overflow      <= 1'b0;
            head_valid    <= 1'b0;
            head_waddr    <= 9'd0;
            head_word     <= 32'd0;
            pref_valid    <= 1'b0;
            pref_waddr    <= 9'd0;
            pref_word     <= 32'd0;
            sram_rd_valid <= 1'b0;
            sram_rd_waddr <= 9'd0;
        end else begin
            if (wr_en && full) begin
                overflow <= 1'b1;
            end

            if (do_wr) begin
                wr_ptr <= wr_ptr + 11'd1;
            end

            if (do_rd) begin
                rd_ptr <= rd_ptr + 11'd1;
            end

            case ({do_wr, do_rd})
                2'b10:   count <= count + 12'd1;
                2'b01:   count <= count - 12'd1;
                default: count <= count;
            endcase

            // Track newly launched SRAM read for next cycle
            sram_rd_valid <= sram_ren;
            sram_rd_waddr <= need_head ? rd_waddr : next_waddr;

            // Default: handle FIFO becoming empty
            if ((count == 12'd1) && do_rd && !do_wr) begin
                head_valid <= 1'b0;
                pref_valid <= 1'b0;
            end else begin
                // 1) Word-boundary promotion or completed SRAM read capture
                if (do_rd_wrap) begin
                    if (promote_pref) begin
                        head_word  <= pref_word;
                        head_waddr <= pref_waddr;
                        head_valid <= 1'b1;
                        pref_valid <= 1'b0;
                    end else if (promote_sram) begin
                        head_word  <= sram_dout;
                        head_waddr <= sram_rd_waddr;
                        head_valid <= 1'b1;
                    end else begin
                        head_valid <= 1'b0;
                    end

                    // Discard stale prefetch if it pointed to old next_waddr (now rd_waddr)
                    if (pref_valid && (pref_waddr != new_next_waddr)) begin
                        pref_valid <= 1'b0;
                    end
                    if (sram_rsp_fresh && (sram_rd_waddr == new_next_waddr)) begin
                        pref_word  <= sram_dout;
                        pref_waddr <= sram_rd_waddr;
                        pref_valid <= 1'b1;
                    end
                end else if (sram_rsp_fresh) begin
                    if (!empty && !head_hit && (sram_rd_waddr == rd_waddr)) begin
                        head_word  <= sram_dout;
                        head_waddr <= sram_rd_waddr;
                        head_valid <= 1'b1;
                    end else if (sram_rd_waddr == new_next_waddr) begin
                        pref_word  <= sram_dout;
                        pref_waddr <= sram_rd_waddr;
                        pref_valid <= 1'b1;
                    end
                end

                // 2) Write-through coherency for active head & prefetch cache words
                if (do_wr) begin
                    if (empty || ((count == 12'd1) && do_rd && do_rd_wrap)) begin
                        head_valid <= 1'b1;
                        head_waddr <= wr_waddr;
                        case (wr_ptr[1:0])
                            2'd0:    head_word[7:0]   <= wr_data;
                            2'd1:    head_word[15:8]  <= wr_data;
                            2'd2:    head_word[23:16] <= wr_data;
                            default: head_word[31:24] <= wr_data;
                        endcase
                    end else if (head_alive_after_rd && (wr_waddr == new_rd_waddr)) begin
                        case (wr_ptr[1:0])
                            2'd0:    head_word[7:0]   <= wr_data;
                            2'd1:    head_word[15:8]  <= wr_data;
                            2'd2:    head_word[23:16] <= wr_data;
                            default: head_word[31:24] <= wr_data;
                        endcase
                    end else if (pref_valid && !promote_pref && (wr_waddr == pref_waddr)) begin
                        case (wr_ptr[1:0])
                            2'd0:    pref_word[7:0]   <= wr_data;
                            2'd1:    pref_word[15:8]  <= wr_data;
                            2'd2:    pref_word[23:16] <= wr_data;
                            default: pref_word[31:24] <= wr_data;
                        endcase
                    end
                end
            end
        end
    end

endmodule
