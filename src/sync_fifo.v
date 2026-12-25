`default_nettype none

// Synchronous power-of-2 FWFT FIFO (requires DEPTH == (1 << ADDR_W)).
module sync_fifo #(
    parameter integer DATA_W = 8,
    parameter integer DEPTH  = 16,
    parameter integer ADDR_W = 4
) (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              clear,

    input  wire              wr_en,
    input  wire [DATA_W-1:0] wr_data,

    input  wire              rd_en,
    output wire [DATA_W-1:0] rd_data,

    output wire              full,
    output wire              empty,
    output reg  [ADDR_W:0]   count,
    output reg               overflow
);

    reg [DATA_W-1:0] mem [0:DEPTH-1];
    reg [ADDR_W-1:0] wr_ptr;
    reg [ADDR_W-1:0] rd_ptr;

    // Pure Verilog-2001 (valid for power-of-2 DEPTH == 1 << ADDR_W)
    assign full    = count[ADDR_W];
    assign empty   = (count == {(ADDR_W+1){1'b0}});
    assign rd_data = mem[rd_ptr]; // First-word-fall-through (FWFT)

    wire do_wr = wr_en && !full;
    wire do_rd = rd_en && !empty;

    // Keep memory write in a pure synchronous block (clean for Yosys/Verilator lint)
    always @(posedge clk) begin
        if (!clear && do_wr) begin
            mem[wr_ptr] <= wr_data;
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr   <= {ADDR_W{1'b0}};
            rd_ptr   <= {ADDR_W{1'b0}};
            count    <= {(ADDR_W+1){1'b0}};
            overflow <= 1'b0;
        end else if (clear) begin
            wr_ptr   <= {ADDR_W{1'b0}};
            rd_ptr   <= {ADDR_W{1'b0}};
            count    <= {(ADDR_W+1){1'b0}};
            overflow <= 1'b0;
        end else begin
            if (wr_en && full) begin
                overflow <= 1'b1;
            end

            if (do_wr) begin
                wr_ptr <= wr_ptr + {{(ADDR_W-1){1'b0}}, 1'b1};
            end

            if (do_rd) begin
                rd_ptr <= rd_ptr + {{(ADDR_W-1){1'b0}}, 1'b1};
            end

            case ({do_wr, do_rd})
                2'b10:   count <= count + {{ADDR_W{1'b0}}, 1'b1};
                2'b01:   count <= count - {{ADDR_W{1'b0}}, 1'b1};
                default: count <= count;
            endcase
        end
    end

endmodule
