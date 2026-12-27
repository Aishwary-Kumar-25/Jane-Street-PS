`default_nettype none

// General-purpose serial CRC / LFSR engine (1..32 bit, MSB-first or LSB-first reflected).
// Examples:
//   USB CRC-5      : width_m1=4,  lsb_first=1, init_ones=1, xorout=1, poly=32'h0000_0014
//   USB CRC-16     : width_m1=15, lsb_first=1, init_ones=1, xorout=1, poly=32'h0000_A001
//   Ethernet CRC-32: width_m1=31, lsb_first=1, init_ones=1, xorout=1, poly=32'hEDB8_8320
//   SMBus CRC-8    : width_m1=7,  lsb_first=0, init_ones=0, xorout=0, poly=32'h0000_0007
//   CAN CRC-15     : width_m1=14, lsb_first=0, init_ones=0, xorout=0, poly=32'h0000_4599
//   BLE CRC-24     : width_m1=23, lsb_first=1, use_seed=1, seed=32'h00AA_AAAA, xorout=0, poly=32'h00DA_6000
module crc_engine (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        en,
    input  wire        init_strobe,
    input  wire        init_ones,
    input  wire        use_seed,
    input  wire [31:0] seed,
    input  wire        lsb_first,
    input  wire        xorout,
    input  wire [4:0]  width_m1,
    input  wire [31:0] poly,

    input  wire        bit_en,
    input  wire        bit_in,

    output wire [31:0] crc_out,
    output wire [31:0] crc_next_out // Combinational post-step CRC (for gapless auto-append)
);

    reg [31:0] crc_reg;

    wire [31:0] width_mask = (width_m1 == 5'd31)
        ? 32'hFFFF_FFFF
        : ((32'd1 << (width_m1 + 5'd1)) - 32'd1);

    wire [31:0] init_val = (use_seed ? seed : (init_ones ? 32'hFFFF_FFFF : 32'h0000_0000)) & width_mask;

    // Reflected (LSB-first) step: shifts right, taps bit 0
    wire        fb_lsb   = crc_reg[0] ^ bit_in;
    wire [31:0] next_lsb = ({1'b0, crc_reg[31:1]} ^ (fb_lsb ? poly : 32'd0)) & width_mask;

    // Normal (MSB-first) step: shifts left, taps bit width_m1
    wire        fb_msb   = crc_reg[width_m1] ^ bit_in;
    wire [31:0] next_msb = ({crc_reg[30:0], 1'b0} ^ (fb_msb ? poly : 32'd0)) & width_mask;

    wire [31:0] next_crc = lsb_first ? next_lsb : next_msb;

    assign crc_out      = (xorout ? ~crc_reg  : crc_reg)  & width_mask;
    assign crc_next_out = (xorout ? ~next_crc : next_crc) & width_mask;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            crc_reg <= 32'd0;
        end else if (init_strobe) begin
            crc_reg <= init_val;
        end else if (en && bit_en) begin
            crc_reg <= next_crc;
        end
    end

endmodule
