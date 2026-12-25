`default_nettype none

module host_spi_loader (
    input  wire        clk,
    input  wire        rst_n,

    // Host SPI pins (from RP2350)
    input  wire        spi_cs_n,
    input  wire        spi_sclk,
    input  wire        spi_mosi,
    output wire        spi_miso,

    // Engine control & configuration outputs
    output reg         en,
    output reg  [15:0] clk_div,
    output reg         shift_lsb,
    output reg         side_pindirs,
    output reg  [2:0]  out_pin_sel,
    output reg  [2:0]  in_pin_sel,
    output reg  [2:0]  jmp_pin_sel,

    // Instruction memory write port
    output reg         imem_we,
    output reg  [5:0]  imem_addr,
    output reg  [15:0] imem_wdata,

    // TX/RX data interface
    output reg         tx_load,
    output reg  [7:0]  tx_data,
    input  wire [7:0]  rx_data
);

    // 2-FF synchronizers for external SPI signals (ASIC-safe CDC)
    reg [2:0] cs_sync;
    reg [2:0] sclk_sync;
    reg [1:0] mosi_sync;

    wire cs_active  = ~cs_sync[1];
    wire cs_falling = cs_sync[2] & ~cs_sync[1];
    wire sclk_rise  = ~sclk_sync[2] & sclk_sync[1];
    wire sclk_fall  = sclk_sync[2] & ~sclk_sync[1];
    wire mosi_bit   = mosi_sync[1];

    reg [23:0] rx_shift;
    reg [7:0]  tx_shift;
    reg [4:0]  bit_cnt;

    assign spi_miso = tx_shift[7];
    wire [7:0]  frame_cmd  = rx_shift[22:15];
    wire [15:0] frame_data = {rx_shift[14:0], mosi_bit};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cs_sync      <= 3'b111;
            sclk_sync    <= 3'b000;
            mosi_sync    <= 2'b00;
            rx_shift     <= 24'd0;
            tx_shift     <= 8'd0;
            bit_cnt      <= 5'd0;
            en           <= 1'b0;
            clk_div      <= 16'd0;
            shift_lsb    <= 1'b0;
            side_pindirs <= 1'b0;
            out_pin_sel  <= 3'd1;
            in_pin_sel   <= 3'd3;
            jmp_pin_sel  <= 3'd3;
            imem_we      <= 1'b0;
            imem_addr    <= 6'd0;
            imem_wdata   <= 16'd0;
            tx_load      <= 1'b0;
            tx_data      <= 8'd0;
        end else begin
            // Default single-cycle strobes low
            imem_we <= 1'b0;
            tx_load <= 1'b0;

            // Synchronize SPI inputs
            cs_sync   <= {cs_sync[1:0], spi_cs_n};
            sclk_sync <= {sclk_sync[1:0], spi_sclk};
            mosi_sync <= {mosi_sync[0], spi_mosi};

            if (cs_falling) begin
                bit_cnt  <= 5'd0;
                tx_shift <= rx_data;
            end else if (cs_active) begin
                if (sclk_rise) begin
                    rx_shift <= {rx_shift[22:0], mosi_bit};
                    if (bit_cnt == 5'd23) begin
                        bit_cnt <= 5'd0;
                        // Execute 24-bit command: {frame_cmd[7:0], frame_data[15:0]}
                        // Unmapped commands (e.g. 0xFF) are NOPs and safely clock out rx_data on MISO.
                        if (frame_cmd[7:6] == 2'b00) begin
                            // 0x00..0x3F: Write IMEM
                            imem_we    <= 1'b1;
                            imem_addr  <= frame_cmd[5:0];
                            imem_wdata <= frame_data;
                        end else if (frame_cmd == 8'h80) begin
                            // 0x80: CTRL register
                            en           <= frame_data[0];
                            shift_lsb    <= frame_data[1];
                            side_pindirs <= frame_data[2];
                            out_pin_sel  <= frame_data[5:3];
                            in_pin_sel   <= frame_data[8:6];
                            jmp_pin_sel  <= frame_data[11:9];
                        end else if (frame_cmd == 8'h81) begin
                            // 0x81: CLK_DIV register
                            clk_div <= frame_data;
                        end else if (frame_cmd == 8'h82) begin
                            // 0x82: Load TX_DATA
                            tx_load <= 1'b1;
                            tx_data <= frame_data[7:0];
                        end
                    end else begin
                        bit_cnt <= bit_cnt + 5'd1;
                    end
                end

                if (sclk_fall) begin
                    tx_shift <= {tx_shift[6:0], 1'b0};
                end
            end
        end
    end

endmodule
