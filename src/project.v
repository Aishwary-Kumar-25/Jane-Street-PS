`default_nettype none

module tt_um_electronics_club_iitk (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (1=output, 0=input)
    input  wire       ena,      // Always 1 when the design is powered
    input  wire       clk,      // 50 MHz clock
    input  wire       rst_n     // Active-low reset
);

    wire        en;
    wire [15:0] clk_div;
    wire        shift_lsb;
    wire        side_pindirs;
    wire [2:0]  out_pin_sel;
    wire [2:0]  in_pin_sel;
    wire [2:0]  jmp_pin_sel;

    wire        imem_we;
    wire [5:0]  imem_addr;
    wire [15:0] imem_wdata;

    wire        tx_load;
    wire [7:0]  tx_data;
    wire [7:0]  rx_data;

    wire        host_miso;

    host_spi_loader u_loader (
        .clk          (clk),
        .rst_n        (rst_n),
        .spi_cs_n     (ui_in[0]),
        .spi_sclk     (ui_in[1]),
        .spi_mosi     (ui_in[2]),
        .spi_miso     (host_miso),
        .en           (en),
        .clk_div      (clk_div),
        .shift_lsb    (shift_lsb),
        .side_pindirs (side_pindirs),
        .out_pin_sel  (out_pin_sel),
        .in_pin_sel   (in_pin_sel),
        .jmp_pin_sel  (jmp_pin_sel),
        .imem_we      (imem_we),
        .imem_addr    (imem_addr),
        .imem_wdata   (imem_wdata),
        .tx_load      (tx_load),
        .tx_data      (tx_data),
        .rx_data      (rx_data)
    );

    proto_engine u_engine (
        .clk          (clk),
        .rst_n        (rst_n),
        .en           (en),
        .clk_div      (clk_div),
        .shift_lsb    (shift_lsb),
        .side_pindirs (side_pindirs),
        .out_pin_sel  (out_pin_sel),
        .in_pin_sel   (in_pin_sel),
        .jmp_pin_sel  (jmp_pin_sel),
        .imem_we      (imem_we),
        .imem_addr    (imem_addr),
        .imem_wdata   (imem_wdata),
        .tx_load      (tx_load),
        .tx_data      (tx_data),
        .rx_data      (rx_data),
        .uio_in       (uio_in),
        .uio_out      (uio_out),
        .uio_oe       (uio_oe)
    );

    // Output assignments
    assign uo_out[0]   = host_miso;
    assign uo_out[1]   = 1'b0;      // HOST_IRQ (reserved for FIFO/IRQ upgrade)
    assign uo_out[7:2] = 6'b000000;

    // Prevent unused-signal lint warnings in Tiny Tapeout precheck
    wire _unused = &{ena, ui_in[7:3], 1'b0};

endmodule
