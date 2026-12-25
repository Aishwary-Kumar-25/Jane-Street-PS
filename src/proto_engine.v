`default_nettype none
`timescale 1ns / 1ps

module proto_engine (
    input  wire        clk,
    input  wire        rst_n,        // Active-low reset (ASIC standard)
    input  wire        en,           // 1 = run engine, 0 = paused

    // Configuration registers (driven by host_spi_loader)
    input  wire [15:0] clk_div,      // 0 = full speed; N = 1 tick every (N+1) clocks
    input  wire        shift_lsb,    // 0 = MSB-first (SPI/I2C), 1 = LSB-first (UART)
    input  wire        side_pindirs, // 0 = side-set drives uio_out[0] (SPI), 1 = drives uio_oe[0] (I2C)
    input  wire [2:0]  out_pin_sel,  // Which uio pin OUT drives (e.g., 1 = MOSI/TX/SDA)
    input  wire [2:0]  in_pin_sel,   // Which uio pin IN samples (e.g., 3 = MISO/RX)
    input  wire [2:0]  jmp_pin_sel,  // Which uio pin JMP PIN/!PIN checks

    // Instruction memory write port
    input  wire        imem_we,
    input  wire [5:0]  imem_addr,
    input  wire [15:0] imem_wdata,

    // TX/RX data interface
    input  wire        tx_load,
    input  wire [7:0]  tx_data,
    output wire [7:0]  rx_data,

    // Tiny Tapeout bidirectional protocol bus
    input  wire [7:0]  uio_in,
    output reg  [7:0]  uio_out,
    output reg  [7:0]  uio_oe
);

    // --------------------------------------------------------
    // Opcodes (FIFO=3'b100 and MOV=3'b110 are reserved/unimplemented)
    // --------------------------------------------------------
    localparam [2:0] OP_JMP  = 3'b000;
    localparam [2:0] OP_WAIT = 3'b001;
    localparam [2:0] OP_IN   = 3'b010;
    localparam [2:0] OP_OUT  = 3'b011;
    localparam [2:0] OP_SET  = 3'b101;
    localparam [2:0] OP_IRQ  = 3'b111; // Currently behaves as NOP (HOST_IRQ not wired)

    // --------------------------------------------------------
    // Internal Registers & Memory
    // --------------------------------------------------------
    reg [15:0] imem [0:63];
    reg [5:0]  pc;
    reg [15:0] div_cnt;
    reg [2:0]  delay_cnt;
    reg [7:0]  reg_x;
    reg [7:0]  reg_y;
    reg [7:0]  osr;
    reg [7:0]  isr;

    assign rx_data = isr;

    // Decode current instruction
    wire [15:0] instr    = imem[pc];
    wire [2:0]  opcode   = instr[15:13];
    wire [2:0]  delay    = instr[12:10];
    wire        side_en  = instr[9];
    wire        side_val = instr[8];
    wire [7:0]  operand  = instr[7:0];

    // Next output bit based on shift direction
    wire out_bit = shift_lsb ? osr[0] : osr[7];

    // --------------------------------------------------------
    // Instruction Memory Write (not reset for ASIC area; host must load program before en=1)
    // --------------------------------------------------------
    always @(posedge clk) begin
        if (imem_we) begin
            imem[imem_addr] <= imem_wdata;
        end
    end

    // --------------------------------------------------------
    // Core Execution Engine
    // --------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pc        <= 6'd0;
            div_cnt   <= 16'd0;
            delay_cnt <= 3'd0;
            reg_x     <= 8'd0;
            reg_y     <= 8'd0;
            osr       <= 8'd0;
            isr       <= 8'd0;
            uio_out   <= 8'd0;
            uio_oe    <= 8'd0;
        end else begin
            if (tx_load) begin
                osr <= tx_data;
            end

            if (en) begin
                // 16-bit Clock Divider
                if (div_cnt != 16'd0) begin
                    div_cnt <= div_cnt - 16'd1;
                end else begin
                    div_cnt <= clk_div;

                    // Cycle Delay Counter
                    if (delay_cnt != 3'd0) begin
                        delay_cnt <= delay_cnt - 3'd1;
                    end else begin
                        // Side-set: drives uio_out[0] (side_pindirs=0) or uio_oe[0] (side_pindirs=1)
                        if (side_en) begin
                            if (side_pindirs)
                                uio_oe[0]  <= ~side_val; // side 0 -> drive SCL low (oe=1); side 1 -> release SCL high (oe=0)
                            else
                                uio_out[0] <= side_val;
                        end


                        case (opcode)
                            OP_WAIT: begin
                                // Stall PC until uio_in[idx] == polarity
                                if (uio_in[operand[2:0]] == operand[7]) begin
                                    delay_cnt <= delay;
                                    pc        <= pc + 6'd1;
                                end
                            end

                            OP_SET: begin
                                delay_cnt <= delay;
                                pc        <= pc + 6'd1;
                                case (operand[7:5])
                                    3'b000: reg_x        <= {3'b000, operand[4:0]};
                                    3'b001: reg_y        <= {3'b000, operand[4:0]};
                                    3'b010: uio_out[4:0] <= operand[4:0];
                                    3'b011: uio_oe[4:0]  <= operand[4:0];
                                    default: ;
                                endcase
                            end

                            OP_OUT: begin
                                delay_cnt <= delay;
                                pc        <= pc + 6'd1;
                                // operand[7:5] == 3'b011 drives uio_oe (I2C open-drain); else uio_out
                                if (operand[7:5] == 3'b011)
                                    uio_oe[out_pin_sel] <= ~out_bit; // 0 -> drive low (oe=1), 1 -> release (oe=0)
                                else
                                    uio_out[out_pin_sel] <= out_bit;

                                // Prioritize host tx_load if asserted on the same cycle
                                if (!tx_load) begin
                                    if (shift_lsb)
                                        osr <= {1'b0, osr[7:1]};
                                    else
                                        osr <= {osr[6:0], 1'b0};
                                end
                            end

                            OP_IN: begin
                                delay_cnt <= delay;
                                pc        <= pc + 6'd1;
                                if (shift_lsb)
                                    isr <= {uio_in[in_pin_sel], isr[7:1]};
                                else
                                    isr <= {isr[6:0], uio_in[in_pin_sel]};
                            end

                            OP_JMP: begin
                                delay_cnt <= delay;
                                pc        <= pc + 6'd1; // Default fall-through
                                case (operand[7:6])
                                    2'b00: pc <= operand[5:0]; // Always
                                    2'b01: begin               // X-- != 0
                                        if (reg_x != 8'd0) begin
                                            reg_x <= reg_x - 8'd1;
                                            pc    <= operand[5:0];
                                        end
                                    end
                                    2'b10: begin               // !PIN
                                        if (uio_in[jmp_pin_sel] == 1'b0)
                                            pc <= operand[5:0];
                                    end
                                    2'b11: begin               // PIN
                                        if (uio_in[jmp_pin_sel] == 1'b1)
                                            pc <= operand[5:0];
                                    end
                                endcase
                            end

                            OP_IRQ: begin
                                delay_cnt <= delay;
                                pc        <= pc + 6'd1;
                            end

                            default: begin
                                delay_cnt <= delay;
                                pc        <= pc + 6'd1;
                            end
                        endcase
                    end
                end
            end
        end
    end

endmodule
