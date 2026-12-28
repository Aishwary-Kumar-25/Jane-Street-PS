`default_nettype none

// Compact secondary protocol engine sharing proto_engine's 1024x16 instruction memory.
// Intended for concurrent tasks (e.g., 10BASE-T NLP keepalives, second UART/SPI channel).
module aux_engine (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        en,
    input  wire        eng_reset,
    input  wire [9:0]  start_pc,
    input  wire [15:0] clk_div,
    input  wire        shift_lsb,
    input  wire [2:0]  out_pin_sel,
    input  wire [2:0]  in_pin_sel,
    input  wire [2:0]  jmp_pin_sel,
    input  wire [2:0]  side_pin_sel,
    input  wire        tx_load,
    input  wire [7:0]  tx_data,

    // Shared instruction memory read port (from external IHP SRAM macro)
    output reg  [9:0]  pc,
    input  wire [15:0] instr,
    input  wire        instr_ready,

    // Protocol I/O (synchronized 2-FF input from proto_engine or top)
    input  wire [7:0]  pin_in,
    output reg  [7:0]  uio_out,
    output reg  [7:0]  uio_oe,
    output wire [7:0]  rx_data
);

    localparam [2:0] OP_JMP  = 3'b000;
    localparam [2:0] OP_WAIT = 3'b001;
    localparam [2:0] OP_IN   = 3'b010;
    localparam [2:0] OP_OUT  = 3'b011;
    localparam [2:0] OP_SET  = 3'b101;
    localparam [2:0] OP_JMPY = 3'b110;

    reg [15:0] div_cnt;
    reg [2:0]  delay_cnt;
    reg [4:0]  rep_rem;
    reg [3:0]  jmp_page;
    reg [7:0]  reg_x;
    reg [7:0]  reg_y;
    reg [7:0]  osr;
    reg [7:0]  isr;

    assign rx_data = isr;

    wire [2:0] opcode   = instr[15:13];
    wire [2:0] delay    = instr[12:10];
    wire       side_en  = instr[9];
    wire       side_val = instr[8];
    wire [7:0] operand  = instr[7:0];
    wire       out_bit  = shift_lsb ? osr[0] : osr[7];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pc        <= 10'd0;
            div_cnt   <= 16'd0;
            delay_cnt <= 3'd0;
            rep_rem   <= 5'd0;
            jmp_page  <= 4'd0;
            reg_x     <= 8'd0;
            reg_y     <= 8'd0;
            osr       <= 8'd0;
            isr       <= 8'd0;
            uio_out   <= 8'd0;
            uio_oe    <= 8'd0;
        end else if (eng_reset) begin
            pc        <= start_pc;
            div_cnt   <= 16'd0;
            delay_cnt <= 3'd0;
            rep_rem   <= 5'd0;
            jmp_page  <= start_pc[9:6];
            reg_x     <= 8'd0;
            reg_y     <= 8'd0;
            osr       <= tx_load ? tx_data : 8'd0;
            isr       <= 8'd0;
            uio_out   <= 8'd0;
            uio_oe    <= 8'd0;
        end else begin
            if (tx_load) begin
                osr <= tx_data;
            end

            if (en) begin
                if (div_cnt != 16'd0) begin
                    div_cnt <= div_cnt - 16'd1;
                end else begin
                    div_cnt <= clk_div;

                    if (delay_cnt != 3'd0) begin
                        delay_cnt <= delay_cnt - 3'd1;
                    end else if (instr_ready) begin
                        if (side_en) begin
                            uio_out[side_pin_sel] <= side_val;
                        end

                        case (opcode)
                            OP_WAIT: begin
                                if (pin_in[operand[2:0]] == operand[7]) begin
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
                                    default: ;
                                endcase
                            end

                            OP_OUT: begin
                                if (operand[7:5] == 3'b011)
                                    uio_oe[out_pin_sel] <= ~out_bit;
                                else
                                    uio_out[out_pin_sel] <= out_bit;

                                if (!tx_load) begin
                                    if (shift_lsb)
                                        osr <= {1'b0, osr[7:1]};
                                    else
                                        osr <= {osr[6:0], 1'b0};
                                end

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

                            OP_IN: begin
                                if (shift_lsb)
                                    isr <= {pin_in[in_pin_sel], isr[7:1]};
                                else
                                    isr <= {isr[6:0], pin_in[in_pin_sel]};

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

                            OP_JMP: begin
                                delay_cnt <= delay;
                                pc        <= pc + 10'd1;
                                case (operand[7:6])
                                    2'b00: pc <= {jmp_page, operand[5:0]};
                                    2'b01: begin
                                        if (reg_x != 8'd0) begin
                                            reg_x <= reg_x - 8'd1;
                                            pc    <= {jmp_page, operand[5:0]};
                                        end
                                    end
                                    2'b10: begin
                                        if (pin_in[jmp_pin_sel] == 1'b0)
                                            pc <= {jmp_page, operand[5:0]};
                                    end
                                    2'b11: begin
                                        if (pin_in[jmp_pin_sel] == 1'b1)
                                            pc <= {jmp_page, operand[5:0]};
                                    end
                                endcase
                            end

                            OP_JMPY: begin
                                delay_cnt <= delay;
                                pc        <= pc + 10'd1;
                                if (operand[7:6] == 2'b00 && reg_y != 8'd0) begin
                                    reg_y <= reg_y - 8'd1;
                                    pc    <= {jmp_page, operand[5:0]};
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

endmodule
