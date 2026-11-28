module i2c_driver
#(
    parameter int CLK_REF  = 100_000_000, // Hertz
    parameter int SCL_REF  =     100_000, // Hertz
    parameter bit [2:0] A2_A1_A0 = 3'b000 // {A2,A1,A0} Parameters
)
(
    input  logic       clock,
    input  logic       reset,
    input  logic [7:0] data_p,    // New Data (8 Bits)
    input  logic       enable,    // New Data Signal

    output logic       busy,
    output logic       scl,

    inout  logic       sda
);

///////////////////////////////////////////////////////////
//                   States for FSM                      //
///////////////////////////////////////////////////////////
typedef enum logic [4:0] {
    IDLE         = 5'd0,
    START        = 5'd1,
    A6           = 5'd2,
    A5           = 5'd3,
    A4           = 5'd4,
    A3           = 5'd5,
    A2           = 5'd6,
    A1           = 5'd7,
    A0           = 5'd8,
    ADDR_RW      = 5'd9,
    SLAVE_ACK_01 = 5'd10,
    D7           = 5'd11,
    D6           = 5'd12,
    D5           = 5'd13,
    D4           = 5'd14,
    D3           = 5'd15,
    D2           = 5'd16,
    D1           = 5'd17,
    D0           = 5'd18,
    SLAVE_ACK_02 = 5'd19,
    STOP_PREP    = 5'd20,
    STOP_BIT     = 5'd21
} state_t;

state_t current_state, next_state;

///////////////////////////////////////////////////////////
//                Signals for Project                    //
///////////////////////////////////////////////////////////
logic       output_enable;
logic       sda_i;
logic       sda_o;

logic [6:0] device_addr;
assign device_addr = {4'b0111, A2_A1_A0}; // PCF8574A: 0111_A2_A1_A0

logic [7:0] data_p_current;

logic       enable_ff1;
logic       enable_ff2;
logic       enable_rise;

logic       scl_pulse;    // Borda de subida do SCL  (0 -> 1)
logic       scl_f_pulse;  // Borda de descida do SCL (1 -> 0)

logic       ack_addr_ok;
logic       ack_data_ok;

localparam int STOP_PREP_CYCLES = ((CLK_REF / SCL_REF) * 9) / 10; // 5 us baixo + 4 us alto
localparam int STOP_HOLD_CYCLES = (CLK_REF / SCL_REF) / 2; // 5 us a 100 kHz
localparam int STOP_CNT_WIDTH   = $clog2((STOP_PREP_CYCLES > STOP_HOLD_CYCLES) ? STOP_PREP_CYCLES : STOP_HOLD_CYCLES);

logic [STOP_CNT_WIDTH-1:0] stop_prep_cnt;
logic [STOP_CNT_WIDTH-1:0] stop_hold_cnt;

// Mantem o clk_divider ativo durante toda a transacao (exceto IDLE e final do STOP)
logic clk_div_en;
assign clk_div_en = (current_state != IDLE) && (current_state != STOP_BIT);

clk_divider #(
    .CLK_REF(CLK_REF),
    .SCL_REF(SCL_REF)
) u_clk_div (
    .clk_i(clock),
    .rst_i(reset),
    .enable(clk_div_en),
    .clk_generated(scl),
    .clk_rise(scl_pulse),
    .clk_fall(scl_f_pulse)
);

///////////////////////////////////////////////////////////
//                Deteccao de borda e dados              //
///////////////////////////////////////////////////////////
always_ff @(posedge clock or posedge reset) begin
    if (reset) begin
        stop_prep_cnt <= '0;
        stop_hold_cnt <= '0;
    end else begin
        if (current_state == STOP_PREP) begin
            if (stop_prep_cnt == STOP_CNT_WIDTH'(STOP_PREP_CYCLES - 1))
                stop_prep_cnt <= '0;
            else
                stop_prep_cnt <= stop_prep_cnt + 1'b1;
        end else begin
            stop_prep_cnt <= '0;
        end

        if (current_state == STOP_BIT) begin
            if (stop_hold_cnt == STOP_CNT_WIDTH'(STOP_HOLD_CYCLES - 1))
                stop_hold_cnt <= '0;
            else
                stop_hold_cnt <= stop_hold_cnt + 1'b1;
        end else begin
            stop_hold_cnt <= '0;
        end
    end
end

always_ff @(posedge clock or posedge reset) begin
    if (reset) begin
        enable_ff1 <= 1'b0;
        enable_ff2 <= 1'b0;
    end else begin
        enable_ff1 <= enable;
        enable_ff2 <= enable_ff1;
    end
end

assign enable_rise = (enable && !enable_ff1);

always_ff @(posedge clock or posedge reset) begin
    if (reset) begin
        data_p_current <= '0;
    end else if (current_state == IDLE && enable_rise) begin
        data_p_current <= data_p;
    end
end

///////////////////////////////////////////////////////////
//                Amostragem de ACK do escravo           //
///////////////////////////////////////////////////////////
assign sda_i = sda;

always_ff @(posedge clock or posedge reset) begin
    if (reset) begin
        ack_addr_ok <= 1'b0;
        ack_data_ok <= 1'b0;
    end else if (current_state == IDLE) begin
        ack_addr_ok <= 1'b0;
        ack_data_ok <= 1'b0;
    end else if (scl_pulse) begin
        if (current_state == SLAVE_ACK_01) begin
            ack_addr_ok <= (sda_i == 1'b0); // 0 = ACK do escravo
        end else if (current_state == SLAVE_ACK_02) begin
            ack_data_ok <= (sda_i == 1'b0); // 0 = ACK do escravo
        end
    end
end

///////////////////////////////////////////////////////////
//                Controle de SDA_O                      //
///////////////////////////////////////////////////////////
always_ff @(posedge clock or posedge reset) begin
    if (reset) begin
        sda_o <= 1'b1;
    end else begin
        case (current_state)
            IDLE:         sda_o <= 1'b1;
            START:        sda_o <= 1'b0;              // Descida em SCL alto
            A6:           sda_o <= device_addr[6];
            A5:           sda_o <= device_addr[5];
            A4:           sda_o <= device_addr[4];
            A3:           sda_o <= device_addr[3];
            A2:           sda_o <= device_addr[2];
            A1:           sda_o <= device_addr[1];
            A0:           sda_o <= device_addr[0];
            ADDR_RW:      sda_o <= 1'b0;              // 0 = WRITE mode
            D7:           sda_o <= data_p_current[7];
            D6:           sda_o <= data_p_current[6];
            D5:           sda_o <= data_p_current[5];
            D4:           sda_o <= data_p_current[4];
            D3:           sda_o <= data_p_current[3];
            D2:           sda_o <= data_p_current[2];
            D1:           sda_o <= data_p_current[1];
            D0:           sda_o <= data_p_current[0];
            STOP_PREP:    sda_o <= 1'b0;              // Garante SDA baixo antes de SCL subir no STOP
            STOP_BIT:     sda_o <= 1'b1;              // Subida de SDA com SCL alto = STOP
            default:      sda_o <= 1'b1;
        endcase
    end
end

///////////////////////////////////////////////////////////
//                FSM - Atualizacao de Estado            //
///////////////////////////////////////////////////////////
always_ff @(posedge clock or posedge reset) begin
    if (reset) begin
        current_state <= IDLE;
    end else begin
        current_state <= next_state;
    end
end

///////////////////////////////////////////////////////////
//                FSM - Proximo Estado                   //
///////////////////////////////////////////////////////////
always_comb begin
    next_state = current_state;
    case (current_state)
        IDLE: begin
            if (enable_rise) begin
                next_state = START;
            end
        end
        START: begin
            // Aguarda o meio-periodo em que SCL fica alto com SDA=0;
            // na borda de descida (scl_f_pulse), SCL vai para '0' e iniciamos A6
            if (scl_f_pulse) begin
                next_state = A6;
            end
        end
        A6:           begin if (scl_f_pulse) next_state = A5;           end
        A5:           begin if (scl_f_pulse) next_state = A4;           end
        A4:           begin if (scl_f_pulse) next_state = A3;           end
        A3:           begin if (scl_f_pulse) next_state = A2;           end
        A2:           begin if (scl_f_pulse) next_state = A1;           end
        A1:           begin if (scl_f_pulse) next_state = A0;           end
        A0:           begin if (scl_f_pulse) next_state = ADDR_RW;      end
        ADDR_RW:      begin if (scl_f_pulse) next_state = SLAVE_ACK_01; end

        SLAVE_ACK_01: begin
            if (scl_f_pulse) begin
                if (!ack_addr_ok)
                    next_state = STOP_PREP;
                else
                    next_state = D7;
            end
        end

        D7:           begin if (scl_f_pulse) next_state = D6;           end
        D6:           begin if (scl_f_pulse) next_state = D5;           end
        D5:           begin if (scl_f_pulse) next_state = D4;           end
        D4:           begin if (scl_f_pulse) next_state = D3;           end
        D3:           begin if (scl_f_pulse) next_state = D2;           end
        D2:           begin if (scl_f_pulse) next_state = D1;           end
        D1:           begin if (scl_f_pulse) next_state = D0;           end
        D0:           begin if (scl_f_pulse) next_state = SLAVE_ACK_02; end

        SLAVE_ACK_02: begin
            if (scl_f_pulse) begin
                next_state = STOP_PREP;
            end
        end

        STOP_PREP: begin
            if (stop_prep_cnt == STOP_CNT_WIDTH'(STOP_PREP_CYCLES - 1)) begin
                next_state = STOP_BIT;
            end
        end

        STOP_BIT: begin
            if (stop_hold_cnt == STOP_CNT_WIDTH'(STOP_HOLD_CYCLES - 1)) begin
                next_state = IDLE;
            end
        end
        default:      next_state = IDLE;
    endcase
end

assign output_enable = (current_state == SLAVE_ACK_01) || (current_state == SLAVE_ACK_02);
assign sda = (output_enable || sda_o) ? 1'bZ : 1'b0;
assign busy          = (current_state != IDLE);

endmodule
