`timescale 1ns / 1ps

module tb_top;
    localparam int CLK_REF     = 100_000_000; // 100 MHz -> periodo de 10 ns
    localparam int SCL_REF     =     100_000; // 100 kHz -> meio-periodo de 5 us (500 ciclos)
    localparam bit [2:0] ADDR  = 3'b000;
    localparam time TIMEOUT_TX = 250_000_000; // 250 ms de limite por transacao

    logic       clock;
    logic       reset;
    logic [7:0] data_p;
    logic       enable;

    logic       busy;
    logic       scl;
    wire        sda;

    // Pull-up do barramento I2C
    pullup(sda);

    // Controle tri-state do escravo simulado (PCF8574A)
    logic slave_drive_ack;
    assign sda = slave_drive_ack ? 1'b0 : 1'bz;

`ifdef NETLIST
    i2c_driver dut (
        .clock(clock),
        .reset(reset),
        .data_p(data_p),
        .enable(enable),
        .busy(busy),
        .scl(scl),
        .sda(sda)
    );

    initial begin
        $display("NETLIST SIM!\n");
    end
`else
    i2c_driver #(
        .CLK_REF(CLK_REF),
        .SCL_REF(SCL_REF),
        .A2_A1_A0(ADDR)
    ) dut (
        .clock(clock),
        .reset(reset),
        .data_p(data_p),
        .enable(enable),
        .busy(busy),
        .scl(scl),
        .sda(sda)
    );
`endif

    // Gerador de clock de 100 MHz (10 ns)
    initial begin
        clock = 1'b0;
        forever #5ns clock = ~clock;
    end

    // Monitor de condicoes START e STOP no barramento I2C
    logic sda_prev;
    initial sda_prev = 1'b1;

    always @(sda) begin
        if (scl === 1'b1) begin
            if (sda_prev !== 1'b0 && sda === 1'b0) begin
                $display("[%0t ns] [BUS] Condicao START detectada (SDA -> 0 com SCL=1)", $time);
            end else if (sda_prev === 1'b0 && sda !== 1'b0) begin
                $display("[%0t ns] [BUS] Condicao STOP detectada (SDA 0 -> 1 com SCL=1)", $time);
            end
        end
        sda_prev = sda;
    end

    // Modelo comportamental simplificado do escravo PCF8574A (apenas escrita)
    logic [7:0] shift_reg;
    int         bit_cnt;
    logic       in_frame;
    logic       expect_addr;
    logic       sda_sampled;

    assign sda_sampled = (sda === 1'b0) ? 1'b0 : 1'b1;

    initial begin
        slave_drive_ack = 1'b0;
        shift_reg       = 8'h00;
        bit_cnt         = 0;
        in_frame        = 1'b0;
        expect_addr     = 1'b0;
    end

    // Detecta inicio de quadro no START
    always @(negedge sda) begin
        if (scl === 1'b1) begin
            in_frame        <= 1'b1;
            expect_addr     <= 1'b1;
            bit_cnt         <= 0;
            shift_reg       <= 8'h00;
            slave_drive_ack <= 1'b0;
        end
    end

    // Encerra quadro no STOP
    always @(posedge sda) begin
        if (scl === 1'b1 && in_frame) begin
            in_frame        <= 1'b0;
            expect_addr     <= 1'b0;
            bit_cnt         <= 0;
            slave_drive_ack <= 1'b0;
        end
    end

    // Amostra bits na borda de subida do SCL
    always @(posedge scl) begin
        if (in_frame && !slave_drive_ack) begin
            if (bit_cnt < 8) begin
                shift_reg <= {shift_reg[6:0], sda_sampled};
                bit_cnt   <= bit_cnt + 1;
            end
        end
    end

    // Gera ACK na borda de descida do SCL apos 8 bits
    always @(negedge scl) begin
        if (in_frame) begin
            if (bit_cnt == 8) begin
                if (expect_addr) begin
                    if (shift_reg[7:1] == {4'b0111, ADDR} && shift_reg[0] == 1'b0) begin
                        slave_drive_ack <= 1'b1;
                        $display("[%0t ns] [SLAVE] Endereco 0x%02h + WRITE reconhecido -> enviando ACK",
                                 $time, shift_reg[7:1]);
                    end else begin
                        slave_drive_ack <= 1'b0;
                        $display("[%0t ns] [SLAVE] Byte de endereco/RW inesperado: 0x%02h -> NACK",
                                 $time, shift_reg);
                    end
                    expect_addr <= 1'b0;
                end else begin
                    slave_drive_ack <= 1'b1;
                    $display("[%0t ns] [SLAVE] Dado recebido no PCF8574A: 8'b%08b (0x%02h) -> enviando ACK",
                             $time, shift_reg, shift_reg);
                end
                bit_cnt <= bit_cnt + 1;
            end else if (bit_cnt == 9) begin
                slave_drive_ack <= 1'b0;
                bit_cnt         <= 0;
                shift_reg       <= 8'h00;
            end
        end
    end

    // Task auxiliar para aguardar busy ir a 0 com timeout
    task automatic wait_tx_done(input string label);
        fork
            begin : wait_ok
                @(negedge busy);
                disable timeout_block;
                $display("[%0t ns] [TB] %s concluido (busy voltou a 0).", $time, label);
            end
            begin : timeout_block
                #TIMEOUT_TX;
                disable wait_ok;
                $error("[%0t ns] [TB] TIMEOUT aguardando busy=0 em '%s'! busy=%b, scl=%b, sda=%b",
                       $time, label, busy, scl, sda);
            end
        join
    endtask

    // Task auxiliar para enviar 1 byte em escrita simples (sem burst)
    task automatic send_single_byte(input logic [7:0] byte_val, input string label);
        $display("[%0t ns] [TB] --- %s: Enviando 1 byte (0x%02h) ---", $time, label, byte_val);
        @(negedge clock);   // estimulo longe da borda de amostragem do DUT
        data_p = byte_val;
        enable = 1'b1;
        @(negedge clock);
        enable = 1'b0;
        data_p = 8'hFF;     // dado so vale durante o enable
	@(negedge clock);
        $display("[%0t ns] [TB] Pulso de enable enviado. busy=%b", $time, busy);

        wait (busy === 1'b1);
        wait_tx_done(label);

        repeat (50) @(posedge clock);
    endtask

    // Sequencia principal de estimulos
    initial begin
        $display("==========================================================");
        $display("  Inicio da simulacao do I2C_DRIVER (PCF8574A)");
`ifdef NETLIST
        $display("  Modo: NETLIST");
`else
        $display("  Modo: RTL");
`endif
        $display("==========================================================");

        reset  = 1'b1;
        enable = 1'b0;
        data_p = 8'h00;

        repeat (5) @(posedge clock);
        @(negedge clock);
	reset = 1'b0;
        @(posedge clock);
        $display("[%0t ns] [TB] Reset liberado. busy=%b, scl=%b, sda=%b", $time, busy, scl, sda);

        repeat (10) @(posedge clock);

        // Teste 1: Envio de 1 byte (0xA5)
        send_single_byte(8'hA5, "Teste 1 (0xA5)");
        #1000ns
        // Teste 2: Envio de 1 byte (0x3C)
        send_single_byte(8'h3C, "Teste 2 (0x3C)");
        #1000ns
        // Teste 3: Envio de 1 byte (0x7E)
        send_single_byte(8'h7E, "Teste 3 (0x7E)");
        #1000ns
        // Teste 4: Envio de 1 byte (0x5A)
        send_single_byte(8'h5A, "Teste 4 (0x5A)");

        $display("==========================================================");
        $display("  Fim da simulacao");
        $display("==========================================================");
        $finish;
    end

endmodule
