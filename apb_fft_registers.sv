/**
 * @file      apb_fft_registers.sv
 * @author    Bruna, Fernanda, Caio, Josefa
 * @date      2025-07-09
 * @version   1.0
 * @copyright All rights reserved
 * @brief     Módulo de Interface APB para acesso aos registradores do acelerador FFT
 * 
 * Este módulo implementa a interface APB para configuração e acesso ao acelerador
 * de Transformada Rápida de Fourier (FFT). Permite configurar o tamanho da FFT,
 * enviar amostras complexas (parte real e imaginária) e ler os resultados processados.
 * 
 * O módulo suporta FFTs de tamanhos 16, 32, 64, 128 e 256 pontos, com capacidade
 * máxima de 512 amostras complexas. A interface possui registradores para controle,
 * entrada de dados e saída de resultados.
 *
 * Mapa de Registradores:
 * - 0x00 (REG_CTRL_ADDR): Controle (bit 0: start, bit 1: ready, bits 10-2: tamanho da FFT,)
 * - 0x04 (REG_IN_DATA_ADDR): Entrada de dados
 * - 0x08 (REG_OUT_DATA_ADDR): Saída de resultados
 */


`define REG_CTRL_ADDR      2'b00   // Offset 0x00: CTRL - Start e set_n
`define REG_IN_DATA_ADDR   2'b01   // Offset 0x04: Dado de entrada (Re/Im alternado)
`define REG_OUT_DATA_ADDR  2'b10   // Offset 0x08: Saída serial da FFT (Re/Im alternado)
// ============================================================================

module apb_fft_registers(

    input  wire                  HCLK,     // Clock do barramento APB
    input  wire                  HRESETn,  // Reset assíncrono ativo em nível baixo
    input  wire                  PSEL,     // Seleção do escravo APB
    input  wire                  PENABLE,  // Habilitação da transação APB (2º ciclo)
    input  wire                  PWRITE,   // Indica operação de escrita (1) ou leitura (0)
    input  wire [31:0]           PADDR,    // Endereço da transação
    input  wire [31:0]           PWDATA,   // Dado de entrada (escrita)
    output logic [31:0]          PRDATA,   // Dado de saída (leitura)
    output wire                 PREADY,   // Indica que o escravo está pronto
    output wire                 PSLVERR   // Indica erro na transação (aqui sempre zero)
);

    typedef struct packed {
        reg [31:0] im; // Parte Imaginaria das amostras 
        reg [31:0] re; // Parte real das amostras 
    } complex_t;

    complex_t registrador [0:511];

    reg [9:0]  cont_amostras;           // contador de amostras complexas (re+im)
    reg [9:0]  cont_envios;
    reg [9:0]  cont_recebidos;
    logic signed [10:0]  k;
    reg [63:0]       i0;
    reg [63:0]       i1;
    reg [63:0]       i2;
    reg [63:0]       i3;
    reg [63:0]       i4;
    reg [63:0]       i5;
    reg [63:0]       i6;
    reg [63:0]       i7;
    wire [63:0]       o0;
    wire [63:0]       o1;
    wire [63:0]       o2;
    wire [63:0]       o3;
    wire [63:0]       o4;
    wire [63:0]       o5;
    wire [63:0]       o6;
    wire [63:0]       o7;

  // === Registradores internos de controle ===

  reg        start;                     // Pulso para iniciar a FFT
  reg [9:0]  set_n;                     // Quantidade de amostras complexas (até 512)
  reg [8:0]  passo;

  // === Saída da FFT ===

  reg             ready;               // Indica que a FFT terminou o processamento
  reg             enviado;
  reg             recebido;
  reg             next; 
  reg             next_out;
  reg             pre_next; 
  reg           full_number;
  reg           leiturareal;
  wire [1:0] s_apb_addr;

assign s_apb_addr = PADDR[3:2]; 

  // === Escrita via APB ===

always_ff @(posedge HCLK or negedge HRESETn) begin

    if (!HRESETn) begin

      start   <= 1;
      set_n   <= 0;
      cont_amostras <= 0;
      full_number   <= 1;
      ready         <= 0;
      leiturareal <= 1;
      k <= 0;
      passo <= 0;
      registrador <= '{ default: '0 };
      cont_recebidos <=0;
      recebido <=0;
      cont_envios <=0;
      enviado <=0;
      pre_next <=1;
      next <=0;
      i0 <=0;
      i1 <=0;
      i2 <=0;
      i3 <=0;
      i4 <=0;
      i5 <=0;
      i6 <=0;
      i7 <=0;

    end else if (ready && !enviado) begin

        next <= pre_next && ready;
        pre_next <=0;
        if (next == 0) begin
            i0 <= registrador[cont_envios];
            i1 <= registrador[cont_envios+1];
            i2 <= registrador[cont_envios+2];
            i3 <= registrador[cont_envios+3];
            i4 <= registrador[cont_envios+4];
            i5 <= registrador[cont_envios+5];
            i6 <= registrador[cont_envios+6];
            i7 <= registrador[cont_envios+7];
            cont_envios <= cont_envios + 8; 
                if (cont_envios > 503) begin
                    enviado <= 1;
                end
        end

    end else if (PSEL && PENABLE) begin

    if (!PWRITE) begin

            case (s_apb_addr)

              `REG_OUT_DATA_ADDR: begin
                if (recebido) begin
                    if (leiturareal) begin
                        leiturareal <= 0;   
                    end else begin
                        leiturareal <= 1;   
                        k <= k+1;
                            if (k > (set_n-2)) begin
                                ready <= 0;
                            end
                    end

                end 

              end

            endcase

    end else if (PREADY) begin

        case (s_apb_addr)

              `REG_CTRL_ADDR : begin 
                start   <= PWDATA[0];  // Endereço 0x00: pulso de início

                if (PWDATA[11:2] <  32)
                    passo <= 32;
                else if (PWDATA[11:2] <  64)
                    passo <= 16;
                else if (PWDATA[11:2] <  128)
                    passo <= 8;
                else if (PWDATA[11:2] <  256)
                    passo <= 4;
                else if (PWDATA[11:2] <  512)
                    passo <= 2;
                else 
                    passo <= 1;

                set_n <= PWDATA[11:2];  // Endereço 0x04: aceita apenas potências de 2
                cont_amostras <= 0;
                full_number <=1;
                ready         <= 0;
                leiturareal <= 1;
                k <= 0;
                registrador <= '{ default: '0 };
                cont_recebidos <=0;
                recebido <=0;
                cont_envios <=0;
                enviado <=0;
                pre_next <=1;
                next <=0;
                i0 <=0;
                i1 <=0;
                i2 <=0;
                i3 <=0;
                i4 <=0;
                i5 <=0;
                i6 <=0;
                i7 <=0;
            end

               `REG_IN_DATA_ADDR: begin 

                if (!ready) begin
                    if (full_number == 1) begin
                        full_number <=0;
                        registrador[cont_amostras].re <= PWDATA;
                        cont_amostras <= cont_amostras + passo;
                        start <=0;  
                    end
                    if (full_number == 0) begin
                        full_number <=1;
                        registrador[(cont_amostras-passo)].im <= PWDATA;
                        start <=0;
                        if (cont_amostras > 511) begin
                            ready <= 1;
                        end
                    end
                end
               end
            endcase
     end


    end else if ((next_out == 1 || cont_recebidos >0) && !recebido) begin
        cont_recebidos <= cont_recebidos+8;
        registrador[cont_recebidos] <= o0;
        registrador[cont_recebidos+1] <= o1;
        registrador[cont_recebidos+2] <= o2;
        registrador[cont_recebidos+3] <= o3;
        registrador[cont_recebidos+4] <= o4;
        registrador[cont_recebidos+5] <= o5;
        registrador[cont_recebidos+6] <= o6;
        registrador[cont_recebidos+7] <= o7;
        if (cont_recebidos > 503) begin
            recebido <= 1;
        end
  end

end 

  // === Lógica de handshake APB ===

  assign PREADY  = (PWRITE && !ready) || (!PWRITE && ready); // Escrita: só quando não pronto; Leitura: só quando pronto
  assign PSLVERR = 1'b0;                                     // Nunca há erro neste módulo

  // === Leitura via APB ===

   always_comb begin

    if (PSEL && PENABLE && !PWRITE) begin

        case (s_apb_addr)

            `REG_CTRL_ADDR : 
               PRDATA = {30'd0, recebido, 1'b0}; // Endereço 0x0C: status
                   
            `REG_OUT_DATA_ADDR: begin 

                if (leiturareal) begin
                    PRDATA = registrador[k].re;

                end else begin
                    PRDATA = registrador[k].im;
                end
            end
                    default: PRDATA = '0;
        endcase
    end else begin
        PRDATA = '0;
    end
  end

  itproduct fft(.clk(HCLK),
  .reset(start),
  .next(next),
  .i0(i0),
  .i1(i1),
  .i2(i2),
  .i3(i3),
  .i4(i4),
  .i5(i5),
  .i6(i6),
  .i7(i7),
  .o0(o0),
  .o1(o1),
  .o2(o2),
  .o3(o3),
  .o4(o4),
  .o5(o5),
  .o6(o6),
  .o7(o7),
  .next_out(next_out)
  );

endmodule

