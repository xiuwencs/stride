module reme
#(
    parameter STATE_WIDTH = 4,
    parameter LITERAL_WIDTH = 7    // 字符位宽
)
(
    input   wire                            sys_clk,
    
    input   wire                                          enable_from_scanning,
    input   wire    [STATE_WIDTH + LITERAL_WIDTH-1-1:0]     addr_from_scanning,

    input   wire                                          enable_from_verification,
    input   wire    [STATE_WIDTH + LITERAL_WIDTH-1-1:0]     addr_from_verification,

    output  wire    [STATE_WIDTH - 1 : 0]    state_to_scanning,

    output  wire    [STATE_WIDTH - 1 : 0]    state_to_verification
);

// instantiate stt here
STT STT_inst (
  .clka(sys_clk),    // input wire clka
  .ena(enable_from_scanning),      // input wire ena
  .addra(addr_from_scanning),  // input wire [9 : 0] addra
  .douta(state_to_scanning),  // output wire [3 : 0] douta
  .clkb(sys_clk),    // input wire clkb
  .enb(enable_from_verification),      // input wire enb
  .addrb(addr_from_verification),  // input wire [9 : 0] addrb
  .doutb(state_to_verification)  // output wire [3 : 0] doutb
);





endmodule