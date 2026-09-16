// Dual-port STT wrapper with scan/verification reads and in-band writes.
// Normal operation uses both read ports. A pipeline pause grants port A to
// the updater and disables port B. Saved responses preserve in-flight reads
// through the first resumed edge. The STT IP must be generated as writable RAM.

module reme
#(
    parameter STATE_WIDTH = 4,
    parameter LITERAL_WIDTH = 7    // Literal width in bits.
)
(
    input   wire                            sys_clk,
    input wire pipeline_ce,
    input wire rst_n,
    input wire update_we,
    input wire [STATE_WIDTH + LITERAL_WIDTH - 2:0] update_addr,
    input wire [STATE_WIDTH - 1:0] update_data,

    input   wire                                          enable_from_scanning,
    input   wire    [STATE_WIDTH + LITERAL_WIDTH-1-1:0]     addr_from_scanning,

    input   wire                                          enable_from_verification,
    input   wire    [STATE_WIDTH + LITERAL_WIDTH-1-1:0]     addr_from_verification,

    output  wire    [STATE_WIDTH - 1 : 0]    state_to_scanning,

    output  wire    [STATE_WIDTH - 1 : 0]    state_to_verification
);

// Save pre-pause responses independently of the generated RAM's write mode.
// Keep them selected through the first resumed edge so a stalled consumer sees
// exactly the response it would have consumed before the update.
wire [STATE_WIDTH-1:0] ram_scan_state, ram_verify_state;
reg [STATE_WIDTH-1:0] held_scan_state, held_verify_state;
reg paused;
always @(posedge sys_clk or negedge rst_n) begin
    if (!rst_n) begin
        paused <= 0;
        held_scan_state <= 0;
        held_verify_state <= 0;
    end else begin
        paused <= !pipeline_ce;
        if (!pipeline_ce && !paused) begin
            held_scan_state <= ram_scan_state;
            held_verify_state <= ram_verify_state;
        end
    end
end
assign state_to_scanning = paused ? held_scan_state : ram_scan_state;
assign state_to_verification = paused ? held_verify_state : ram_verify_state;

// STT must be regenerated as True_Dual_Port_RAM; see configure_stt_update.tcl.
STT STT_inst (
  .clka(sys_clk),    // input wire clka
  .ena(pipeline_ce ? enable_from_scanning : update_we),      // input wire ena
  .wea(update_we && !pipeline_ce),
  .dina(update_data),
  .addra(pipeline_ce ? addr_from_scanning : update_addr),  // input wire [9 : 0] addra
  .douta(ram_scan_state),  // output wire [3 : 0] douta
  .clkb(sys_clk),    // input wire clkb
  .enb(enable_from_verification && pipeline_ce),      // input wire enb
  .web(1'b0),
  .dinb({STATE_WIDTH{1'b0}}),
  .addrb(addr_from_verification),  // input wire [9 : 0] addrb
  .doutb(ram_verify_state)  // output wire [3 : 0] doutb
);

endmodule
