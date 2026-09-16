// STRIDE top-level datapath and Ethernet integration.
// Ordinary UDP payloads enter the token FIFO. Packets on STT_UPDATE_PORT
// are routed exclusively to the in-band update controller.
// During COMMIT, pipeline_ce freezes scan, MM, verification, tracker, and
// all associated memory/FIFO side effects. Ethernet RX and active TX continue.

 module main(
    input              sys_clk   , // Board system clock.
    input              sys_rst_n , // Active-low system reset.
    // FPGA-side RGMII interface.
    input              eth_rxc   , // RGMII receive clock from the PHY.
    input              eth_rx_ctl, // RGMII receive control.
    input       [3:0]  eth_rxd   , // Four-bit RGMII receive data.
    output             eth_txc   , // RGMII transmit clock.
    output             eth_tx_ctl, // RGMII transmit control.
    output      [3:0]  eth_txd   , // Four-bit RGMII transmit data.
    output             eth_rst_n   // Active-low PHY reset output.
    );

parameter STATE_WIDTH = 11;
parameter INDEX_WIDTH = 32;
parameter LITERAL_WIDTH = 8;    // Literal width in bits.
parameter UNIT_PER_LINE = 16;
parameter STT_UPDATE_PORT = 16'h5354;
parameter STT_UPDATE_MAX_ENTRIES = 128;
parameter BRAM_ADDR_DEPTH = 10;     // BRAM address width in bits.

wire pipeline_ce;
reg tx_start_held;
// RX and TX share the GMII clock in gmii_to_rgmii. Let an already-started
// Ethernet frame finish; defer new TX requests until the pipeline runs again.
always @(posedge gmii_rx_clk or negedge sys_rst_n) begin
    if (!sys_rst_n) tx_start_held <= 1'b0;
    else if (pipeline_ce) tx_start_held <= start_en;
end
wire stt_update_busy, stt_update_we, stt_update_done, stt_update_error;
wire [LITERAL_WIDTH + STATE_WIDTH - 2:0] stt_update_addr;
wire [STATE_WIDTH-1:0] stt_update_data;
wire rec_start, rec_done, rec_abort, rec_update;
wire [15:0] rec_payload_len;
wire v_first;
wire data_in_fifo_full;
reg data_in_overflow;
always @(posedge gmii_rx_clk or negedge sys_rst_n) begin
    if (!sys_rst_n) data_in_overflow <= 1'b0;
    else if (rec_en && !rec_update && data_in_fifo_full) data_in_overflow <= 1'b1;
end
assign pipeline_ce = !stt_update_busy;
wire    en_indata_fifo;
wire    data_in_fifo_empty;
wire    v_pq_full ;
wire  [STATE_WIDTH-1:0]   state_from_stt ;
wire                      enable_to_stt;
wire  [INDEX_WIDTH + 24 - 1:0] ptr_to_v_pq;
wire                                        is_pointer_to_mm;
wire  [INDEX_WIDTH - 1:0]                                pointer_lastliteral_index_to_mm;
wire                                     en_v_pq;
wire  [LITERAL_WIDTH + STATE_WIDTH-1-1:0]  addr_to_stt;
wire                                     enable_from_verification ;
wire  [STATE_WIDTH + 6 : 0]               addr_from_verification   ;
wire   [STATE_WIDTH - 1 : 0]  state_to_verification        ;
wire                         is_matching_state_to_verification;
wire  [INDEX_WIDTH + 24 - 1:0]  data_to_v;
wire    pq_empty;
wire  [31:0]   data_from_fifo;
wire  [STATE_WIDTH-1:0]     state_to_mm;
wire  [LITERAL_WIDTH-1:0]   literal_to_mm;
wire  [7:0]     length_to_mm;
wire  [INDEX_WIDTH + 24 - 1:0]     ptr_to_mm;
wire          en_read;
wire          rd_to_mm;
wire          v_success;
wire          v_continue;
wire          en_read_fido;
wire  [31:0]  outdata;
wire  [INDEX_WIDTH - 1:0]  v_index_to_tracker;
wire  [31:0]  collect_index_and_states;
wire          en_write_to_fifo;
wire          en_read_to_mm;
wire  [2*UNIT_PER_LINE*LITERAL_WIDTH - 1:0] literals_from_mm;
wire  [2*UNIT_PER_LINE*STATE_WIDTH - 1:0]    states_from_mm;
wire           data_vaild_from_mm;
wire  [2*UNIT_PER_LINE*STATE_WIDTH-1:0]    t_states_from_mm;
wire          data_vaild_from_scan;
wire          start_en;              // Request transmission of the collected results.
wire  [STATE_WIDTH - 1 : 0]      pointer_lastliteral_state_from_mm;       // State at the final referenced literal, returned by MM.
wire  [2*UNIT_PER_LINE*LITERAL_WIDTH-1:0]      literals_to_mm;
wire  [2*UNIT_PER_LINE*STATE_WIDTH-1:0]         states_to_mm;
wire          data_vaild_to_tracker;
wire  [INDEX_WIDTH - 1:0]  addr_to_mm;
wire          mm_end;
wire          verification_end;
wire          rec_one_done;
wire          laststate_vaild;
wire  [STATE_WIDTH - 1 : 0]      before_ptr_state;

//parameter define

parameter  BOARD_MAC = 48'h12_34_56_78_9a_bc;

parameter  BOARD_IP  = {8'd192,8'd168,8'd0,8'd234};

parameter  DES_MAC   = 48'hff_ff_ff_ff_ff_ff;

parameter  DES_IP    = {8'd192,8'd168,8'd0,8'd145};

//wire define
wire          clk_phase   ; // Phase-shifted Ethernet receive clock.

wire          gmii_rx_clk; // GMII receive clock.
wire          gmii_rx_dv ; // GMII receive-data valid.
wire  [7:0]   gmii_rxd   ; // Eight-bit GMII receive data.
wire          gmii_tx_clk; // GMII transmit clock.
wire          gmii_tx_en ; // GMII transmit-data valid.
wire  [7:0]   gmii_txd   ; // Eight-bit GMII transmit data.

wire          udp_gmii_tx_en;
wire  [7:0]   udp_gmii_txd  ;
wire          rec_all_done  ; // Ordinary input-stream completion level; update packets leave it unchanged.
wire          rec_en        ; // One-cycle valid strobe for the assembled payload word.
wire  [31:0]  rec_data      ; // Payload word, with the earliest byte in bits [31:24].
wire  [15:0]  rec_byte_num  ; // Payload byte count reported at packet completion.
wire  [15:0]  tx_byte_num   ; // Total payload size in bytes across all transmitted packets.
wire          udp_tx_done   ;
wire  [31:0]  tx_data_fifo;
wire  [INDEX_WIDTH - 1:0]  l_index ;
wire          lastliteral_index_to_mm_vaild;
wire          last_literal_to_mm;
wire  [15:0]  udp_tx_num;
wire  [31:0]  crc_data;
wire  [31:0]  crc_next;
wire          crc_en;
wire          crc_clr;
wire  [7:0]   crc_d8;

assign  crc_d8 = gmii_txd;

clk_wiz_0 u_clk_phase
(
    .clk_in1   (eth_rxc     ),
    .clk_out1  (clk_phase   ),
    .reset     (~sys_rst_n  ),
    .locked    (      )
);

// GMII/RGMII interface conversion.
gmii_to_rgmii u_gmii_to_rgmii(
    .gmii_rx_clk   (gmii_rx_clk ),
    .gmii_rx_dv    (gmii_rx_dv  ),
    .gmii_rxd      (gmii_rxd    ),
    .gmii_tx_clk   (gmii_tx_clk ),
    .gmii_tx_en    (gmii_tx_en  ),
    .gmii_txd      (gmii_txd    ),

    .rgmii_rxc     (clk_phase   ),
    .rgmii_rx_ctl  (eth_rx_ctl  ),
    .rgmii_rxd     (eth_rxd     ),
    .rgmii_txc     (eth_txc     ),
    .rgmii_tx_ctl  (eth_tx_ctl  ),
    .rgmii_txd     (eth_txd     )
    );

// Ethernet receive parser and packet classification.
udp_rx
   #(
    .STT_UPDATE_PORT (STT_UPDATE_PORT),
    .BOARD_MAC       (BOARD_MAC),
    .BOARD_IP        (BOARD_IP )
    )
   u_udp_rx(
    .clk             (gmii_rx_clk ),
    .rst_n           (sys_rst_n       ),
    .gmii_rx_dv      (gmii_rx_dv  ),
    .gmii_rxd        (gmii_rxd    ),
    .rec_one_done    (rec_one_done),
    .rec_all_done    (rec_all_done),
    .rec_en          (rec_en      ),
    .rec_data        (rec_data    ),
    .rec_start       (rec_start),
    .rec_done        (rec_done),
    .rec_abort       (rec_abort),
    .rec_update      (rec_update),
    .rec_payload_len (rec_payload_len),
    .rec_byte_num    (rec_byte_num)
    );
// Validate and buffer control packets before pausing the matching pipeline.

stt_inband_update #(
    .ADDR_WIDTH(STATE_WIDTH + LITERAL_WIDTH - 1),
    .STATE_WIDTH(STATE_WIDTH),
    .MAX_ENTRIES(STT_UPDATE_MAX_ENTRIES)
) stt_update_inst (
    .clk(gmii_rx_clk), .rst_n(sys_rst_n),
    .packet_start(rec_start && rec_update),
    .packet_done(rec_done && rec_update),
    .packet_abort(rec_abort && rec_update),
    .payload_bytes(rec_payload_len),
    .word_valid(rec_en && rec_update), .word_data(rec_data),
    .busy(stt_update_busy), .write_en(stt_update_we),
    .write_addr(stt_update_addr), .write_data(stt_update_data),
    .update_done(stt_update_done), .update_error(stt_update_error)
);
// Ordinary payloads only. Reception continues during an STT commit;
// only the pipeline read side pauses, subject to available FIFO capacity.

data_in data_in_inst (
  .clk(gmii_rx_clk),      // input wire clk
  .srst(~sys_rst_n),    // input wire srst
  .din(rec_data),      // input wire [31 : 0] din
  .wr_en(rec_en && !rec_update && !data_in_fifo_full),  // input wire wr_en
  .rd_en(en_indata_fifo && pipeline_ce),  // input wire rd_en
  .dout(data_from_fifo),    // output wire [31 : 0] dout
  .full(data_in_fifo_full),    // output wire full
  .empty(data_in_fifo_empty)  // output wire empty
);

scan
#(
    .STATE_WIDTH   (STATE_WIDTH),
    .INDEX_WIDTH   (INDEX_WIDTH),
    .LITERAL_WIDTH (LITERAL_WIDTH)
)
scan_inst (
    .pipeline_ce(pipeline_ce),
    // Clock and reset.
    .clk  (gmii_rx_clk),
    .rst_n(sys_rst_n),

    // Inputs.
    .rec_one_done       (rec_one_done),
    .rec_all_done       (rec_all_done),
    .fifoin_empty       (data_in_fifo_empty),
    .data_in            (data_from_fifo),
    .v_pq_full          (v_pq_full),
    .state_from_stt     (state_from_stt),
    .pointer_lastliteral_state_from_mm   (pointer_lastliteral_state_from_mm),
    .laststate_vaild    (laststate_vaild),

    // Outputs.

    .en_indata_fifo     (en_indata_fifo),
    .enable_to_stt(enable_to_stt),
    .state_to_mm  (state_to_mm),
    .literal_to_mm(literal_to_mm),
    .ptr_to_v_pq  (ptr_to_v_pq),
    .length_to_mm (length_to_mm),
    .last_literal       (last_literal_to_mm),
    .data_vaild_to_mm   (data_vaild_from_scan),
    .is_pointer_to_mm (is_pointer_to_mm),
    .pointer_lastliteral_index_to_mm(pointer_lastliteral_index_to_mm),
    .lastliteral_index_to_mm_vaild       (lastliteral_index_to_mm_vaild),
    .en_v_pq  (en_v_pq),
    .addr_to_stt(addr_to_stt),
    .l_index    (l_index)
);

reme
#(
    .STATE_WIDTH(STATE_WIDTH),
    .LITERAL_WIDTH(LITERAL_WIDTH)
)
reme_inst (
    .sys_clk                    (gmii_rx_clk),

    .pipeline_ce               (pipeline_ce),
    .rst_n                     (sys_rst_n),
    .update_we                 (stt_update_we),
    .update_addr               (stt_update_addr),
    .update_data               (stt_update_data),
    .enable_from_scanning       (enable_to_stt),
    .addr_from_scanning         (addr_to_stt),

    .enable_from_verification   (enable_from_verification),
    .addr_from_verification     (addr_from_verification),

    .state_to_scanning          (state_from_stt),

    .state_to_verification            (state_to_verification)
);

mm #(
    .STATE_WIDTH     (STATE_WIDTH),
    .LITERAL_WIDTH   (LITERAL_WIDTH),
    .DATA_WIDTH      (UNIT_PER_LINE),
    .INDEX_WIDTH     (INDEX_WIDTH),
    .BRAM_ADDR_DEPTH (BRAM_ADDR_DEPTH)
)
mm_inst(
    .pipeline_ce(pipeline_ce),

    .clk                (gmii_rx_clk),
    .rst_n              (sys_rst_n),

    // Scan inputs.
    .length_from_scan            (length_to_mm),
    .is_pointer_to_mm            (is_pointer_to_mm),
    .data_vaild_from_scan        (data_vaild_from_scan),
    .literal_from_scan           (literal_to_mm),
    .state_from_scan             (state_to_mm),
    .last_state_index            (pointer_lastliteral_index_to_mm),
    .lastliteral_index_to_mm_vaild (lastliteral_index_to_mm_vaild),
    .last_literal                (last_literal_to_mm),

    // Verification inputs.
    .ptr_from_v                  (ptr_to_mm),
    .v_ptr_valid                 (rd_to_mm),
    .states_from_v               (states_to_mm),
    .literals_from_v             (literals_to_mm),
    .v_success                   (v_success),
    .v_continue                  (v_continue),
    .v_first                     (v_first),

    // Tracker inputs.
    .tracker_addr                 (addr_to_mm),
    .tracker_addr_valid          (en_read_to_mm),

    // Verification responses.
    .v_literals_cache            (literals_from_mm),
    .v_states_cache              (states_from_mm),
    .before_ptr_state_to_v       (before_ptr_state),
    .v_enable                    (data_vaild_from_mm),

    // Tracker responses.
    .states_to_tracker           (t_states_from_mm),
    .data_vaild_to_tracker       (data_vaild_to_tracker),
    .mm_end                      (mm_end),

    // Scan responses.
    .last_state                  (pointer_lastliteral_state_from_mm),
    .laststate_vaild             (laststate_vaild)
);

pointer_queue
#(
	.STATE_WIDTH     (STATE_WIDTH),
    .INDEX_WIDTH    (INDEX_WIDTH)
)
pointer_queue_inst (
	.sys_clk         (gmii_rx_clk),
	.sys_rst_n       (~sys_rst_n),
	.en_read         (en_read && pipeline_ce),
	.en_write        (en_v_pq && pipeline_ce),
	.data_from_scan  (ptr_to_v_pq),

	.data_to_v       (data_to_v),
	.full            (v_pq_full),
	.empty           (pq_empty)
);

verification#(
    .STATE_WIDTH    (STATE_WIDTH),
    .UNIT_PER_LINE (UNIT_PER_LINE),
    .INDEX_WIDTH   (INDEX_WIDTH),
    .LITERAL_WIDTH (LITERAL_WIDTH)
)
verification_inst(
    .pipeline_ce(pipeline_ce),
.clk                (gmii_rx_clk),
    .rst_n              (sys_rst_n),

    .fifo_empty         (data_in_fifo_empty),

    .v_pq_empty         (pq_empty),
    .ptr_from_vpq        (data_to_v),    //ptr_from_vpq

    .state_from_stt     (state_to_verification),

    .literals_from_mm   (literals_from_mm),
    .states_from_mm     (states_from_mm),
    .before_ptr_state   (before_ptr_state),
    .data_vaild_from_mm (data_vaild_from_mm),

    .rd_v_pq            (en_read),

    .enable_stt         (enable_from_verification),
    .addr_to_stt        (addr_from_verification),

    .ptr_to_mm          (ptr_to_mm),
    .states_to_mm       (states_to_mm),
    .rd_to_mm           (rd_to_mm),
    .literals_to_mm     (literals_to_mm),
    .v_success          (v_success),
    .v_continue         (v_continue),
    .v_first            (v_first),

    .v_index_to_tracker (v_index_to_tracker),
    .verification_end   (verification_end)
);

tracker#(
    .STATE_WIDTH   (STATE_WIDTH),
    .UNIT_PER_LINE (UNIT_PER_LINE),
    .INDEX_WIDTH   (INDEX_WIDTH),
    .LITERAL_WIDTH (LITERAL_WIDTH)
)
tracker_inst(
    .pipeline_ce(pipeline_ce),
.clk                       (gmii_rx_clk),
    .rst_n                     (sys_rst_n),
    .v_index                   (v_index_to_tracker),
    .v_success                 (v_success),
    .v_continue                (v_continue),
    .t_states_from_mm          (t_states_from_mm),        // Two-row data window.
    .t_data_vaild_from_mm      (data_vaild_to_tracker),
    .mm_end                    (mm_end),
    .verification_end          (verification_end),
    .datain_empty              (data_in_fifo_empty),
    .l_index                   (l_index),
    .t_pq_empty                (pq_empty),

    .collect_index_and_states  (collect_index_and_states),
    .en_write_to_fifo          (en_write_to_fifo),
    .en_read_to_mm             (en_read_to_mm),
    .addr_to_mm                (addr_to_mm),

    .udp_tx_num                (udp_tx_num),
    .start_en                  (start_en)
    );
// Pause result production while allowing an active Ethernet transmission to drain.

data_out data_out_inst (
  .clk(gmii_rx_clk),      // input wire clk
  .srst(~sys_rst_n ),    // input wire srst
  .din(collect_index_and_states),      // input wire [31 : 0] din
  .wr_en(en_write_to_fifo && pipeline_ce),  // input wire wr_en
  .rd_en(en_read_fido),  // input wire rd_en
  .dout(outdata),    // output wire [31 : 0] dout
  .full(),    // output wire full
  .empty()  // output wire empty
);

// Ethernet result transmitter.
udp_tx
   #(
    .BOARD_MAC       (BOARD_MAC ),
    .BOARD_IP        (BOARD_IP  ),
    .DES_MAC         (DES_MAC   ),
    .DES_IP          (DES_IP    )
    )
   u_udp_tx(
    .clk             (gmii_tx_clk),
    .rst_n           (sys_rst_n  ),
    .tx_start_en     (tx_start_held),
    .tx_data         (outdata    ),
    .tx_byte_num     (udp_tx_num),
    .crc_data        (crc_data   ),
    .crc_next        (crc_next[31:24]),
    .tx_done         (udp_tx_done    ),
    .tx_req          (en_read_fido   ),
    .gmii_tx_en      (gmii_tx_en ),
    .gmii_txd        (gmii_txd   ),
    .crc_en          (crc_en     ),
    .crc_clr         (crc_clr    )
    );

// Ethernet transmit CRC generator.
crc32_d8   u_crc32_d8(
    .clk             (gmii_tx_clk),
    .rst_n           (sys_rst_n  ),
    .data            (crc_d8     ),
    .crc_en          (crc_en     ),
    .crc_clr         (crc_clr    ),
    .crc_data        (crc_data   ),
    .crc_next        (crc_next   )
    );

endmodule

