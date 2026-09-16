// FIFO wrapper for verification pointer descriptors.
// Each entry contains a global position, an eight-bit length, and a 16-bit
// backward distance. sys_rst_n connects directly to the IP's active-high srst;
// the top level supplies the inverted system reset and gates accesses on pause.

module pointer_queue
#(
	parameter STATE_WIDTH = 11,
    parameter INDEX_WIDTH = 32
	)
	(
	input wire      										sys_clk,
	input wire 												sys_rst_n,
	input wire 												en_read,
	input wire 												en_write,
	input wire 	[INDEX_WIDTH + 24 - 1:0] 		data_from_scan,

	output wire [INDEX_WIDTH + 24 - 1:0]		    data_to_v,
	output wire full,
	output wire empty
);

pq_fifo pq_fifo_inst (
  .clk(sys_clk),                  // input wire clk
  .srst(sys_rst_n),                // input wire srst
  .din(data_from_scan),                  // input wire [42 : 0] din
  .wr_en(en_write),              // input wire wr_en
  .rd_en(en_read),              // input wire rd_en
  .dout(data_to_v),                // output wire [42 : 0] dout
  .full(full),                // output wire full
  .empty(empty)              // output wire empty
);

endmodule
