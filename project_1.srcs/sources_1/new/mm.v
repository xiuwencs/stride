// Literal/state memory manager shared by scan, verification, and tracker.
// Two banks each store literals, reference states, and destination states.
// Scan assembles rows and supplies final-pointer-state reads on port A;
// verification writes corrected windows and tracker reads results on port B.
// The s1/s2 and v1/v2 request groups are arbitrated before the physical ports.
// Both state machines and physical BRAM enables hold during a pipeline pause.

module mm #(
    parameter STATE_WIDTH   = 10,  // State width, including the accepting-state flag.
    parameter LITERAL_WIDTH = 7,   // Literal width in bits.
    parameter DATA_WIDTH = 16,      // Number of literals or states in one BRAM row.
    parameter INDEX_WIDTH = 15,
    parameter BRAM_ADDR_DEPTH = 10
)(

    input wire pipeline_ce, // Freeze all pipeline state when low.
    input  wire                     clk,     // Module clock.
    input  wire                     rst_n,   // Active-low asynchronous reset.
// Scan inputs: append literals, reserve pointer regions, and request final states.

    input wire [7:0]                length_from_scan,       // Pointer length from the scan stage.
    input wire                      is_pointer_to_mm,       // Selects pointer handling instead of literal handling in MM.
    input wire                      data_vaild_from_scan,   // Scan item valid for MM.
    input wire [LITERAL_WIDTH-1:0]  literal_from_scan,      // Literal to append to the scan cache.
    input wire [STATE_WIDTH-1:0]    state_from_scan,        // State associated with the scan literal.
    input wire [INDEX_WIDTH - 1:0]  last_state_index,       // Global index of the final referenced state requested by scan.
    input wire                      lastliteral_index_to_mm_vaild,  // Valid request for the final referenced state.
    input wire                      last_literal,          // Signals the final scan item so MM can flush a partial row.
// Verification requests and corrected data returned for writeback.

    input wire [INDEX_WIDTH  + 24 - 1:0]   ptr_from_v,             // Verification descriptor: global index, pointer length, and distance.
    input wire                      v_ptr_valid,            // Valid verification request.
    input wire [2*DATA_WIDTH*STATE_WIDTH-1:0] states_from_v,    // Corrected states returned by verification.
    input wire [2*DATA_WIDTH*LITERAL_WIDTH-1:0] literals_from_v, // Literal block returned by verification.
    input wire                      v_success,              // Verification has converged to a stored state.
    input wire                      v_continue,             // Verification requires another block of data.
    input wire                      v_first,                // Selects first-block handling for verification writeback.
// Tracker requests for completed destination-state windows.

    input wire [INDEX_WIDTH - 1:0]  tracker_addr,           // Global position of the state window requested by tracker.
    input wire                      tracker_addr_valid,     // Tracker read request valid.
// Responses to verification.

    output reg [2*DATA_WIDTH*LITERAL_WIDTH-1:0] v_literals_cache,  // Two-row literal window supplied to verification.
    output reg [2*DATA_WIDTH*STATE_WIDTH-1:0]   v_states_cache,    // Two-row state window supplied to verification.
    output reg [STATE_WIDTH-1:0]                before_ptr_state_to_v,
    output reg                                  v_enable,          // MM response valid for verification.
// Responses to tracker.

    output reg [2*DATA_WIDTH*STATE_WIDTH-1:0]  states_to_tracker, // Two-row state window returned to tracker.
    output reg                                 data_vaild_to_tracker,
    output reg                                 mm_end,       // Scan-side buffering and final-row flush have completed.
// Final referenced-state response to scan.

    output reg [STATE_WIDTH-1:0]    last_state,             // Final referenced state returned to scan.
    output reg                      laststate_vaild
);
// Reference and continuation read sequencer states.

    localparam
        IDLE               = 4'd0,
        V_CALCUATE_ADDRESS = 4'd1,
        WAIT_FULL_BRAM     = 4'd2,
        FULL_BRAM          = 4'd3,
        WAIT               = 4'd4,
        RECIEVE_DATA       = 4'd5,
        COPY_DATA          = 4'd6,
        C_CALCUATE_ADDRESS = 4'd7,
        C_WAIT_FULL_BRAM   = 4'd8,
        C_FULL_BRAM        = 4'd9,
        C_WAIT             = 4'd10,
        C_RECIEVE_DATA     = 4'd11;
// BRAM read data from the two banks.

    wire [DATA_WIDTH*STATE_WIDTH-1:0]         states_from_bram0;  		// Bank 0 states read data.
    wire [DATA_WIDTH*STATE_WIDTH-1:0]         states_from_bram1;  		// Bank 1 states read data.
    wire [DATA_WIDTH*STATE_WIDTH-1:0]         cp_states_from_bram0; 	// Bank 0 destination states read data.
    wire [DATA_WIDTH*STATE_WIDTH-1:0]         cp_states_from_bram1; 	// Bank 1 destination states read data.
    wire [DATA_WIDTH*LITERAL_WIDTH-1:0]       literals_from_bram0; 		// Bank 0 literals read data.
    wire [DATA_WIDTH*LITERAL_WIDTH-1:0]       literals_from_bram1; 		// Bank 1 literals read data.

    wire [DATA_WIDTH*STATE_WIDTH-1:0]         s_states_from_bram0;  	// Bank 0 states read data.
    wire [DATA_WIDTH*STATE_WIDTH-1:0]         s_states_from_bram1;  	// Bank 1 states read data.
    wire [DATA_WIDTH*STATE_WIDTH-1:0]         s_cp_states_from_bram0;  	// Bank 0 destination states read data.
    wire [DATA_WIDTH*STATE_WIDTH-1:0]         s_cp_states_from_bram1;  	// Bank 1 destination states read data.
    wire [DATA_WIDTH*LITERAL_WIDTH-1:0]       s_literals_from_bram0; 	// Bank 0 literals read data.
    wire [DATA_WIDTH*LITERAL_WIDTH-1:0]       s_literals_from_bram1; 	// Bank 1 literals read data.
// Scan-side row write data.

    reg [DATA_WIDTH*LITERAL_WIDTH-1:0]     s_literals_to_bram0; 	// Bank 0 literals write data.
    reg [DATA_WIDTH*LITERAL_WIDTH-1:0]     s_literals_to_bram1; 	// Bank 1 literals write data.
    reg [DATA_WIDTH*STATE_WIDTH-1:0]       s_states_to_bram0;   	// Bank 0 states write data.
    reg [DATA_WIDTH*STATE_WIDTH-1:0]       s_states_to_bram1;   	// Bank 1 states write data.
    reg [DATA_WIDTH*STATE_WIDTH-1:0]       s_cp_states_to_bram0; 	// Bank 0 destination states write data.
    reg [DATA_WIDTH*STATE_WIDTH-1:0]       s_cp_states_to_bram1; 	// Bank 1 destination states write data.
// Verification writeback data.

    reg [DATA_WIDTH*LITERAL_WIDTH-1:0]     v_literals_to_bram0; 	// Bank 0 literals write data.
    reg [DATA_WIDTH*LITERAL_WIDTH-1:0]     v_literals_to_bram1; 	// Bank 1 literals write data.
    reg [DATA_WIDTH*STATE_WIDTH-1:0]       v_states_to_bram0;   	// Bank 0 states write data.
    reg [DATA_WIDTH*STATE_WIDTH-1:0]       v_states_to_bram1;   	// Bank 1 states write data.
    reg [DATA_WIDTH*STATE_WIDTH-1:0]       v_cp_states_to_bram0; 	// Bank 0 destination states write data.
    reg [DATA_WIDTH*STATE_WIDTH-1:0]       v_cp_states_to_bram1; 	// Bank 1 destination states write data.
// Port arbitration: s1 writes vs. s2 reads on A; v1 writes vs. v2 reads on B.

    reg                                    flag1;                // Selects scan-cache writes over final-state reads on BRAM port A.
    reg                                    flag2;                // Selects verification writeback over tracker reads on BRAM port B.
// Physical scan-side BRAM control after arbitration.

    reg                                    s_state_bram0_we;     	// Scan port: bank 0 state write enable.
    reg                                    s_state_bram1_we;     	// Scan port: bank 1 state write enable.
    reg                                    s_state_enable_bram0; 	// Scan port: bank 0 state port enable.
    reg                                    s_state_enable_bram1; 	// Scan port: bank 1 state port enable.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s_state_bram0_addr;   	// Scan port: bank 0 state row address.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s_state_bram1_addr;   	// Scan port: bank 1 state row address.

    reg                                    s_cp_state_bram0_we;  	// Scan port: bank 0 destination state write enable.
    reg                                    s_cp_state_bram1_we;  	// Scan port: bank 1 destination state write enable.
    reg                                    s_cp_state_enable_bram0; // Scan port: bank 0 destination state port enable.
    reg                                    s_cp_state_enable_bram1; // Scan port: bank 1 destination state port enable.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s_cp_state_bram0_addr; 	// Scan port: bank 0 destination state row address.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s_cp_state_bram1_addr; 	// Scan port: bank 1 destination state row address.

    reg                                    s_literal_bram0_we;   	// Scan port: bank 0 literal write enable.
    reg                                    s_literal_bram1_we;   	// Scan port: bank 1 literal write enable.
    reg                                    s_literal_enable_bram0; 	// Scan port: bank 0 literal port enable.
    reg                                    s_literal_enable_bram1; 	// Scan port: bank 1 literal port enable.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s_literal_bram0_addr; 	// Scan port: bank 0 literal row address.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s_literal_bram1_addr; 	// Scan port: bank 1 literal row address.
// Physical verification/tracker BRAM control after arbitration.

    reg                                    v_state_bram0_we;     // Verification/tracker port: bank 0 state write enable.
    reg                                    v_state_bram1_we;     // Verification/tracker port: bank 1 state write enable.
    reg                                    v_state_enable_bram0; // Verification/tracker port: bank 0 state port enable.
    reg                                    v_state_enable_bram1; // Verification/tracker port: bank 1 state port enable.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v_state_bram0_addr;   // Verification/tracker port: bank 0 state row address.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v_state_bram1_addr;   // Verification/tracker port: bank 1 state row address.

    reg                                    v_cp_state_bram0_we;  // Verification/tracker port: bank 0 destination state write enable.
    reg                                    v_cp_state_bram1_we;  // Verification/tracker port: bank 1 destination state write enable.
    reg                                    v_cp_state_enable_bram0; // Verification/tracker port: bank 0 destination state port enable.
    reg                                    v_cp_state_enable_bram1; // Verification/tracker port: bank 1 destination state port enable.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v_cp_state_bram0_addr; // Verification/tracker port: bank 0 destination state row address.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v_cp_state_bram1_addr; // Verification/tracker port: bank 1 destination state row address.

    reg                                    v_literal_bram0_we;   // Verification/tracker port: bank 0 literal write enable.
    reg                                    v_literal_bram1_we;   // Verification/tracker port: bank 1 literal write enable.
    reg                                    v_literal_enable_bram0; // Verification/tracker port: bank 0 literal port enable.
    reg                                    v_literal_enable_bram1; // Verification/tracker port: bank 1 literal port enable.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v_literal_bram0_addr; // Verification/tracker port: bank 0 literal row address.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v_literal_bram1_addr; // Verification/tracker port: bank 1 literal row address.
// Request group s1: scan-cache row writes.

    reg                                    s1_state_bram0_we;     // Scan writes: bank 0 state write enable.
    reg                                    s1_state_bram1_we;     // Scan writes: bank 1 state write enable.
    reg                                    s1_state_enable_bram0; // Scan writes: bank 0 state port enable.
    reg                                    s1_state_enable_bram1; // Scan writes: bank 1 state port enable.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s1_state_bram0_addr;   // Scan writes: bank 0 state row address.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s1_state_bram1_addr;   // Scan writes: bank 1 state row address.

    reg                                    s1_cp_state_bram0_we;  // Scan writes: bank 0 destination state write enable.
    reg                                    s1_cp_state_bram1_we;  // Scan writes: bank 1 destination state write enable.
    reg                                    s1_cp_state_enable_bram0; // Scan writes: bank 0 destination state port enable.
    reg                                    s1_cp_state_enable_bram1; // Scan writes: bank 1 destination state port enable.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s1_cp_state_bram0_addr; // Scan writes: bank 0 destination state row address.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s1_cp_state_bram1_addr; // Scan writes: bank 1 destination state row address.
// Request group v1: corrected verification data writeback.

    reg                                    v1_state_bram0_we;     // Verification writeback: bank 0 state write enable.
    reg                                    v1_state_bram1_we;     // Verification writeback: bank 1 state write enable.
    reg                                    v1_state_enable_bram0; // Verification writeback: bank 0 state port enable.
    reg                                    v1_state_enable_bram1; // Verification writeback: bank 1 state port enable.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v1_state_bram0_addr;
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v1_state_bram1_addr;

    reg                                    v1_cp_state_bram0_we;  // Verification writeback: bank 0 destination state write enable.
    reg                                    v1_cp_state_bram1_we;  // Verification writeback: bank 1 destination state write enable.
    reg                                    v1_cp_state_enable_bram0; // Verification writeback: bank 0 destination state port enable.
    reg                                    v1_cp_state_enable_bram1; // Verification writeback: bank 1 destination state port enable.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v1_cp_state_bram0_addr;
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v1_cp_state_bram1_addr;

    reg                                    v1_literal_bram0_we;   // Verification writeback: bank 0 literal write enable.
    reg                                    v1_literal_bram1_we;   // Verification writeback: bank 1 literal write enable.
    reg                                    v1_literal_enable_bram0; // Verification writeback: bank 0 literal port enable.
    reg                                    v1_literal_enable_bram1; // Verification writeback: bank 1 literal port enable.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v1_literal_bram0_addr;
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v1_literal_bram1_addr;
// Request group s2: final referenced-state reads for scan.

    reg                                    s2_state_bram0_we;     // Final-state reads: bank 0 state write enable.
    reg                                    s2_state_bram1_we;     // Final-state reads: bank 1 state write enable.
    reg                                    s2_state_enable_bram0; // Final-state reads: bank 0 state port enable.
    reg                                    s2_state_enable_bram1; // Final-state reads: bank 1 state port enable.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s2_state_bram0_addr;   // Final-state reads: bank 0 state row address.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s2_state_bram1_addr;   // Final-state reads: bank 1 state row address.

    reg                                    s2_cp_state_bram0_we;  // Final-state reads: bank 0 destination state write enable.
    reg                                    s2_cp_state_bram1_we;  // Final-state reads: bank 1 destination state write enable.
    reg                                    s2_cp_state_enable_bram0; // Final-state reads: bank 0 destination state port enable.
    reg                                    s2_cp_state_enable_bram1; // Final-state reads: bank 1 destination state port enable.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s2_cp_state_bram0_addr; // Final-state reads: bank 0 destination state row address.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s2_cp_state_bram1_addr; // Final-state reads: bank 1 destination state row address.
// Request group v2: tracker reads and verification source reads.

    reg                                    v2_state_bram0_we;     // Tracker reads: bank 0 state write enable.
    reg                                    v2_state_bram1_we;     // Tracker reads: bank 1 state write enable.
    reg                                    v2_state_enable_bram0; // Tracker reads: bank 0 state port enable.
    reg                                    v2_state_enable_bram1; // Tracker reads: bank 1 state port enable.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v2_state_bram0_addr;
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v2_state_bram1_addr;

    reg                                    v2_cp_state_bram0_we;  // Tracker reads: bank 0 destination state write enable.
    reg                                    v2_cp_state_bram1_we;  // Tracker reads: bank 1 destination state write enable.
    reg                                    v2_cp_state_enable_bram0; // Tracker reads: bank 0 destination state port enable.
    reg                                    v2_cp_state_enable_bram1; // Tracker reads: bank 1 destination state port enable.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v2_cp_state_bram0_addr;
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v2_cp_state_bram1_addr;

    reg                                    v2_literal_bram0_we;   // Tracker reads: bank 0 literal write enable.
    reg                                    v2_literal_bram1_we;   // Tracker reads: bank 1 literal write enable.
    reg                                    v2_literal_enable_bram0; // Tracker reads: bank 0 literal port enable.
    reg                                    v2_literal_enable_bram1; // Tracker reads: bank 1 literal port enable.
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v2_literal_bram0_addr;
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v2_literal_bram1_addr;

    reg [2*DATA_WIDTH*LITERAL_WIDTH-1:0]     s_literals_cache;   	// Two-row scan literal cache.
    reg [2*DATA_WIDTH*STATE_WIDTH-1:0]       s_states_cache;      	// Two-row scan state cache.
    reg [2*DATA_WIDTH*LITERAL_WIDTH-1:0]     literals_block;
    reg [2*DATA_WIDTH*STATE_WIDTH-1:0]       states_block;
    reg [2*DATA_WIDTH*LITERAL_WIDTH-1:0]     tmp_literals_block;
    reg [2*DATA_WIDTH*STATE_WIDTH-1:0]       tmp_states_block;
    reg [2*DATA_WIDTH*LITERAL_WIDTH-1:0]     t_literals_block;
    reg [2*DATA_WIDTH*STATE_WIDTH-1:0]       t_states_block;

    reg [STATE_WIDTH - 1 : 0] current_state, next_state;    // Current FSM state.
    reg [INDEX_WIDTH - 1:0] s_cache_literal_index;
    reg [INDEX_WIDTH - 1:0] s_cache_state_index;
    reg [14:0] copy_addr;                    // Source position of the referenced data.
    reg [14:0] write_back_addr;              // Destination position for verification writeback.
    reg [1:0] last_state_step;               // Sequencer for the scan-side final-state read.
    reg [1:0] tracker_step;                  // Sequencer for tracker reads.
    reg       write_back_step;               // Sequencer for verification writeback.
    reg [7:0] write_back_len;                // Length of the current writeback region.
    reg [INDEX_WIDTH - 1:0] l_index;         // Global decoded-stream position.
    reg [7:0]  ptr_length;      // Pointer length in literals.
    reg [15:0] ptr_distance;   	// Backward pointer distance in literals.
    reg [31:0] lit_and_st_data_write_cnt;   // Count of BRAM rows made available by scan.
    reg [5:0]  write_lit_and_st_cnt;   		// Position within the row currently being assembled.
    reg        write_lit_and_st_flag;

    reg                    is_pointer_delay;
    reg                    write_back_end;
    reg                    bram_flag ;
    reg                    is_pointer_to_mm_reg;
    reg                    mm_end1;
    reg                    tracker_addr_valid_1;
    reg                    pointer_deal;
    reg                    ban_continue_write;
    reg                    lastliteral_index_to_mm_vaild_reg;
    reg  [INDEX_WIDTH - 1:0]  before_ptr_state_index;

    reg   [15:0]    test;

    /* *
      */

    wire [2*DATA_WIDTH*LITERAL_WIDTH-1:0] mask_literal_head;
    wire [2*DATA_WIDTH*STATE_WIDTH-1:0]  mask_state_head;
    wire [2*DATA_WIDTH*LITERAL_WIDTH-1:0] mask_literal_end;
    wire [2*DATA_WIDTH*STATE_WIDTH-1:0]  mask_state_end;
// Masks clear the portions of a pointer reservation that wrap across the two-row cache.

    assign mask_literal_head = (({2*DATA_WIDTH*LITERAL_WIDTH{1'b1}}) << (((s_cache_literal_index % (2*DATA_WIDTH) + length_from_scan) - 6'd32) * LITERAL_WIDTH));
    assign mask_state_head  = (({2*DATA_WIDTH*STATE_WIDTH{1'b1}})  << (((s_cache_literal_index % (2*DATA_WIDTH) + length_from_scan) - 6'd32) * STATE_WIDTH));

    assign mask_literal_end = ~({(2*DATA_WIDTH*LITERAL_WIDTH){1'b1}} << ((s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH));
    assign mask_state_end = ~({(2*DATA_WIDTH*STATE_WIDTH){1'b1}} << ((s_cache_literal_index % (2*DATA_WIDTH)) * STATE_WIDTH));

    // Scan cache and row commits. Literals append their STT state; pointer regions
    // reserve space for verification. Flush partial rows at end of input.
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin

            s_literals_cache <= 0;
            s_states_cache <= 0;
            s_cache_literal_index <= 0;
            s_cache_state_index <= 0;

            s_literals_to_bram0 <= 0;
            s_literals_to_bram1 <= 0;
            s_states_to_bram0 <= 0;
            s_states_to_bram1 <= 0;
            s_cp_states_to_bram0 <= 0;
            s_cp_states_to_bram1 <= 0;

            flag1 <= 0;

            s_literal_enable_bram0 <= 0;
            s_literal_enable_bram1 <= 0;
            s_literal_bram0_we <= 0;
            s_literal_bram1_we <= 0;
            s_literal_bram0_addr <= 0;
            s_literal_bram1_addr <= 0;

            s1_state_enable_bram0 <= 0;
            s1_state_enable_bram1 <= 0;
            s1_state_bram0_we <= 0;
            s1_state_bram1_we <= 0;
            s1_state_bram0_addr <= 0;
            s1_state_bram1_addr <= 0;

            s1_cp_state_enable_bram0 <= 0;
            s1_cp_state_enable_bram1 <= 0;
            s1_cp_state_bram0_we <= 0;
            s1_cp_state_bram1_we <= 0;
            s1_cp_state_bram0_addr <= 0;
            s1_cp_state_bram1_addr <= 0;
            write_lit_and_st_cnt <= 0;
            write_lit_and_st_flag <=0;

            is_pointer_delay <= 0;
            lit_and_st_data_write_cnt <= 0;
            is_pointer_to_mm_reg <= 0;
            ban_continue_write <= 0;
            mm_end <= 0;
            mm_end1 <= 0;
            pointer_deal <= 0;
        end

        else if (pipeline_ce) begin
            s_literal_enable_bram0 <= 0;
            s_literal_bram0_we <= 0;
            s1_state_enable_bram0 <= 0;
            s1_state_bram0_we <= 0;

            s_literal_enable_bram1 <= 0;
            s_literal_bram1_we <= 0;
            s1_state_enable_bram1 <= 0;
            s1_state_bram1_we <= 0;

            s1_cp_state_enable_bram0 <= 0;
            s1_cp_state_bram0_we <= 0;
            s1_cp_state_enable_bram1 <= 0;
            s1_cp_state_bram1_we <= 0;
            is_pointer_to_mm_reg <= 0;

            flag1 <= 0;

            if(data_vaild_from_scan)begin
                if (!pointer_deal) begin
                    if(is_pointer_to_mm)
                        pointer_deal <= 1'b1;

                    if(is_pointer_delay)
                        is_pointer_delay <= 1'b0;
                    else begin
                    s_cache_literal_index <= s_cache_literal_index + 1;

                    s_literals_cache[((s_cache_literal_index % (2*DATA_WIDTH)) + 1) * LITERAL_WIDTH - 1 -: LITERAL_WIDTH] <= literal_from_scan;

                    s_cache_state_index <= s_cache_state_index + 1;

                    s_states_cache[((s_cache_state_index % (2*DATA_WIDTH)) + 1) * STATE_WIDTH - 1 -: STATE_WIDTH] <= state_from_scan;

                        if(write_lit_and_st_cnt < 6'd32)begin
                            write_lit_and_st_cnt <= write_lit_and_st_cnt + 6'd1;
                        end
                        else begin
                            write_lit_and_st_cnt <= write_lit_and_st_cnt + 6'd1 - 6'd32;
                            ban_continue_write <= 1'd0;
                        end
                    end
                end
                else begin

                    //s_literals_cache[s_cache_literal_index % (2*DATA_WIDTH) * LITERAL_WIDTH +: length_from_scan * LITERAL_WIDTH] <= (length_from_scan * LITERAL_WIDTH)'b0;
                    //s_states_cache[((s_cache_state_index % (2*DATA_WIDTH)) + length_from_scan + 1) * STATE_WIDTH - 1 -: (length_from_scan + 1) * STATE_WIDTH] <= {(length_from_scan * STATE_WIDTH)'b0 , state_from_scan};
                    pointer_deal <= 1'b0;
                    case (length_from_scan)
                        8'd3: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 3 * LITERAL_WIDTH] <=  {(3 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH +: 3 * STATE_WIDTH] <= {{(3 * STATE_WIDTH){1'b0}}};
                            end
                            else begin
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd4: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 4 * LITERAL_WIDTH] <= {(4 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH +: 4 * STATE_WIDTH] <= {{(4 * STATE_WIDTH){1'b0}}};
                            end
                            else begin
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd5: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 5 * LITERAL_WIDTH] <= {(5 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH +: 5 * STATE_WIDTH] <= {{(5 * STATE_WIDTH){1'b0}}};
                            end
                            else begin
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd6: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 6 * LITERAL_WIDTH] <= {(6 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH +: 6 * STATE_WIDTH] <= {{(6 * STATE_WIDTH){1'b0}}};
                            end
                            else begin
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd7: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH))* LITERAL_WIDTH +: 7 * LITERAL_WIDTH] <= {(7 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH))* STATE_WIDTH +: 7 * STATE_WIDTH] <= {{(7 * STATE_WIDTH){1'b0}}};
                            end
                            else begin
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd8: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 8 * LITERAL_WIDTH] <= {(8 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH +: 8 * STATE_WIDTH] <= {{(8 * STATE_WIDTH){1'b0}}};
                            end
                            else begin
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd9: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 9 * LITERAL_WIDTH] <= {(9 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH +: 9 * STATE_WIDTH] <= {{(9 * STATE_WIDTH){1'b0}}};
                            end
                            else begin
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd10: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 10 * LITERAL_WIDTH] <= {(10 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH +: 10 * STATE_WIDTH] <= {{(10 * STATE_WIDTH){1'b0}}};
                            end
                            else begin
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd11: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 11 * LITERAL_WIDTH] <= {(11 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH +: 11 * STATE_WIDTH] <= {{(11 * STATE_WIDTH){1'b0}}};
                            end
                            else begin
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd12: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 12 * LITERAL_WIDTH] <= {(12 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH +: 12 * STATE_WIDTH] <= {{(12 * STATE_WIDTH){1'b0}}};
                            end
                            else begin
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd13: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 13 * LITERAL_WIDTH] <= {(13 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH +: 13 * STATE_WIDTH] <= {{(13 * STATE_WIDTH){1'b0}}};
                            end
                            else begin
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd14: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 14 * LITERAL_WIDTH] <= {(14 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH +: 14 * STATE_WIDTH] <= {{(14 * STATE_WIDTH){1'b0}}};
                            end
                            else begin
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd15: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 15 * LITERAL_WIDTH] <= {(15 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH +: 15 * STATE_WIDTH] <= {{(15 * STATE_WIDTH){1'b0}}};
                            end
                            else begin
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd16: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 16 * LITERAL_WIDTH] <= {(16 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH +: 16 * STATE_WIDTH] <= {{(16 * STATE_WIDTH){1'b0}}};
                            end
                            else begin
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        default : ;
                    endcase
                    s_cache_literal_index <= s_cache_literal_index + length_from_scan;
                    s_cache_state_index <= s_cache_state_index + length_from_scan;

                    if(write_lit_and_st_cnt < 6'd32)begin
                        write_lit_and_st_cnt <= write_lit_and_st_cnt + length_from_scan;
                    end
                    else begin
                        write_lit_and_st_cnt <= write_lit_and_st_cnt + length_from_scan - 6'd32;
                        ban_continue_write <= 1'd0;
                    end

                    is_pointer_delay <= 1'b1;
                    is_pointer_to_mm_reg <= 1'b1;
                end
            end

            if(write_lit_and_st_cnt >= 6'd16 && !write_lit_and_st_flag && !ban_continue_write)begin

                flag1 <= 1;
                ban_continue_write <= 1'd1;
                lit_and_st_data_write_cnt <= lit_and_st_data_write_cnt + 32'd1;
                write_lit_and_st_flag <= 1'b1;
                s_literal_enable_bram0 <= 1;
                s_literal_bram0_we <= 1;
                s_literal_bram0_addr <= s_cache_literal_index[INDEX_WIDTH - 1:5];
                s_literals_to_bram0 <= s_literals_cache[DATA_WIDTH * LITERAL_WIDTH - 1:0];

                s1_state_enable_bram0 <= 1;
                s1_state_bram0_we <= 1;
                s1_state_bram0_addr <= s_cache_state_index[INDEX_WIDTH - 1:5];
                s_states_to_bram0 <= s_states_cache[DATA_WIDTH * STATE_WIDTH - 1:0];

                s1_cp_state_enable_bram0 <= 1;
                s1_cp_state_bram0_we <= 1;
                s1_cp_state_bram0_addr <= s_cache_state_index[INDEX_WIDTH - 1:5];
                s_cp_states_to_bram0 <= s_states_cache[DATA_WIDTH * STATE_WIDTH - 1:0];
            end

            if(write_lit_and_st_cnt >= 6'd32 && write_lit_and_st_flag)begin
                flag1 <= 1;
                lit_and_st_data_write_cnt <= lit_and_st_data_write_cnt + 32'd1;
                write_lit_and_st_flag <= 1'b0;
                s_literal_enable_bram1 <= 1;
                s_literal_bram1_we <= 1;
                s_literal_bram1_addr <= s_cache_literal_index[INDEX_WIDTH - 1:5] - 10'd1;	///////////////////////////
                s_literals_to_bram1 <= s_literals_cache[2 * DATA_WIDTH * LITERAL_WIDTH - 1 : DATA_WIDTH * LITERAL_WIDTH];

                s1_state_enable_bram1 <= 1;
                s1_state_bram1_we <= 1;
                s1_state_bram1_addr <= s_cache_state_index[INDEX_WIDTH - 1:5] -10'd1;
                s_states_to_bram1 <= s_states_cache[2 * DATA_WIDTH * STATE_WIDTH - 1 : DATA_WIDTH * STATE_WIDTH];

                s1_cp_state_enable_bram1 <= 1;
                s1_cp_state_bram1_we <= 1;
                s1_cp_state_bram1_addr <= s_cache_state_index[INDEX_WIDTH - 1:5] -10'd1;
                s_cp_states_to_bram1 <= s_states_cache[2 * DATA_WIDTH * STATE_WIDTH - 1 : DATA_WIDTH * STATE_WIDTH];

            end

            if(last_literal)begin
                mm_end1 <= 1'd1;
                flag1 <= 1;
                if(!write_lit_and_st_flag)begin
                    s_literal_enable_bram0 <= 1;
                    s_literal_bram0_we <= 1;
                    lit_and_st_data_write_cnt <= lit_and_st_data_write_cnt + 32'd1;
                    s_literal_bram0_addr <= s_cache_literal_index[INDEX_WIDTH - 1:5];

                    s1_state_enable_bram0 <= 1;
                    s1_state_bram0_we <= 1;
                    s1_state_bram0_addr <= s_cache_state_index[INDEX_WIDTH - 1:5];

                    s1_cp_state_enable_bram0 <= 1;
                    s1_cp_state_bram0_we <= 1;
                    s1_cp_state_bram0_addr <= s_cache_state_index[INDEX_WIDTH - 1:5];
                    case(write_lit_and_st_cnt)
                        6'd0:begin
                            s_literals_to_bram0 <= {{(15 * LITERAL_WIDTH){1'b0}}, literal_from_scan};
                            s_states_to_bram0 <= {{(15 * STATE_WIDTH){1'b0}}, state_from_scan};
                            s_cp_states_to_bram0 <= {{(15 * STATE_WIDTH){1'b0}}, state_from_scan};
                        end
                        6'd1:begin
                            s_literals_to_bram0 <= {{(14 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[1 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{(14 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[1 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{(14 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[1 * STATE_WIDTH - 1:0]};
                        end
                        6'd2:begin
                            s_literals_to_bram0 <= {{(13 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[2 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{(13 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[2 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{(13 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[2 * STATE_WIDTH - 1:0]};
                        end
                        6'd3:begin
                            s_literals_to_bram0 <= {{(12 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[3 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{(12 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[3 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{(12 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[3 * STATE_WIDTH - 1:0]};
                        end
                        6'd4:begin
                            s_literals_to_bram0 <= {{(11 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[4 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{(11 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[4 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{(11 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[4 * STATE_WIDTH - 1:0]};
                        end
                        6'd5:begin
                            s_literals_to_bram0 <= {{(10 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[5 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{(10 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[5 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{(10 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[5 * STATE_WIDTH - 1:0]};
                        end
                        6'd6:begin
                            s_literals_to_bram0 <= {{(9 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[6 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{(9 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[6 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{(9 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[6 * STATE_WIDTH - 1:0]};
                        end
                        6'd7:begin
                            s_literals_to_bram0 <= {{(8 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[7 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{(8 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[7 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{(8 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[7 * STATE_WIDTH - 1:0]};
                        end
                        6'd8:begin
                            s_literals_to_bram0 <= {{(7 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[8 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{(7 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[8 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{(7 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[8 * STATE_WIDTH - 1:0]};
                        end
                        6'd9:begin
                            s_literals_to_bram0 <= {{(6 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[9 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{(6 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[9 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{(6 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[9 * STATE_WIDTH - 1:0]};
                        end
                        6'd10:begin
                            s_literals_to_bram0 <= {{(5 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[10 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{(5 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[10 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{(5 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[10 * STATE_WIDTH - 1:0]};
                        end
                        6'd11:begin
                            s_literals_to_bram0 <= {{(4 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[11 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{(4 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[11 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{(4 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[11 * STATE_WIDTH - 1:0]};
                        end
                        6'd12:begin
                            s_literals_to_bram0 <= {{(3 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[12 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{(3 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[12 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{(3 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[12 * STATE_WIDTH - 1:0]};
                        end
                        6'd13:begin
                            s_literals_to_bram0 <= {{(2 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[13 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{(2 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[13 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{(2 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[13 * STATE_WIDTH - 1:0]};
                        end
                        6'd14:begin
                            s_literals_to_bram0 <= {{(1 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[14 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{(1 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[14 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{(1 * STATE_WIDTH){1'b0}}, state_from_scan, s_states_cache[14 * STATE_WIDTH - 1:0]};
                        end
                        6'd15:begin
                            s_literals_to_bram0 <= {literal_from_scan, s_literals_cache[15 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {state_from_scan, s_states_cache[15 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {state_from_scan, s_states_cache[15 * STATE_WIDTH - 1:0]};
                        end
                        default: ;
                    endcase
                end

                else begin
                    s_literal_enable_bram1 <= 1;
                    s_literal_bram1_we <= 1;
                    lit_and_st_data_write_cnt <= lit_and_st_data_write_cnt + 32'd1;
                    s_literal_bram1_addr <= s_cache_literal_index[INDEX_WIDTH - 1:5];

                    s1_state_enable_bram1 <= 1;
                    s1_state_bram1_we <= 1;
                    s1_state_bram1_addr <= s_cache_state_index[INDEX_WIDTH - 1:5];

                    s1_cp_state_enable_bram1 <= 1;
                    s1_cp_state_bram1_we <= 1;
                    s1_cp_state_bram1_addr <= s_cache_state_index[INDEX_WIDTH - 1:5];

                    case(write_lit_and_st_cnt)
                        6'd16:begin
                            s_literals_to_bram1  <= {{(15 * LITERAL_WIDTH){1'b0}}, literal_from_scan};
                            s_states_to_bram1    <= {{(15 * STATE_WIDTH){1'b0}},   state_from_scan};
                            s_cp_states_to_bram1 <= {{(15 * STATE_WIDTH){1'b0}},   state_from_scan};
                        end
                        6'd17:begin
                            s_literals_to_bram1  <= {{(14 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[17 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{(14 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[17 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{(14 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[17 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd18:begin
                            s_literals_to_bram1  <= {{(13 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[18 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{(13 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[18 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{(13 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[18 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd19:begin
                            s_literals_to_bram1  <= {{(12 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[19 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{(12 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[19 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{(12 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[19 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd20:begin
                            s_literals_to_bram1  <= {{(11 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[20 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{(11 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[20 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{(11 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[20 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd21:begin
                            s_literals_to_bram1  <= {{(10 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[21 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{(10 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[21 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{(10 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[21 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd22:begin
                            s_literals_to_bram1  <= {{(9 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[22 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{(9 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[22 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{(9 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[22 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd23:begin
                            s_literals_to_bram1  <= {{(8 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[23 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{(8 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[23 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{(8 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[23 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd24:begin
                            s_literals_to_bram1  <= {{(7 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[24 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{(7 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[24 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{(7 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[24 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd25:begin
                            s_literals_to_bram1  <= {{(6 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[25 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{(6 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[25 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{(6 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[25 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd26:begin
                            s_literals_to_bram1  <= {{(5 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[26 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{(5 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[26 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{(5 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[26 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd27:begin
                            s_literals_to_bram1  <= {{(4 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[27 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{(4 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[27 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{(4 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[27 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd28:begin
                            s_literals_to_bram1  <= {{(3 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[28 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{(3 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[28 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{(3 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[28 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd29:begin
                            s_literals_to_bram1  <= {{(2 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[29 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{(2 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[29 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{(2 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[29 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd30:begin
                            s_literals_to_bram1  <= {{(1 * LITERAL_WIDTH){1'b0}}, literal_from_scan, s_literals_cache[30 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{(1 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[30 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{(1 * STATE_WIDTH){1'b0}},   state_from_scan,     s_states_cache[30 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd31:begin
                            s_literals_to_bram1  <= {literal_from_scan, s_literals_cache[31 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= { state_from_scan,     s_states_cache[31 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {state_from_scan,     s_states_cache[31 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        default: ;
                    endcase
                end
            end

            if(mm_end1)
                mm_end <= 1'd1;
        end
    end

    /* *
      */
//    always @(posedge clk or negedge rst_n) begin
//        if (!rst_n) begin
//            last_state_step <= 0;
//            last_state <= 0;

//            s2_state_enable_bram0 <= 0;
//            s2_state_enable_bram1 <= 0;
//            s2_state_bram0_we <= 0;
//            s2_state_bram1_we <= 0;
//            s2_state_bram0_addr <= 0;
//            s2_state_bram1_addr <= 0;

//            s2_cp_state_enable_bram0 <= 0;
//            s2_cp_state_enable_bram1 <= 0;
//            s2_cp_state_bram0_we <= 0;
//            s2_cp_state_bram1_we <= 0;
//            s2_cp_state_bram0_addr <= 0;
//            s2_cp_state_bram1_addr <= 0;
//            bram_flag <= 0;
//            laststate_vaild <= 1'b0;
//            lastliteral_index_to_mm_vaild_reg <= 1'd0;
//        end
//        else begin
// case(last_state_step)
//                2'd0: begin
// laststate_vaild <= 1'b0;
// if(lastliteral_index_to_mm_vaild || lastliteral_index_to_mm_vaild_reg)begin

//                        lastliteral_index_to_mm_vaild_reg <= 1'd1;
// if(last_state_index[INDEX_WIDTH - 1:5] != s_cache_state_index[INDEX_WIDTH - 1:5]) begin
// bram_flag <= 1'b1;

//                            if(last_state_index[4] == 0) begin

//                                s2_state_enable_bram0 <= 1;
//                                s2_state_bram0_we <= 0;
//                                s2_state_bram0_addr <= last_state_index[INDEX_WIDTH - 1:5];
//                            end
//                            else begin

//                                s2_state_enable_bram1 <= 1;
//                                s2_state_bram1_we <= 0;
//                                s2_state_bram1_addr <= last_state_index[INDEX_WIDTH - 1:5];

//                            end
// if(!flag1) begin
//                                last_state_step <= 2'd1;
//                            end
//                            else begin
//                                last_state_step <= 2'd0;
//                            end
//                        end

//                        else begin

//                            last_state_step <= 2'd2;
//                        end
//                    end
//                end
//                2'd1: begin

//                    last_state_step <= 2'd2;
//                end

//                2'd2: begin

// if(bram_flag) begin
//                        bram_flag <= 1'b0;

// if(last_state_index[4] == 0) begin
//                            last_state <= s_states_from_bram0[(last_state_index % DATA_WIDTH)*STATE_WIDTH +: STATE_WIDTH];
//                            s2_state_enable_bram0 <= 0;
//                            s2_state_bram0_we <= 0;
//                        end

//                            last_state <= s_states_from_bram1[(last_state_index % DATA_WIDTH)*STATE_WIDTH +: STATE_WIDTH];
//                            s2_state_enable_bram1 <= 0;
//                            s2_state_bram1_we <= 0;
//                        end
//                    end
//                    else begin

//                        last_state <= s_states_cache[(last_state_index % (2*DATA_WIDTH))*STATE_WIDTH +: STATE_WIDTH];
//                    end
// laststate_vaild <= 1'b1;
// lastliteral_index_to_mm_vaild_reg <= 1'd0;
// last_state_step <= 2'd0;
//                end

//                default: last_state_step <= 2'd0;
//            endcase
//        end
//    end
    // Resolve the final referenced state requested by scan. Wait for port A,
    // select the appropriate bank, then return the registered read response.
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            last_state_step <= 0;
            last_state <= 0;
            s2_state_enable_bram0 <= 0;
            s2_state_enable_bram1 <= 0;
            s2_state_bram0_we <= 0;
            s2_state_bram1_we <= 0;
            s2_state_bram0_addr <= 0;
            s2_state_bram1_addr <= 0;
            s2_cp_state_enable_bram0 <= 0;
            s2_cp_state_enable_bram1 <= 0;
            s2_cp_state_bram0_we <= 0;
            s2_cp_state_bram1_we <= 0;
            s2_cp_state_bram0_addr <= 0;
            s2_cp_state_bram1_addr <= 0;
            bram_flag <= 0;
            laststate_vaild <= 1'b0;
            lastliteral_index_to_mm_vaild_reg <= 1'd0;
        end
        else if (pipeline_ce) begin

            s2_state_enable_bram0 <= 0;
            s2_state_enable_bram1 <= 0;

            case(last_state_step)
                2'd0: begin
                    laststate_vaild <= 1'b0;
                    if(lastliteral_index_to_mm_vaild || lastliteral_index_to_mm_vaild_reg)begin

                        if(last_state_index[INDEX_WIDTH - 1:5] == s_cache_state_index[INDEX_WIDTH - 1:5]) begin

                            last_state <= s_states_cache[(last_state_index % (2*DATA_WIDTH))*STATE_WIDTH +: STATE_WIDTH];
                            laststate_vaild <= 1'b1;
                            lastliteral_index_to_mm_vaild_reg <= 1'd0;
                        end

                        else begin
                            lastliteral_index_to_mm_vaild_reg <= 1'd1;
                            bram_flag <= 1'b1;
                            if(!flag1) begin
                                if(last_state_index[4] == 0) begin
                                    s2_state_enable_bram0 <= 1;
                                    s2_state_bram0_we <= 0;
                                    s2_state_bram0_addr <= last_state_index[INDEX_WIDTH - 1:5];
                                end
                                else begin
                                    s2_state_enable_bram1 <= 1;
                                    s2_state_bram1_we <= 0;
                                    s2_state_bram1_addr <= last_state_index[INDEX_WIDTH - 1:5];
                                end
                                last_state_step <= 2'd1;
                            end
                            else begin
                                last_state_step <= 2'd0;
                            end
                        end
                    end
                end

                2'd1: begin

                    last_state_step <= 2'd2;
                end

                2'd2: begin

                    if(bram_flag) begin
                        bram_flag <= 1'b0;
                        if(last_state_index[4] == 0) begin
                            last_state <= s_states_from_bram0[(last_state_index % DATA_WIDTH)*STATE_WIDTH +: STATE_WIDTH];
                        end
                        else begin
                            last_state <= s_states_from_bram1[(last_state_index % DATA_WIDTH)*STATE_WIDTH +: STATE_WIDTH];
                        end
                    end
                    laststate_vaild <= 1'b1;
                    lastliteral_index_to_mm_vaild_reg <= 1'd0;
                    last_state_step <= 2'd0;
                end

                default: last_state_step <= 2'd0;
            endcase
        end
    end

/*
reg  [DATA_WIDTH*STATE_WIDTH-1:0]       test_bram0;
reg  [DATA_WIDTH*STATE_WIDTH-1:0]       test_bram1;
reg             test_start;
reg             test_start_1;

    always @(*) begin

        if (!rst_n) begin
            s_state_enable_bram0 = 0;
            s_state_enable_bram1 = 0;
            s_state_bram0_we     = 0;
            s_state_bram1_we     = 0;
            s_state_bram0_addr   = 0;
            s_state_bram1_addr   = 0;

            s_cp_state_enable_bram0 = 0;
            s_cp_state_enable_bram1 = 0;
            s_cp_state_bram0_we     = 0;
            s_cp_state_bram1_we     = 0;
            s_cp_state_bram0_addr   = 0;
            s_cp_state_bram1_addr   = 0;

            test_bram0   = 0;
            test_bram1   = 0;
            test_start   = 0;
            test_start_1 = 0;
        end

        if(!mm_end)begin
            if (flag1) begin
                s_state_enable_bram0 = s1_state_enable_bram0;
                s_state_enable_bram1 = s1_state_enable_bram1;
                s_state_bram0_we     = s1_state_bram0_we;
                s_state_bram1_we     = s1_state_bram1_we;
                s_state_bram0_addr   = s1_state_bram0_addr;
                s_state_bram1_addr   = s1_state_bram1_addr;

                s_cp_state_enable_bram0 = s1_cp_state_enable_bram0;
                s_cp_state_enable_bram1 = s1_cp_state_enable_bram1;
                s_cp_state_bram0_we     = s1_cp_state_bram0_we;
                s_cp_state_bram1_we     = s1_cp_state_bram1_we;
                s_cp_state_bram0_addr   = s1_cp_state_bram0_addr;
                s_cp_state_bram1_addr   = s1_cp_state_bram1_addr;
            end
            else begin
                s_state_enable_bram0 = s2_state_enable_bram0;
                s_state_enable_bram1 = s2_state_enable_bram1;
                s_state_bram0_we     = s2_state_bram0_we;
                s_state_bram1_we     = s2_state_bram1_we;
                s_state_bram0_addr   = s2_state_bram0_addr;
                s_state_bram1_addr   = s2_state_bram1_addr;

                s_cp_state_enable_bram0 = s2_cp_state_enable_bram0;
                s_cp_state_enable_bram1 = s2_cp_state_enable_bram1;
                s_cp_state_bram0_we     = s2_cp_state_bram0_we;
                s_cp_state_bram1_we     = s2_cp_state_bram1_we;
                s_cp_state_bram0_addr   = s2_cp_state_bram0_addr;
                s_cp_state_bram1_addr   = s2_cp_state_bram1_addr;
            end
        end
        else if(mm_end && !test_start)begin
                test_start              = 1;
                s_cp_state_enable_bram0 = 1;
                s_cp_state_enable_bram1 = 1;
                s_cp_state_bram0_we     = 0;
                s_cp_state_bram1_we     = 0;
                s_cp_state_bram0_addr   = 0;
                s_cp_state_bram1_addr   = 0;
        end
        else if(test_start && !test_start_1)begin
                test_start_1            = 1;
                s_cp_state_enable_bram0 = 1;
                s_cp_state_enable_bram1 = 1;
                s_cp_state_bram0_we     = 0;
                s_cp_state_bram1_we     = 0;
                s_cp_state_bram0_addr   = 0;
                s_cp_state_bram1_addr   = 0;
        end
        else begin
                test_bram0 = s_cp_states_from_bram0;
                test_bram1 = s_cp_states_from_bram1;
                s_cp_state_bram0_addr = s_cp_state_bram0_addr + 1'd1;
                s_cp_state_bram1_addr = s_cp_state_bram1_addr + 1'd1;
        end
    end */

    // Port A arbitration: scan writes take priority when flag1 is asserted;
    // otherwise select the final-state read sequencer.
    always @(*) begin

        if (!rst_n) begin
            s_state_enable_bram0 = 0;
            s_state_enable_bram1 = 0;
            s_state_bram0_we     = 0;
            s_state_bram1_we     = 0;
            s_state_bram0_addr   = 0;
            s_state_bram1_addr   = 0;

            s_cp_state_enable_bram0 = 0;
            s_cp_state_enable_bram1 = 0;
            s_cp_state_bram0_we     = 0;
            s_cp_state_bram1_we     = 0;
            s_cp_state_bram0_addr   = 0;
            s_cp_state_bram1_addr   = 0;
        end

        if (flag1) begin
            s_state_enable_bram0 = s1_state_enable_bram0;
            s_state_enable_bram1 = s1_state_enable_bram1;
            s_state_bram0_we     = s1_state_bram0_we;
            s_state_bram1_we     = s1_state_bram1_we;
            s_state_bram0_addr   = s1_state_bram0_addr;
            s_state_bram1_addr   = s1_state_bram1_addr;

            s_cp_state_enable_bram0 = s1_cp_state_enable_bram0;
            s_cp_state_enable_bram1 = s1_cp_state_enable_bram1;
            s_cp_state_bram0_we     = s1_cp_state_bram0_we;
            s_cp_state_bram1_we     = s1_cp_state_bram1_we;
            s_cp_state_bram0_addr   = s1_cp_state_bram0_addr;
            s_cp_state_bram1_addr   = s1_cp_state_bram1_addr;
        end
        else begin
            s_state_enable_bram0 = s2_state_enable_bram0;
            s_state_enable_bram1 = s2_state_enable_bram1;
            s_state_bram0_we     = s2_state_bram0_we;
            s_state_bram1_we     = s2_state_bram1_we;
            s_state_bram0_addr   = s2_state_bram0_addr;
            s_state_bram1_addr   = s2_state_bram1_addr;

            s_cp_state_enable_bram0 = s2_cp_state_enable_bram0;
            s_cp_state_enable_bram1 = s2_cp_state_enable_bram1;
            s_cp_state_bram0_we     = s2_cp_state_bram0_we;
            s_cp_state_bram1_we     = s2_cp_state_bram1_we;
            s_cp_state_bram0_addr   = s2_cp_state_bram0_addr;
            s_cp_state_bram1_addr   = s2_cp_state_bram1_addr;
        end
    end

    /* *
      */
    // Tracker read sequencer: fetch a pair of destination-state rows and
    // return a valid window after the BRAM read latency.
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin

            v2_cp_state_enable_bram0 <= 0;
            v2_cp_state_enable_bram1 <= 0;
            v2_cp_state_bram0_we <= 0;
            v2_cp_state_bram1_we <= 0;
            v2_cp_state_bram0_addr <= 0;
            v2_cp_state_bram1_addr <= 0;

            states_to_tracker <= 0;
            data_vaild_to_tracker <=0;
            tracker_step <= 0;
            tracker_addr_valid_1 <= 0;
        end
        else if (pipeline_ce) begin
            case(tracker_step)
                2'd0: begin

                    data_vaild_to_tracker <= 1'b0;
                    if(tracker_addr_valid || tracker_addr_valid_1) begin
                        tracker_addr_valid_1 <= 1'd1;
                        v2_cp_state_enable_bram0 <= 1;
                        v2_cp_state_enable_bram1 <= 1;

                        v2_cp_state_bram0_addr <= tracker_addr[14:5];
                        v2_cp_state_bram1_addr <= tracker_addr[14:5];
                        if(!flag2) begin
                           tracker_step <= 2'd1;
                        end
                        else begin
                           tracker_step <= 2'd0;
                        end
                    end
                end

                2'd1: begin

                    v2_cp_state_enable_bram0 <= 0;
                    v2_cp_state_enable_bram1 <= 0;
                    tracker_addr_valid_1 <= 1'd0;
                    tracker_step <= 2'd2;
                end

                2'd2: begin

                    states_to_tracker <= {cp_states_from_bram1, cp_states_from_bram0};
                    data_vaild_to_tracker <= 1'b1;
                    tracker_step <= 2'd0;
                end

                default: tracker_step <= 2'd0;
            endcase
        end
    end
    /* *
      */
    // Verification writeback sequencer: merge corrected windows into the
    // destination rows and handle row-boundary crossings.
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin

            t_literals_block <= 0;
            t_states_block <= 0;

            write_back_step <= 0;

            v_literals_to_bram0 <= 0;
            v_literals_to_bram1 <= 0;
            v_states_to_bram0 <= 0;
            v_states_to_bram1 <= 0;
            v_cp_states_to_bram0 <= 0;
            v_cp_states_to_bram1 <= 0;

            flag2 <= 0;

            v1_literal_enable_bram0 <= 0;
            v1_literal_enable_bram1 <= 0;
            v1_literal_bram0_we <= 0;
            v1_literal_bram1_we <= 0;
            v1_literal_bram0_addr <= 0;
            v1_literal_bram1_addr <= 0;

            v1_state_enable_bram0 <= 0;
            v1_state_enable_bram1 <= 0;
            v1_state_bram0_we <= 0;
            v1_state_bram1_we <= 0;
            v1_state_bram0_addr <= 0;
            v1_state_bram1_addr <= 0;

            v1_cp_state_enable_bram0 <= 0;
            v1_cp_state_enable_bram1 <= 0;
            v1_cp_state_bram0_we <= 0;
            v1_cp_state_bram1_we <= 0;
            v1_cp_state_bram0_addr <= 0;
            v1_cp_state_bram1_addr <= 0;

            write_back_end <= 1'b1;

//
        end
        else if (pipeline_ce) begin
            v1_literal_bram0_we <= 0;
            v1_literal_bram1_we <= 0;
            v1_cp_state_bram0_we <= 0;
            v1_cp_state_bram1_we <= 0;
            v1_state_bram0_we <= 0;
            v1_state_bram1_we <= 0;

            if((v_first == 1 && (v_success || v_continue)) || !write_back_end) begin

                write_back_end <= 1'b0;
                flag2 <= 1;

                if(write_back_addr[4] == 0) begin

                    case(write_back_step)
                        0: begin

                            t_literals_block <= literals_from_v << (write_back_addr[3:0] * LITERAL_WIDTH) | tmp_literals_block;
                            t_states_block <= states_from_v << (write_back_addr[3:0] * STATE_WIDTH) | tmp_states_block;
                            write_back_step <= 1;
                        end
                        1: begin
                            v_states_to_bram0 <= t_states_block[DATA_WIDTH * STATE_WIDTH - 1:0];
                            v_states_to_bram1 <= t_states_block[2*DATA_WIDTH*STATE_WIDTH-1 : DATA_WIDTH*STATE_WIDTH];
                            v_literals_to_bram0 <= t_literals_block[DATA_WIDTH * LITERAL_WIDTH - 1:0];
                            v_literals_to_bram1 <= t_literals_block[2*DATA_WIDTH*LITERAL_WIDTH-1 : DATA_WIDTH*LITERAL_WIDTH];
                            v_cp_states_to_bram0 <= t_states_block[DATA_WIDTH * STATE_WIDTH - 1:0];
                            v_cp_states_to_bram1 <= t_states_block[2*DATA_WIDTH*STATE_WIDTH-1 : DATA_WIDTH*STATE_WIDTH];

                            v1_literal_bram0_addr <= write_back_addr[14:5];
                            v1_state_bram0_addr   <= write_back_addr[14:5];
                            v1_literal_bram1_addr <= write_back_addr[14:5];
                            v1_state_bram1_addr   <= write_back_addr[14:5];
                            v1_cp_state_bram0_addr <= write_back_addr[14:5];
                            v1_cp_state_bram1_addr <= write_back_addr[14:5];

                            v1_literal_enable_bram0 <= 1;
                            v1_literal_bram0_we <= 1;
                            v1_state_enable_bram0 <= 1;
                            v1_state_bram0_we <= 1;
                            v1_cp_state_enable_bram0 <= 1;
                            v1_cp_state_bram0_we <= 1;

                            if((write_back_addr[3:0] + ptr_length) > 8'd16)begin
                                v1_literal_enable_bram1 <= 1;
                                v1_literal_bram1_we <= 1;
                                v1_state_enable_bram1 <= 1;
                                v1_state_bram1_we <= 1;
                                v1_cp_state_enable_bram1 <= 1;
                                v1_cp_state_bram1_we <= 1;
                            end

                            write_back_step <= 0;
                            write_back_end <= 1'b1;
                        end
                        default: write_back_step <= 0;
                    endcase
                end
                else begin

                    case(write_back_step)
                        0: begin

                            t_literals_block <= literals_from_v << (write_back_addr[3:0] * LITERAL_WIDTH) | tmp_literals_block;
                            t_states_block <= states_from_v << (write_back_addr[3:0] * STATE_WIDTH) | tmp_states_block;
                            write_back_step <= 1;
                        end
                        1: begin
                            v1_literal_bram1_addr <= write_back_addr[14:5];
                            v1_state_bram1_addr   <= write_back_addr[14:5];
                            v1_literal_bram0_addr <= write_back_addr[14:5] + 1;	//bram0 + 1
                            v1_state_bram0_addr   <= write_back_addr[14:5] + 1;
                            v1_cp_state_bram0_addr <= write_back_addr[14:5] + 1;
                            v1_cp_state_bram1_addr <= write_back_addr[14:5];

                            v_states_to_bram1 <= t_states_block[DATA_WIDTH * STATE_WIDTH - 1:0];
                            v_states_to_bram0 <= t_states_block[2*DATA_WIDTH*STATE_WIDTH-1 : DATA_WIDTH*STATE_WIDTH];
                            v_literals_to_bram1 <= t_literals_block[DATA_WIDTH * LITERAL_WIDTH - 1:0];
                            v_literals_to_bram0 <= t_literals_block[2*DATA_WIDTH*LITERAL_WIDTH-1 : DATA_WIDTH*LITERAL_WIDTH];
                            v_cp_states_to_bram1 <= t_states_block[DATA_WIDTH * STATE_WIDTH - 1:0];
                            v_cp_states_to_bram0 <= t_states_block[2*DATA_WIDTH*STATE_WIDTH-1 : DATA_WIDTH*STATE_WIDTH];

                            v1_literal_enable_bram1 <= 1;
                            v1_literal_bram1_we <= 1;
                            v1_state_enable_bram1 <= 1;
                            v1_state_bram1_we <= 1;
                            v1_cp_state_enable_bram1 <= 1;
                            v1_cp_state_bram1_we <= 1;

                            if((write_back_addr[3:0] + ptr_length) > 8'd16)begin
                                v1_literal_enable_bram0 <= 1;
                                v1_literal_bram0_we <= 1;
                                v1_state_enable_bram0 <= 1;
                                v1_state_bram0_we <= 1;
                                v1_cp_state_enable_bram0 <= 1;
                                v1_cp_state_bram0_we <= 1;
                            end

                            write_back_step <= 0;
                            write_back_end <= 1'b1;
                        end
                        default: write_back_step <= 0;
                    endcase
                end
            end

            else if((v_first == 0 && (v_success || v_continue)) || !write_back_end) begin

                write_back_end <= 1'b0;
                flag2 <= 1;

                if(write_back_addr[4] == 0) begin

                    case(write_back_step)
                        0: begin

                            t_literals_block <= literals_from_v;
                            t_states_block <= states_from_v;
                            write_back_step <= 1;
                        end
                        1: begin
                            v_states_to_bram0 <= t_states_block[DATA_WIDTH * STATE_WIDTH - 1:0];
                            v_states_to_bram1 <= t_states_block[2*DATA_WIDTH*STATE_WIDTH-1 : DATA_WIDTH*STATE_WIDTH];
                            v_literals_to_bram0 <= t_literals_block[DATA_WIDTH * LITERAL_WIDTH - 1:0];
                            v_literals_to_bram1 <= t_literals_block[2*DATA_WIDTH*LITERAL_WIDTH-1 : DATA_WIDTH*LITERAL_WIDTH];
                            v_cp_states_to_bram0 <= t_states_block[DATA_WIDTH * STATE_WIDTH - 1:0];
                            v_cp_states_to_bram1 <= t_states_block[2*DATA_WIDTH*STATE_WIDTH-1 : DATA_WIDTH*STATE_WIDTH];

                            v1_literal_bram0_addr <= write_back_addr[14:5];
                            v1_state_bram0_addr   <= write_back_addr[14:5];
                            v1_literal_bram1_addr <= write_back_addr[14:5];
                            v1_state_bram1_addr   <= write_back_addr[14:5];
                            v1_cp_state_bram0_addr <= write_back_addr[14:5];
                            v1_cp_state_bram1_addr <= write_back_addr[14:5];

                            v1_literal_enable_bram0 <= 1;
                            v1_literal_bram0_we <= 1;
                            v1_state_enable_bram0 <= 1;
                            v1_state_bram0_we <= 1;
                            v1_cp_state_enable_bram0 <= 1;
                            v1_cp_state_bram0_we <= 1;

                            v1_literal_enable_bram1 <= 1;
                            v1_literal_bram1_we <= 1;
                            v1_state_enable_bram1 <= 1;
                            v1_state_bram1_we <= 1;
                            v1_cp_state_enable_bram1 <= 1;
                            v1_cp_state_bram1_we <= 1;

                            write_back_step <= 0;
                            write_back_end <= 1'b1;
                        end
                        default: write_back_step <= 0;
                    endcase
                end
                else begin

                    case(write_back_step)
                        0: begin

                            t_literals_block <= literals_from_v;
                            t_states_block <= states_from_v;
                            write_back_step <= 1;
                        end
                        1: begin
                            v1_literal_bram1_addr <= write_back_addr[14:5];
                            v1_state_bram1_addr   <= write_back_addr[14:5];
                            v1_literal_bram0_addr <= write_back_addr[14:5] + 1;	//bram0 + 1
                            v1_state_bram0_addr   <= write_back_addr[14:5] + 1;
                            v1_cp_state_bram0_addr <= write_back_addr[14:5] + 1;
                            v1_cp_state_bram1_addr <= write_back_addr[14:5];

                            v_states_to_bram1 <= t_states_block[DATA_WIDTH * STATE_WIDTH - 1:0];
                            v_states_to_bram0 <= t_states_block[2*DATA_WIDTH*STATE_WIDTH-1 : DATA_WIDTH*STATE_WIDTH];
                            v_literals_to_bram1 <= t_literals_block[DATA_WIDTH * LITERAL_WIDTH - 1:0];
                            v_literals_to_bram0 <= t_literals_block[2*DATA_WIDTH*LITERAL_WIDTH-1 : DATA_WIDTH*LITERAL_WIDTH];
                            v_cp_states_to_bram1 <= t_states_block[DATA_WIDTH * STATE_WIDTH - 1:0];
                            v_cp_states_to_bram0 <= t_states_block[2*DATA_WIDTH*STATE_WIDTH-1 : DATA_WIDTH*STATE_WIDTH];

                            v1_literal_enable_bram1 <= 1;
                            v1_literal_bram1_we <= 1;
                            v1_state_enable_bram1 <= 1;
                            v1_state_bram1_we <= 1;
                            v1_cp_state_enable_bram1 <= 1;
                            v1_cp_state_bram1_we <= 1;

                            v1_literal_enable_bram0 <= 1;
                            v1_literal_bram0_we <= 1;
                            v1_state_enable_bram0 <= 1;
                            v1_state_bram0_we <= 1;
                            v1_cp_state_enable_bram0 <= 1;
                            v1_cp_state_bram0_we <= 1;

                            write_back_step <= 0;
                            write_back_end <= 1'b1;
                        end
                        default: write_back_step <= 0;
                    endcase
                end
            end

            else begin

                flag2 <= 0;
            end
        end
    end

    /* *
      */
    // Reference/continuation reads for verification. Compute source addresses,
    // wait for scan row commits, and assemble the returned two-row window.
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin

            current_state <= IDLE;
            copy_addr <= 0;
            write_back_addr <= 0;
            v_literals_cache <= 0;
            v_states_cache <= 0;
            literals_block <= 0;
            states_block <= 0;
            tmp_literals_block <= 0;
            tmp_states_block <= 0;

            v2_literal_enable_bram0 <= 1;
            v2_literal_enable_bram1 <= 1;
            v2_literal_bram0_we <= 0;
            v2_literal_bram1_we <= 0;
            v2_literal_bram0_addr <= 0;
            v2_literal_bram1_addr <= 0;

            v2_state_enable_bram0 <= 1;
            v2_state_enable_bram1 <= 1;
            v2_state_bram0_we <= 0;
            v2_state_bram1_we <= 0;
            v2_state_bram0_addr <= 0;
            v2_state_bram1_addr <= 0;
            v_enable <= 0;

            write_back_len <= 0;
            l_index       <= 0;
            ptr_length    <= 0;
            ptr_distance  <= 0;

            test <= 0;
        end
        else if (pipeline_ce) begin

            current_state <= next_state;

            case (current_state)
                IDLE: begin
                    v_enable <= 0;
                end

                V_CALCUATE_ADDRESS: begin	// Calculate the referenced source position.

                    copy_addr <= ptr_from_v[38: 24] - ptr_from_v[15:0];
                    write_back_addr <= ptr_from_v[38: 24];
                    write_back_len <= ptr_from_v[23:16];
                    l_index       <= ptr_from_v[INDEX_WIDTH + 24 - 1 : 24];
                    ptr_length    <= ptr_from_v[23:16];
                    ptr_distance  <= ptr_from_v[15:0];
                    before_ptr_state_index <= ptr_from_v[38: 24] - 1'd1;
                    v_literals_cache <= 0;
                    v_states_cache <= 0;
                end

                WAIT_FULL_BRAM: begin	// Wait until scan has committed the referenced rows.

                end

                FULL_BRAM: begin		// Issue the referenced-row reads.

                    if(lit_and_st_data_write_cnt * 16 >= l_index + 5'd16)begin
                        v2_literal_enable_bram0 <= 1;
                        v2_state_enable_bram0 <= 1;
                        v2_literal_enable_bram1 <= 1;
                        v2_state_enable_bram1 <= 1;

                        if(copy_addr[4] == 0) begin

                            v2_literal_bram0_addr <= copy_addr[14:5];
                            v2_state_bram0_addr   <= copy_addr[14:5];
                            v2_literal_bram1_addr <= copy_addr[14:5];
                            v2_state_bram1_addr   <= copy_addr[14:5];
                        end
                        else begin

                            v2_literal_bram0_addr <= copy_addr[14:5] + 1;	//bram0+1
                            v2_state_bram0_addr   <= copy_addr[14:5] + 1;
                            v2_literal_bram1_addr <= copy_addr[14:5];
                            v2_state_bram1_addr   <= copy_addr[14:5];
                        end
                    end
                end

                WAIT: begin	// Wait for the registered memory response.

                    if(before_ptr_state_index[4] == 0) begin

                        v2_literal_bram0_addr <= before_ptr_state_index[14:5];
                        v2_state_bram0_addr   <= before_ptr_state_index[14:5];
                        v2_literal_bram1_addr <= before_ptr_state_index[14:5];
                        v2_state_bram1_addr   <= before_ptr_state_index[14:5];
                    end
                    else begin

                        v2_literal_bram0_addr <= before_ptr_state_index[14:5] + 1;
                        v2_state_bram0_addr   <= before_ptr_state_index[14:5] + 1;
                        v2_literal_bram1_addr <= before_ptr_state_index[14:5];
                        v2_state_bram1_addr   <= before_ptr_state_index[14:5];
                    end

                end

                RECIEVE_DATA: begin      // Capture the referenced BRAM data.

                    if(copy_addr[4] == 0)begin
                        literals_block <= {literals_from_bram1, literals_from_bram0};
                        states_block <= {states_from_bram1, states_from_bram0};
                    end
                    else begin
                        literals_block <= {literals_from_bram0, literals_from_bram1};
                        states_block <= {states_from_bram0, states_from_bram1};
                        copy_addr <= copy_addr - DATA_WIDTH;
                    end

                    v2_literal_enable_bram0 <= 0;
                    v2_literal_enable_bram1 <= 0;
                    v2_state_enable_bram0   <= 0;
                    v2_state_enable_bram1   <= 0;

                end

                COPY_DATA: begin

                    case(ptr_length)
                        8'd1: begin
                            v_literals_cache[LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: LITERAL_WIDTH];
                            v_states_cache[STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: STATE_WIDTH];
                        end
                        8'd2: begin
                            v_literals_cache[2*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 2*LITERAL_WIDTH];
                            v_states_cache[2*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 2*STATE_WIDTH];
                        end
                        8'd3: begin
                            v_literals_cache[3*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 3*LITERAL_WIDTH];
                            v_states_cache[3*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 3*STATE_WIDTH];
                        end
                        8'd4: begin
                            v_literals_cache[4*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 4*LITERAL_WIDTH];
                            v_states_cache[4*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 4*STATE_WIDTH];
                        end
                        8'd5: begin
                            v_literals_cache[5*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 5*LITERAL_WIDTH];
                            v_states_cache[5*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 5*STATE_WIDTH];
                        end
                        8'd6: begin
                            v_literals_cache[6*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 6*LITERAL_WIDTH];
                            v_states_cache[6*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 6*STATE_WIDTH];
                        end
                        8'd7: begin
                            v_literals_cache[7*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 7*LITERAL_WIDTH];
                            v_states_cache[7*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 7*STATE_WIDTH];
                        end
                        8'd8: begin
                            v_literals_cache[8*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 8*LITERAL_WIDTH];
                            v_states_cache[8*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 8*STATE_WIDTH];
                        end
                        8'd9: begin
                            v_literals_cache[9*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 9*LITERAL_WIDTH];
                            v_states_cache[9*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 9*STATE_WIDTH];
                        end
                        8'd10: begin
                            v_literals_cache[10*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 10*LITERAL_WIDTH];
                            v_states_cache[10*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 10*STATE_WIDTH];
                        end
                        8'd11: begin
                            v_literals_cache[11*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 11*LITERAL_WIDTH];
                            v_states_cache[11*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 11*STATE_WIDTH];
                        end
                        8'd12: begin
                            v_literals_cache[12*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 12*LITERAL_WIDTH];
                            v_states_cache[12*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 12*STATE_WIDTH];
                        end
                        8'd13: begin
                            v_literals_cache[13*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 13*LITERAL_WIDTH];
                            v_states_cache[13*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 13*STATE_WIDTH];
                        end
                        8'd14: begin
                            v_literals_cache[14*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 14*LITERAL_WIDTH];
                            v_states_cache[14*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 14*STATE_WIDTH];
                        end
                        8'd15: begin
                            v_literals_cache[15*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 15*LITERAL_WIDTH];
                            v_states_cache[15*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 15*STATE_WIDTH];
                        end
                        8'd16: begin
                            v_literals_cache[16*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 16*LITERAL_WIDTH];
                            v_states_cache[16*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 16*STATE_WIDTH];
                        end
                        default:;
                    endcase

                    if(write_back_addr[4] == 0) begin
                        tmp_states_block <= {states_from_bram1, states_from_bram0};	//1,0
                        tmp_literals_block <= {literals_from_bram1, literals_from_bram0};
                    end
                    else begin
                        tmp_states_block <= {states_from_bram0, states_from_bram1};	//0,1
                        tmp_literals_block <= {literals_from_bram0, literals_from_bram1};
                    end

                    if(before_ptr_state_index[4] == 0)
                        before_ptr_state_to_v   <= states_from_bram0[(before_ptr_state_index % DATA_WIDTH)*STATE_WIDTH +: STATE_WIDTH];
                    else
                        before_ptr_state_to_v   <= states_from_bram1[(before_ptr_state_index % DATA_WIDTH)*STATE_WIDTH +: STATE_WIDTH];

                    v_enable <= 1;
                    test <= before_ptr_state_index % DATA_WIDTH;
                end

                C_CALCUATE_ADDRESS: begin	// Calculate the continuation position after the pointer window.

                    write_back_addr <= ptr_from_v[38: 24];
                    l_index       <= ptr_from_v[INDEX_WIDTH + 24 - 1 : 24];
                    v_literals_cache <= 0;
                    v_states_cache <= 0;
                end

                C_WAIT_FULL_BRAM: begin

                end

                C_FULL_BRAM: begin

                    v2_literal_enable_bram0 <= 1;
                    v2_literal_enable_bram1 <= 1;
                    v2_state_enable_bram0 <= 1;
                    v2_state_enable_bram1 <= 1;

                    if(write_back_addr[4] == 0) begin

                        v2_literal_bram0_addr <= write_back_addr[14:5];
                        v2_state_bram0_addr   <= write_back_addr[14:5];
                        v2_literal_bram1_addr <= write_back_addr[14:5];
                        v2_state_bram1_addr   <= write_back_addr[14:5];
                    end
                    else begin

                        v2_literal_bram0_addr <= write_back_addr[14:5] + 1;
                        v2_state_bram0_addr   <= write_back_addr[14:5] + 1;
                        v2_literal_bram1_addr <= write_back_addr[14:5];
                        v2_state_bram1_addr   <= write_back_addr[14:5];

                    end
                end

                C_WAIT: begin

                    v2_literal_enable_bram0 <= 0;
                    v2_literal_enable_bram1 <= 0;
                    v2_state_enable_bram0 <= 0;
                    v2_state_enable_bram1 <= 0;
                end

                C_RECIEVE_DATA: begin

                    if(write_back_addr[4] == 0)begin
                        v_literals_cache <= {literals_from_bram1, literals_from_bram0};
                        v_states_cache <= {states_from_bram1, states_from_bram0};
                        tmp_literals_block <= {literals_from_bram1, literals_from_bram0};
                        tmp_states_block <= {states_from_bram1, states_from_bram0};
                    end
                    else begin
                        v_literals_cache <= {literals_from_bram0, literals_from_bram1};
                        v_states_cache <= {states_from_bram0, states_from_bram1};
                        tmp_literals_block <= {literals_from_bram0, literals_from_bram1};
                        tmp_states_block <= {states_from_bram0, states_from_bram1};
                    end
                    v_enable <= 1;
                end

                default: current_state <= IDLE;
            endcase
        end
    end

    /* *
      */
    // Next-state logic for initial reference reads and continuation reads.
    always @(*) begin

        next_state = current_state;

        case (current_state)
            IDLE: begin
                if(v_ptr_valid && v_continue) begin
                    next_state = C_CALCUATE_ADDRESS;
                end
                else if(v_ptr_valid) begin
                    next_state = V_CALCUATE_ADDRESS;
                end
            end

            V_CALCUATE_ADDRESS: begin
                if(((ptr_from_v[INDEX_WIDTH + 24 - 1 : 24] - ptr_from_v[15:0] + ptr_from_v[23:16]) / DATA_WIDTH) < lit_and_st_data_write_cnt) begin
                    next_state = FULL_BRAM;
                end
                else begin
                    next_state = WAIT_FULL_BRAM;
                end
            end

            WAIT_FULL_BRAM: begin
                if(((ptr_from_v[INDEX_WIDTH + 24 - 1 : 24] - ptr_from_v[15:0] + ptr_from_v[23:16]) / DATA_WIDTH) < lit_and_st_data_write_cnt) begin
                    next_state = FULL_BRAM;
                end
            end

            FULL_BRAM: begin
                if(lit_and_st_data_write_cnt * 16 >= l_index + 5'd16)
                    next_state = WAIT;
            end

            WAIT: begin
                next_state = RECIEVE_DATA;
            end

            RECIEVE_DATA: begin
                next_state = COPY_DATA;
            end

            COPY_DATA: begin
                next_state = IDLE;
            end

            C_CALCUATE_ADDRESS: begin
                if((ptr_from_v[INDEX_WIDTH + 24 - 1 : 24] / DATA_WIDTH) < lit_and_st_data_write_cnt + 1) begin
                    next_state = C_FULL_BRAM;
                end
                else begin
                    next_state = C_WAIT_FULL_BRAM;
                end
            end

            C_WAIT_FULL_BRAM: begin   // Wait for scan to make the continuation row available.
                if((ptr_from_v[INDEX_WIDTH + 24 - 1 : 24] / DATA_WIDTH) < lit_and_st_data_write_cnt + 1) begin
                    next_state = C_FULL_BRAM;
                end
            end

            C_FULL_BRAM: begin
                next_state = C_WAIT;
            end

            C_WAIT: begin
                next_state = C_RECIEVE_DATA;
            end

            C_RECIEVE_DATA: begin
                next_state = IDLE;
            end

            default: next_state = IDLE;
        endcase

end

    // Port B arbitration: select verification writeback when flag2 is set;
    // otherwise select the read requests used by verification and tracker.
    always @(*) begin

        if (!rst_n) begin
            v_literal_enable_bram0 = 0;
            v_literal_enable_bram1 = 0;
            v_literal_bram0_we     = 0;
            v_literal_bram1_we     = 0;
            v_literal_bram0_addr   = 0;
            v_literal_bram1_addr   = 0;

            v_state_enable_bram0 = 0;
            v_state_enable_bram1 = 0;
            v_state_bram0_we     = 0;
            v_state_bram1_we     = 0;
            v_state_bram0_addr   = 0;
            v_state_bram1_addr   = 0;

            v_cp_state_enable_bram0 = 0;
            v_cp_state_enable_bram1 = 0;
            v_cp_state_bram0_we     = 0;
            v_cp_state_bram1_we     = 0;
            v_cp_state_bram0_addr   = 0;
            v_cp_state_bram1_addr   = 0;
        end

        if (flag2) begin

            v_literal_enable_bram0 = v1_literal_enable_bram0;
            v_literal_enable_bram1 = v1_literal_enable_bram1;
            v_literal_bram0_we     = v1_literal_bram0_we;
            v_literal_bram1_we     = v1_literal_bram1_we;
            v_literal_bram0_addr   = v1_literal_bram0_addr;
            v_literal_bram1_addr   = v1_literal_bram1_addr;

            v_state_enable_bram0 = v1_state_enable_bram0;
            v_state_enable_bram1 = v1_state_enable_bram1;
            v_state_bram0_we     = v1_state_bram0_we;
            v_state_bram1_we     = v1_state_bram1_we;
            v_state_bram0_addr   = v1_state_bram0_addr;
            v_state_bram1_addr   = v1_state_bram1_addr;

            v_cp_state_enable_bram0 = v1_cp_state_enable_bram0;
            v_cp_state_enable_bram1 = v1_cp_state_enable_bram1;
            v_cp_state_bram0_we     = v1_cp_state_bram0_we;
            v_cp_state_bram1_we     = v1_cp_state_bram1_we;
            v_cp_state_bram0_addr   = v1_cp_state_bram0_addr;
            v_cp_state_bram1_addr   = v1_cp_state_bram1_addr;
        end
        else begin

            v_literal_enable_bram0 = v2_literal_enable_bram0;
            v_literal_enable_bram1 = v2_literal_enable_bram1;
            v_literal_bram0_we     = v2_literal_bram0_we;
            v_literal_bram1_we     = v2_literal_bram1_we;
            v_literal_bram0_addr   = v2_literal_bram0_addr;
            v_literal_bram1_addr   = v2_literal_bram1_addr;

            v_state_enable_bram0 = v2_state_enable_bram0;
            v_state_enable_bram1 = v2_state_enable_bram1;
            v_state_bram0_we     = v2_state_bram0_we;
            v_state_bram1_we     = v2_state_bram1_we;
            v_state_bram0_addr   = v2_state_bram0_addr;
            v_state_bram1_addr   = v2_state_bram1_addr;

            v_cp_state_enable_bram0 = v2_cp_state_enable_bram0;
            v_cp_state_enable_bram1 = v2_cp_state_enable_bram1;
            v_cp_state_bram0_we     = v2_cp_state_bram0_we;
            v_cp_state_bram1_we     = v2_cp_state_bram1_we;
            v_cp_state_bram0_addr   = v2_cp_state_bram0_addr;
            v_cp_state_bram1_addr   = v2_cp_state_bram1_addr;
        end
    end
// Physical BRAM instances. Gate ENA and ENB as well as the state machines:
// a retained write-enable must not repeat a write while pipeline_ce is low.

    literals_bram lb0 (
      .clka(clk),
      .ena(s_literal_enable_bram0 && pipeline_ce),
      .wea(s_literal_bram0_we),
      .addra(s_literal_bram0_addr),
      .dina(s_literals_to_bram0),
      .douta(s_literals_from_bram0),
      .clkb(clk),
      .enb(v_literal_enable_bram0 && pipeline_ce),
      .web(v_literal_bram0_we),
      .addrb(v_literal_bram0_addr),
      .dinb(v_literals_to_bram0),
      .doutb(literals_from_bram0)
    );

    literals_bram lb1 (
      .clka(clk),
      .ena(s_literal_enable_bram1 && pipeline_ce),
      .wea(s_literal_bram1_we),
      .addra(s_literal_bram1_addr),
      .dina(s_literals_to_bram1),
      .douta(s_literals_from_bram1),
      .clkb(clk),
      .enb(v_literal_enable_bram1 && pipeline_ce),
      .web(v_literal_bram1_we),
      .addrb(v_literal_bram1_addr),
      .dinb(v_literals_to_bram1),
      .doutb(literals_from_bram1)
    );

    states_bram sb0 (
      .clka(clk),
      .ena(s_state_enable_bram0 && pipeline_ce),
      .wea(s_state_bram0_we),
      .addra(s_state_bram0_addr),
      .dina(s_states_to_bram0),
      .douta(s_states_from_bram0),
      .clkb(clk),
      .enb(v_state_enable_bram0 && pipeline_ce),
      .web(v_state_bram0_we),
      .addrb(v_state_bram0_addr),
      .dinb(v_states_to_bram0),
      .doutb(states_from_bram0)
    );

    states_bram sb1 (
      .clka(clk),
      .ena(s_state_enable_bram1 && pipeline_ce),
      .wea(s_state_bram1_we),
      .addra(s_state_bram1_addr),
      .dina(s_states_to_bram1),
      .douta(s_states_from_bram1),
      .clkb(clk),
      .enb(v_state_enable_bram1 && pipeline_ce),
      .web(v_state_bram1_we),
      .addrb(v_state_bram1_addr),
      .dinb(v_states_to_bram1),
      .doutb(states_from_bram1)
    );

    (* DONT_TOUCH = "TRUE" *)
    cp_state_bram sb_cp0 (
      .clka(clk),
      .ena(s_cp_state_enable_bram0 && pipeline_ce),
      .wea(s_cp_state_bram0_we),
      .addra(s_cp_state_bram0_addr),
      .dina(s_cp_states_to_bram0),
      .douta(s_cp_states_from_bram0),
      .clkb(clk),
      .enb(v_cp_state_enable_bram0 && pipeline_ce),
      .web(v_cp_state_bram0_we),
      .addrb(v_cp_state_bram0_addr),
      .dinb(v_cp_states_to_bram0),
      .doutb(cp_states_from_bram0)
    );

    (* DONT_TOUCH = "TRUE" *)
    cp_state_bram sb_cp1 (
      .clka(clk),
      .ena(s_cp_state_enable_bram1 && pipeline_ce),
      .wea(s_cp_state_bram1_we),
      .addra(s_cp_state_bram1_addr),
      .dina(s_cp_states_to_bram1),
      .douta(s_cp_states_from_bram1),
      .clkb(clk),
      .enb(v_cp_state_enable_bram1 && pipeline_ce),
      .web(v_cp_state_bram1_we),
      .addrb(v_cp_state_bram1_addr),
      .dinb(v_cp_states_to_bram1),
      .doutb(cp_states_from_bram1)
    );

endmodule
