// Verify queued pointers by recomputing state transitions with the STT.
// MM supplies a referenced literal/state window and the state preceding the
// pointer destination. Mismatches update the local state window; convergence
// to a stored state completes verification. If needed, verification continues
// beyond the initial pointer window. pipeline_ce preserves all in-flight work.

module verification#(
    parameter STATE_WIDTH = 4,
    parameter UNIT_PER_LINE = 16,
    parameter INDEX_WIDTH = 15,
    parameter LITERAL_WIDTH = 7    // Literal width in bits.
)
(
    input wire clk,
    input wire pipeline_ce, // Freeze all pipeline state when low.
    input wire rst_n,

    // signals from fifo
    input wire                    fifo_empty,

    // signals from pq
    input wire                                         v_pq_empty,   // Verification pointer FIFO empty flag.
    input wire [INDEX_WIDTH + 24 - 1 : 0]              ptr_from_vpq,    //ptr_from_vpq

    // signals from reme
    input wire [STATE_WIDTH - 1 : 0] state_from_stt,

    // signals from mm
    input wire  [2*UNIT_PER_LINE*LITERAL_WIDTH - 1:0] literals_from_mm,    // Two-row literal window from MM.
    input wire  [2*UNIT_PER_LINE*STATE_WIDTH - 1:0]   states_from_mm,
    input wire  [STATE_WIDTH - 1 : 0]                 before_ptr_state,     // State immediately preceding the pointer destination.
    input wire                                        data_vaild_from_mm,   // MM literal/state window is valid.

    // signals to pointer queue
    output reg              rd_v_pq,     // Verification pointer FIFO read request.

    // signals to reme
    output reg                                      enable_stt,
    output reg [STATE_WIDTH + LITERAL_WIDTH - 1 -1:0]  addr_to_stt,

    // signals to mm
    output reg  [INDEX_WIDTH + 24 - 1:0]   ptr_to_mm,     // Pointer descriptor sent to MM.
    output reg  [2*UNIT_PER_LINE*LITERAL_WIDTH - 1:0] literals_to_mm,
    output reg  [2*UNIT_PER_LINE*STATE_WIDTH - 1:0]    states_to_mm ,
    output reg                             rd_to_mm,     // One-cycle MM data request.
    output reg                             v_success,     // Verification has converged to a stored state.
    output reg                             v_continue,    // Verification requires another block of data.
    output reg                             v_first,       // Selects first-block handling for verification writeback.

    //to tracker
    output reg  [INDEX_WIDTH - 1:0]       v_index_to_tracker,         // Global position reached by verification.
    output reg               verification_end
);

parameter    RECEIVE         = 2'b00;
parameter    WORK            = 2'b01;
parameter    WAIT            = 2'b11;
parameter    END_OR_CONTINUE = 2'b10;

reg [2:0]   state_machine;    // Verification FSM state.
reg [4:0]   deal_cnt;        // Current item offset within the buffered window.
reg         ptr_first_literal;  // Load the initial MM window for the current pointer.
reg         rd_to_mm_1;      // Prevents repeating an MM request while waiting for its response.
reg [7:0]   ptr_length;      // Pointer length in literals.
reg [15:0]  ptr_distance;    // Backward pointer distance in literals.
reg  [2*UNIT_PER_LINE*LITERAL_WIDTH - 1 : 0]  literals_from_mm_ram;     // Local copy of the MM literal window.
reg  [2*UNIT_PER_LINE*STATE_WIDTH - 1:0]      states_from_mm_ram  ;        // Local state window, updated after mismatches.
reg [4:0]   copy_address;        // Literal offset within the current continuation window.
reg [INDEX_WIDTH - 1 :0]  writeback_address;
reg         first_verification;     // Tracks whether verification is using the initial pointer window.
reg         first_verify_out;       // Tracks the first continuation beyond the initial window.
reg         read_data_again;      // Request another MM window when continuation reaches a boundary.

reg [STATE_WIDTH - 1 : 0] current_state;   // Stored reference state for the current literal.
reg [STATE_WIDTH - 1 : 0] pre_state;   // State used as the starting state for the next lookup.

always@(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        state_machine <= RECEIVE;
        rd_to_mm <= 1'b0;
        rd_v_pq <= 1'b0;
        enable_stt <= 1'b0;
        addr_to_stt <= 0;
        v_success <= 1'b0;
        v_continue <= 1'b0;
        deal_cnt <= 5'd0;
        ptr_first_literal <= 1'b1;
        ptr_to_mm <= 0;
        literals_to_mm <= 0;
        states_to_mm <= 0;
        rd_to_mm_1 <= 1'b0;
        ptr_length <= 8'd0;
        ptr_distance <= 0;
        copy_address <= 0;
        writeback_address <= 0;
        literals_from_mm_ram <= {(2*UNIT_PER_LINE*LITERAL_WIDTH - 1){1'b0}};
        states_from_mm_ram   <= {(2*UNIT_PER_LINE*STATE_WIDTH - 1){1'b0}};
        first_verification <= 1'b1;
        first_verify_out <= 1'b1;
        v_first <= 1'd1;
        verification_end <= 1'd0;
        v_index_to_tracker <= 0;
        read_data_again <= 1;
    end
    else if (pipeline_ce) begin
        case(state_machine)
            RECEIVE:begin
                v_success <= 1'b0;
                v_first <= 1'b1;
                if(v_index_to_tracker != 32'd0 && fifo_empty && v_pq_empty)
                    verification_end <= 1'd1;

                if(!v_pq_empty) begin
                    // get a new pointer from pq
                    rd_v_pq <= 1'b1;
                    ptr_first_literal <= 1'b1;
                    first_verification <= 1'b1;
                    state_machine <= WORK;
                end

            end

            WORK: begin
                rd_v_pq <= 1'b0;
                v_success <= 1'b0;
                // Load the pointer descriptor, request its MM window, and seed the first STT lookup.
                // Request the literals and stored states from MM.
                if(ptr_first_literal)begin
                    v_first <= 1'b1;
                    deal_cnt <= 5'd0;
                    ptr_to_mm <= ptr_from_vpq;
                    v_index_to_tracker <= ptr_from_vpq[INDEX_WIDTH + 24 - 1 : 24];
                    ptr_length <= ptr_from_vpq[23 : 16];
                    ptr_distance <= ptr_from_vpq[15 : 0];
                    if(!rd_to_mm_1)begin    // Issue one MM request, then wait for the response.
                        rd_to_mm <= 1'b1;
                        rd_to_mm_1 <= 1'b1;
                    end
                    else
                        rd_to_mm <= 1'b0;

                    if(data_vaild_from_mm)begin
                        ptr_first_literal <= 1'b0;
                        literals_from_mm_ram <= literals_from_mm;   // Latch the returned MM window for local processing.
                        states_from_mm_ram <= states_from_mm;            // Latch the returned MM window for local processing.
                        addr_to_stt <= {before_ptr_state[STATE_WIDTH-2:0], literals_from_mm[deal_cnt*LITERAL_WIDTH +:LITERAL_WIDTH]};
                        enable_stt <= 1'b1;
                        v_index_to_tracker <= v_index_to_tracker + 1'd1;
                        current_state <= states_from_mm[deal_cnt*STATE_WIDTH +:STATE_WIDTH];
                        state_machine <= WAIT;
                    end
                end

                else if(deal_cnt != ptr_length)begin
                    addr_to_stt <= {pre_state[STATE_WIDTH-2:0], literals_from_mm_ram[deal_cnt*LITERAL_WIDTH +: LITERAL_WIDTH]};
                    enable_stt <= 1'b1;
                    v_index_to_tracker <= v_index_to_tracker + 1'd1;
                    current_state <= states_from_mm_ram[deal_cnt*STATE_WIDTH +: STATE_WIDTH];
                    state_machine <= WAIT;
                end
// Return the corrected window to MM and request the next continuation window.

                else if(read_data_again)begin
                    copy_address <= v_index_to_tracker[3:0];    // Assemble the requested data window.

                    if(!rd_to_mm_1)begin
                        rd_to_mm <= 1'b1;
                        rd_to_mm_1 <= 1'b1;
                        literals_to_mm <= literals_from_mm_ram;
                        states_to_mm   <= states_from_mm_ram;
                        ptr_to_mm[INDEX_WIDTH + 24 - 1 : 24] <= v_index_to_tracker;
                        v_continue <= 1'b1;
                        first_verification <= 1'b0;
                    end
                    else begin
                        rd_to_mm <= 1'b0;
                        v_continue <= 1'b0;
                        v_first <= 1'b0;
                    end

                    if(data_vaild_from_mm)begin
                        read_data_again <= 1'd0;
                        literals_from_mm_ram <= literals_from_mm;   // Latch the returned MM window for local processing.
                        states_from_mm_ram <= states_from_mm;            // Latch the returned MM window for local processing.
                        addr_to_stt <= {pre_state[STATE_WIDTH-2:0], literals_from_mm[copy_address*LITERAL_WIDTH +: LITERAL_WIDTH]};
                        enable_stt <= 1'b1;
                        v_index_to_tracker <= v_index_to_tracker + 15'd1;
                        current_state <= states_from_mm[copy_address*STATE_WIDTH +: STATE_WIDTH];
                        state_machine <= WAIT;
                    end
                end

                else begin
                    addr_to_stt <= {pre_state[STATE_WIDTH-2:0], literals_from_mm_ram[copy_address*LITERAL_WIDTH +: LITERAL_WIDTH]};
                    enable_stt <= 1'b1;
                    v_index_to_tracker <= v_index_to_tracker + 15'd1;
                    current_state <= states_from_mm_ram[copy_address*STATE_WIDTH +: STATE_WIDTH];
                    if(v_index_to_tracker[4:0] == 5'd31)
                        read_data_again <= 1'd1;

                    state_machine <= WAIT;
                end
            end

            WAIT: begin
                // wait reme to return
                enable_stt <= 1'b0;
                rd_to_mm <= 1'b0;
                rd_to_mm_1 <= 1'b0;
                state_machine <= END_OR_CONTINUE;
            end
// Compare the recomputed state with the stored state; convergence ends verification.

            END_OR_CONTINUE: begin
                if(state_from_stt == current_state) begin        // Stop recomputing once the new state converges to the stored state.
                    v_success <= 1'b1;
                    read_data_again <= 1'd1;
                    literals_to_mm <= literals_from_mm_ram;
                    states_to_mm   <= states_from_mm_ram ;

                    if(!v_pq_empty) begin       // Prefetch the next queued pointer.
                        // get a new pointer from pq
                        rd_v_pq <= 1'b1;
                        ptr_first_literal <= 1'b1;
                        first_verification <= 1'b1;
                        state_machine <= WORK;
                    end
                    else
                        state_machine <= RECEIVE;
                end

                else if(deal_cnt != ptr_length)begin      // Replace the mismatched state and advance within the initial pointer window.
                    states_from_mm_ram[deal_cnt*STATE_WIDTH +: STATE_WIDTH] <= state_from_stt;
                    deal_cnt <= deal_cnt + 5'd1;
                    pre_state <= state_from_stt;
                    state_machine <= WORK;
                end

                else begin      // Continue verification beyond the initial pointer window.
                    states_from_mm_ram[copy_address*STATE_WIDTH +: STATE_WIDTH] <= state_from_stt;
                    copy_address <= copy_address + 5'd1;
                    pre_state <= state_from_stt;
                    state_machine <= WORK;
                end
            end

            default:state_machine <= RECEIVE;
        endcase

    end
end

endmodule
