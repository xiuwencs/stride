// Initial scan of buffered literal/pointer tokens.
// Literal tokens launch STT reads; pointer tokens queue verification work
// and ask MM for the state at the end of the referenced string. The accepting
// flag is excluded from the previous-state portion of each STT address.
// The FSM includes FIFO/STT latency and final-token drain cycles. All clocked
// state holds when pipeline_ce is low.

module scan #(
    parameter STATE_WIDTH   = 4,  // State width, including the accepting-state flag.
    parameter INDEX_WIDTH = 15,
    parameter LITERAL_WIDTH = 7    // Literal width in bits.
)(
    // Clock and reset.
    input                       clk,
    input wire pipeline_ce, // Freeze all pipeline state when low.
    input                       rst_n,

    // in_fifo
    input [31:0]                    data_in,          // Buffered 32-bit token: literal in the high byte, or length/distance in the low 24 bits.
    input                           fifoin_empty,     // Input token FIFO empty flag.
    //udp_rx
    input                           rec_all_done,           // Ordinary input-stream completion level; update packets leave it unchanged.
    input                           rec_one_done,

    //pq  last_valid
    input                           v_pq_full,        // Verification pointer FIFO full flag.
    //stt
    input [STATE_WIDTH-1:0]         state_from_stt,   // Registered STT lookup result.
    //mm
    input [STATE_WIDTH-1:0]         pointer_lastliteral_state_from_mm,  // State at the final referenced literal, returned by MM.
    input                           laststate_vaild,        // MM response valid for the final referenced state.

    //out_fifo
    output reg                      en_indata_fifo,   	// Input token FIFO read request.
    //stt
    output reg                      enable_to_stt,   	// Scan-side STT read enable.
    output reg [LITERAL_WIDTH + STATE_WIDTH-1 -1:0] addr_to_stt, // STT address formed from the previous state ID and the next literal.
    //mm
    output reg                       data_vaild_to_mm,    // Scan item valid for MM.
    output reg [STATE_WIDTH-1:0]     state_to_mm,
    output reg [LITERAL_WIDTH-1:0]   literal_to_mm,
    output reg [7:0]                 length_to_mm,      // Decoded pointer length sent to MM.
    output reg                       is_pointer_to_mm,
    output reg [INDEX_WIDTH - 1:0]   pointer_lastliteral_index_to_mm,  // Global index of the final referenced literal in a pointer.
    output reg                       lastliteral_index_to_mm_vaild,
    output reg                       last_literal,                     // Signals the final scan item so MM can flush a partial row.
    //pq
    output reg [INDEX_WIDTH + 24 - 1:0] ptr_to_v_pq,// Pointer descriptor queued for verification.
    output reg                       en_v_pq,		// Verification pointer FIFO write request.
    //tracker
    output reg [INDEX_WIDTH - 1:0]   l_index
);

    // FSM state encoding.
    parameter ZONE   = 4'd0;
    parameter IDLE   = 4'd1;
    parameter IDLE_1 = 4'd2;
    parameter IDLE_2 = 4'd3;
    parameter ONE    = 4'd4;   // Process the current token and forward the preceding result.
    parameter TWO    = 4'd5;   // Wait for the lookup or final-pointer-state response.
	parameter END_ONE    = 4'd6;   // Process the final buffered token.
	parameter END_TWO    = 4'd7;   // Wait for the final outstanding response.
	parameter END_THREE  = 4'd8;   // Forward the final result to MM.

    // Internal state and pipeline registers.
    reg [3:0] current_state;                     // Current FSM state.
    reg [3:0] next_state;                        // Next FSM state.
    reg [INDEX_WIDTH - 1:0]            s_index;
    reg                   is_pointer_delay;     // The preceding token was a pointer.
    reg [7:0]             length_delay;         // Length of the preceding pointer.
    reg [6:0]             data_reg;             // Delayed literal aligned with the STT response.
    reg                   fifoin_empty2;        // Delayed input-empty indication for scan draining.
    reg                   laststate_vaild_reg;  // Retains an MM response indication until the scan can use it.

    // Decode the pointer length and backward distance.
    wire [15:0] distance;
    wire [7:0]  length;

    assign distance = data_in[15:0];
    assign length   = data_in[23:16];

always @(posedge clk or negedge rst_n) begin
    if(!rst_n)
        current_state <= ZONE;
    else if (pipeline_ce)
        current_state <= next_state;
end

	// Combinational next-state logic.
always @(*) begin
    if(!rst_n)begin
        last_literal = 1'b0;
        next_state = ZONE;
    end
    else begin
        case (current_state)
            ZONE:begin
                if(rec_all_done && (l_index == 0)) begin	// Start the initial scan after the ordinary input stream is complete.
                    next_state = IDLE;
                end
                else begin
                    next_state = ZONE;
                end
            end

            IDLE: begin
                next_state = IDLE_1;
            end

            IDLE_1: begin
                next_state = IDLE_2;	// Wait for the registered FIFO output before processing the token.
            end

            IDLE_2: begin
                next_state = TWO;
            end

            ONE: begin					// Process the current token and forward the preceding result.
				next_state = TWO;
            end

            TWO: begin	// Wait for the lookup or final-pointer-state response.
// A pointer must have its final referenced state before the next token can advance.

                if((!fifoin_empty && !is_pointer_delay) || (!fifoin_empty && is_pointer_delay && laststate_vaild) || (!fifoin_empty && is_pointer_delay && laststate_vaild_reg))begin
                    next_state = ONE;
                end
                else if((fifoin_empty && !is_pointer_delay) || (fifoin_empty && is_pointer_delay && laststate_vaild) || (fifoin_empty && is_pointer_delay && laststate_vaild_reg))begin
					next_state = END_ONE;
				end
                else begin
                    next_state = TWO;
                end
            end

			END_ONE:begin
				next_state = END_TWO;
			end

			END_TWO:begin
				if((!is_pointer_delay) || (is_pointer_delay && laststate_vaild) || (is_pointer_delay && laststate_vaild_reg))
					next_state = END_THREE;
                else
                    next_state = END_TWO;

			end

			END_THREE:begin
				next_state = ZONE;
				last_literal = 1'b1;
			end
            default:next_state = ZONE;
        endcase
    end
end

    // Registered scan outputs and token processing.
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        en_indata_fifo <= 1'b0;
        enable_to_stt <= 1'b0;
        data_vaild_to_mm <= 1'b0;
        state_to_mm      <= {STATE_WIDTH{1'b0}};
        literal_to_mm    <= {LITERAL_WIDTH{1'b0}};
        ptr_to_v_pq      <= 0;
        length_to_mm     <= {8{1'b0}};
        is_pointer_to_mm <= 1'b0;
        en_v_pq          <= 1'b0;
        addr_to_stt      <= {(STATE_WIDTH + LITERAL_WIDTH - 1-1){1'b0}};
        l_index          <= {(INDEX_WIDTH){1'b0}};
        s_index          <= {(INDEX_WIDTH){1'b0}};
        pointer_lastliteral_index_to_mm <= 0;
        is_pointer_delay <= 1'b0;
        length_delay     <= 8'b0;
        lastliteral_index_to_mm_vaild <= 1'b0;
        fifoin_empty2 <= 1'b0;
        data_reg <= 0;
        laststate_vaild_reg <= 1'b0;
    end
    else if (pipeline_ce) begin
        case(next_state)
            ZONE:begin
                is_pointer_to_mm <= 1'b0;
                en_v_pq     <= 1'b0;
                en_indata_fifo <= 1'b0;
                enable_to_stt <= 1'b0;
                data_vaild_to_mm <= 1'b0;
                fifoin_empty2 <= 1'b0;
            end

            IDLE: begin
                en_indata_fifo <= 1'b1;
            end

            IDLE_1: begin
                en_indata_fifo <= 1'b0;    	// Wait for the registered FIFO output before processing the token.
            end

            IDLE_2:begin            // Launch the first STT lookup.
                addr_to_stt <= {{STATE_WIDTH{1'b0}}, data_in[24 + LITERAL_WIDTH - 1:24]};
                en_indata_fifo <= 1'b1;
                enable_to_stt <= 1'b1;
                data_reg <= data_in[24 + LITERAL_WIDTH - 1:24];
                l_index <= l_index + 1;
            end

            ONE: begin        		// Process the current token and forward the preceding result.
                laststate_vaild_reg <= 1'b0;
                if(length != 8'h0) begin 		// The current token is a pointer.
                    if(is_pointer_delay == 0) begin // Forward the preceding literal and its lookup result.
					//====>lp
                        literal_to_mm <= data_reg;     // Keep the literal aligned with its STT response.
                        state_to_mm   <= state_from_stt;
                        s_index <= s_index + 1;
                        if(!v_pq_full) begin     // Enqueue the pointer only when the verification queue has space.
                            ptr_to_v_pq <= {l_index, length, distance};
                            en_v_pq     <= 1'b1;
                        end
                    end
                    else begin  // Continue from the state at the end of the referenced pointer.
					//====>pp
                        s_index <= s_index + length_delay;
                        if(!v_pq_full) begin
                            ptr_to_v_pq <= {l_index, length, distance};
                            en_v_pq     <= 1'b1;
                        end
                    end

                    // Forward the pointer and request its final referenced state.
					data_vaild_to_mm <= 1'b1;
                    length_to_mm <= length;
                    is_pointer_to_mm <= 1'b1;
                    is_pointer_delay <= 1'b1;
                    length_delay <= length;
                    l_index <= l_index + length;
                    pointer_lastliteral_index_to_mm <= l_index + length - distance - 15'd1;	// Request the state at the final character of the referenced string.
                    lastliteral_index_to_mm_vaild <= 1'b1;
					if(!fifoin_empty)
						en_indata_fifo <= 1'b1;
                end

                else begin // The current token is a literal.
                    if(is_pointer_delay == 0) begin // Forward the preceding literal and its lookup result.
					//====>ll
                        addr_to_stt <= {state_from_stt[STATE_WIDTH-1-1 : 0], data_in[24 + LITERAL_WIDTH - 1:24]};
                        literal_to_mm <= data_reg;     // Keep the literal aligned with its STT response.
                        state_to_mm   <= state_from_stt;
                        s_index <= s_index + 1;
                    end
                    else begin // Continue from the state at the end of the referenced pointer.
					//====>pl
                        addr_to_stt <= {pointer_lastliteral_state_from_mm[STATE_WIDTH-1-1 : 0], data_in[24 + LITERAL_WIDTH - 1:24]};
                        s_index <= s_index + length_delay;
                    end

					data_vaild_to_mm <= 1'b1;
                    data_reg <= data_in[24 + LITERAL_WIDTH - 1:24];
                    is_pointer_delay <= 1'b0;
                    l_index <= l_index + 1;
                    enable_to_stt <= 1'b1;
					if(!fifoin_empty)
						en_indata_fifo <= 1'b1;
                end
            end

            TWO: begin      // Wait for the lookup or final-pointer-state response.
                en_indata_fifo <= 1'b0;
                enable_to_stt <= 1'b0;
                is_pointer_to_mm <= 1'b0;
                en_v_pq     <= 1'b0;
                lastliteral_index_to_mm_vaild <= 1'b0;
                if(laststate_vaild)        // Retain the response indication if the input FIFO is temporarily empty.
                    laststate_vaild_reg <= 1'b1;

                if(!is_pointer_to_mm)       // Clear literal-valid here; keep a pointer valid for the MM handling interval.
                    data_vaild_to_mm <= 1'b0;

                if(rec_all_done && fifoin_empty)begin
                    fifoin_empty2 <= 1'b1;
                end
            end

			END_ONE:begin
				laststate_vaild_reg <= 1'b0;
				if(laststate_vaild)        // Retain the response indication if the input FIFO is temporarily empty.
                    laststate_vaild_reg <= 1'b1;
                if(length != 8'h0) begin 		// The current token is a pointer.
                    if(is_pointer_delay == 0) begin // Forward the preceding literal and its lookup result.
					//====>lp
                        literal_to_mm <= data_reg;     // Keep the literal aligned with its STT response.
                        state_to_mm   <= state_from_stt;
                        s_index <= s_index + 1;
                        if(!v_pq_full) begin     // Enqueue the pointer only when the verification queue has space.
                            ptr_to_v_pq <= {l_index, length, distance};
                            en_v_pq     <= 1'b1;
                        end
                    end
                    else begin  // Continue from the state at the end of the referenced pointer.
					//====>pp
                        s_index <= s_index + length_delay;
                        if(!v_pq_full) begin
                            ptr_to_v_pq <= {l_index, length, distance};
                            en_v_pq     <= 1'b1;
                        end
                    end

                    // Forward the pointer and request its final referenced state.
					data_vaild_to_mm <= 1'b1;
                    length_to_mm <= length;
                    is_pointer_to_mm <= 1'b1;
                    is_pointer_delay <= 1'b1;
                    length_delay <= length;
                    l_index <= l_index + length;
                    pointer_lastliteral_index_to_mm <= l_index + length - distance - 15'd1;	// Request the state at the final character of the referenced string.
                    lastliteral_index_to_mm_vaild <= 1'b1;
                end

                else begin // The current token is a literal.
                    if(is_pointer_delay == 0) begin // Forward the preceding literal and its lookup result.
					//====>ll
                        addr_to_stt <= {state_from_stt[STATE_WIDTH-1-1 : 0], data_in[24 + LITERAL_WIDTH - 1:24]};
                        literal_to_mm <= data_reg;     // Keep the literal aligned with its STT response.
                        state_to_mm   <= state_from_stt;
                        s_index <= s_index + 1;
                    end
                    else begin // Continue from the state at the end of the referenced pointer.
					//====>pl
                        addr_to_stt <= {pointer_lastliteral_state_from_mm[STATE_WIDTH-1-1 : 0], data_in[24 + LITERAL_WIDTH - 1:24]};
                        s_index <= s_index + length_delay;
                    end

					data_vaild_to_mm <= 1'b1;
                    data_reg <= data_in[24 + LITERAL_WIDTH - 1:24];
                    is_pointer_delay <= 1'b0;
                    l_index <= l_index + 1;
                    enable_to_stt <= 1'b1;
                end
			end

			END_TWO:begin
				en_indata_fifo <= 1'b0;
                enable_to_stt <= 1'b0;
                is_pointer_to_mm <= 1'b0;
                en_v_pq     <= 1'b0;
                lastliteral_index_to_mm_vaild <= 1'b0;
                if(laststate_vaild)        // Retain the response indication if the input FIFO is temporarily empty.
                    laststate_vaild_reg <= 1'b1;

                if(!is_pointer_to_mm)       // Clear literal-valid here; keep a pointer valid for the MM handling interval.
                    data_vaild_to_mm <= 1'b0;
			end

			END_THREE:begin
				laststate_vaild_reg <= 1'b0;
                if(length != 8'h0) begin 		// Drain the final pointer token.
                    if(!v_pq_full) begin
                        ptr_to_v_pq <= {l_index, length, distance};
                        en_v_pq     <= 1'b1;
                    end

					data_vaild_to_mm <= 1'b1;
                    length_to_mm <= length;
                    is_pointer_to_mm <= 1'b1;
                    is_pointer_delay <= 1'b1;
                    length_delay <= length;
                end

                else begin // Drain the final literal token.
					//====>ll
                    literal_to_mm <= data_reg;     // Keep the literal aligned with its STT response.
                    state_to_mm   <= state_from_stt;
                    s_index <= s_index + 1;
					data_vaild_to_mm <= 1'b1;
                end
			end
            default:;
        endcase
    end
end

endmodule
