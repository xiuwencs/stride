// Collect completed states from MM into the result FIFO.
// The active implementation emits every state, packing its global position
// and state into a 32-bit output word, and requests TX after the final window.
// The older accepting-state-only implementation below remains commented out.
// All clocked collection state holds when pipeline_ce is low.

module tracker#(
    parameter STATE_WIDTH = 11,
    parameter UNIT_PER_LINE = 16,
    parameter INDEX_WIDTH =15,
    parameter LITERAL_WIDTH = 7    // Literal width in bits.
)(
    input                                           clk,
    input wire pipeline_ce, // Freeze all pipeline state when low.
    input                                           rst_n,
    //v
    input   [INDEX_WIDTH - 1:0]                     v_index,               // Global position reached by verification.
    input                                           verification_end,              // Verification completion indication.
    input                                           v_success,
    input                                           v_continue,

    //mm
    input   [2*UNIT_PER_LINE*STATE_WIDTH - 1:0]     t_states_from_mm,        // Two-row state window from MM.
    input                                           t_data_vaild_from_mm,    // Tracker window from MM is valid.
    input                                           mm_end,
    //in_fifo
    input                                           datain_empty,           // Input token FIFO empty flag.
    //scan
    input   [INDEX_WIDTH - 1:0]                     l_index,
    //pq
    input                                           t_pq_empty,

    output  reg       [31: 0]                       collect_index_and_states,   // Output word: global index followed by STATE_WIDTH state bits.
    output  reg                                     en_write_to_fifo,           // Result FIFO write request.
    //mm
    output  reg                                     en_read_to_mm,              // Tracker read request to MM.
    output  reg       [INDEX_WIDTH - 1:0]           addr_to_mm,
    //udp_tx
    output  reg       [15:0]                        udp_tx_num,	// Total result payload size in bytes.
    output  reg                                     start_en	// Request transmission of the collected results.
    );

parameter   IDLE     = 2'b00;
parameter   WORK     = 2'b01;

reg  [1:0]   state_machine_tracker;
reg  [INDEX_WIDTH - 1:0]  t_index;              // Global position emitted by tracker.
reg  [2*UNIT_PER_LINE*STATE_WIDTH - 1:0]   check_num = {(2*UNIT_PER_LINE){11'b1000_0000_000}};    // Accepting-state mask used by the legacy filtered output path.
reg  [2*UNIT_PER_LINE*STATE_WIDTH - 1:0]   sign_num;     // Accepting-state flags used by the legacy filtered output path.
reg  [5:0]   deal_cnt;       // Current item offset within the buffered window.
reg  [1:0]   deal_in_cnt;    // Item counter used by the legacy accepting-state-only output path.
reg          en_read_to_mm_1;  // Keeps each tracker read request from being issued twice.
reg          track_end;   // Marks the final state window in the input stream.
reg          start_en_1;

always@(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        state_machine_tracker <= IDLE;
        t_index <= {(INDEX_WIDTH){1'b0}};
        deal_cnt <= 6'd0;
        sign_num <= 0;
        deal_in_cnt <= 2'd0;
        en_read_to_mm <= 1'b0;
        en_read_to_mm_1 <= 1'b0;
        track_end <= 1'b0;
        en_write_to_fifo <= 1'b0;
        udp_tx_num <= 16'd0;
        start_en <= 1'b0;
        start_en_1 <= 1'b0;
        addr_to_mm <= {(INDEX_WIDTH){1'b0}};
        collect_index_and_states <= 32'd0;
    end
    else if (pipeline_ce) begin
        case(state_machine_tracker)
            IDLE:begin
                en_write_to_fifo <= 1'b0;
                // Two-row data window.
//                if(((v_index[INDEX_WIDTH - 1:5] > t_index[INDEX_WIDTH - 1:5]) || (l_index[INDEX_WIDTH - 1:5] > t_index[INDEX_WIDTH - 1:5] && t_pq_empty)) && !en_read_to_mm_1 && !track_end)begin

                // Two-row data window.

				if(((v_index[INDEX_WIDTH - 1:5] > t_index[INDEX_WIDTH - 1:5]) && (v_success || v_continue)) && !en_read_to_mm_1 && !track_end)begin
                    en_read_to_mm <= 1'b1;
                    addr_to_mm <= t_index;
                    en_read_to_mm_1 <= 1'b1;
                end

                else if(datain_empty && t_pq_empty && !en_read_to_mm_1 && !track_end && (l_index != 0))begin
                    en_read_to_mm 	<= 1'b1;
                    en_read_to_mm_1 <= 1'b1;
                    addr_to_mm      <= t_index;
					//addr_to_mm 	<= addr_to_mm + 15'd32;
                    if(t_index + 6'd32 >= l_index)begin
                        track_end <= 1'b1;
                    end
                end
                else begin
                    en_read_to_mm <= 1'b0;
                end

				if (t_data_vaild_from_mm) begin
                    state_machine_tracker <= WORK;
                    deal_cnt              <= 6'd0;
                end

				/*
                if(t_data_vaild_from_mm)begin
                    sign_num <= check_num & t_states_from_mm;
                    state_machine_tracker <= WORK;
                end
                else
                    state_machine_tracker <= state_machine_tracker;
                end
				 */

				// Generate the result-transmission request after collection completes.
                if(start_en_1)begin	//track_end
                    start_en <= 1'b1;
                    start_en_1 <= 1'b0;
                end
                else begin
                    start_en <= 1'b0;
                end
            end

			WORK:begin	// Emit every state in the current implementation.
				if(!track_end)begin
					en_write_to_fifo <= 1'b1;
					udp_tx_num       <= udp_tx_num + 16'd4;

					// Pack the global index and state; the 32-bit output retains the low index bits.
					collect_index_and_states <= { (t_index + 32'd1), t_states_from_mm[deal_cnt*STATE_WIDTH +: STATE_WIDTH] };
					if (deal_cnt < 6'd31)
					begin
						// Advance to the next state in this window.
						deal_cnt <= deal_cnt + 6'd1;
						t_index  <= t_index + 32'd1;
					end
					else begin
						// Finish the window and release the MM read-request lock.
						deal_cnt              <= 6'd0;
						t_index               <= t_index + 32'd1;
						en_read_to_mm_1       <= 1'b0; // Allow the next MM read request.
						state_machine_tracker <= IDLE;
					end
				end
				else begin
					en_write_to_fifo <= 1'b1;
					udp_tx_num       <= udp_tx_num + 16'd4;

					// Pack the global index and state; the 32-bit output retains the low index bits.
					collect_index_and_states <= { (t_index + 32'd1), t_states_from_mm[deal_cnt*STATE_WIDTH +: STATE_WIDTH] };
					if (t_index < l_index - 32'd1)
					begin
						// Advance to the next state in this window.
						deal_cnt <= deal_cnt + 6'd1;
						t_index  <= t_index + 32'd1;
					end
					else begin
						// Finish the window and release the MM read-request lock.
						deal_cnt              <= 6'd0;
						t_index               <= t_index + 32'd1;
						en_read_to_mm_1       <= 1'b0; // Allow the next MM read request.
						state_machine_tracker <= IDLE;
						start_en_1 <= 1'b1;
					end
				end
			end

			/*
            WORK:begin
                if(sign_num == 0)begin
                    state_machine_tracker <= IDLE;
                    t_index <= t_index + 6'd32;
                    en_read_to_mm_1 <= 1'b0;
                end

                else begin

                    case(sign_num[deal_cnt*44 +: 44])
                        44'b0000_0000_000_0000_0000_000_0000_0000_000_0000_0000_000:begin
                            if(deal_cnt != 3'd7)begin
                                en_write_to_fifo <= 1'b0;
                                deal_cnt <= deal_cnt + 3'd1;
                                t_index <= t_index + 32'd4;
                            end

                            else begin
                                en_write_to_fifo <= 1'b0;
                                deal_cnt <= 3'd0;
                                state_machine_tracker <= IDLE;
                                en_read_to_mm_1 <= 1'b0;
                                t_index <= t_index + 32'd4;
                            end
                        end

                        44'b0000_0000_000_0000_0000_000_0000_0000_000_1000_0000_000:begin
                            if(deal_cnt != 3'd7)begin
                                deal_cnt <= deal_cnt + 3'd1;
                                en_write_to_fifo <= 1'b1;
                                udp_tx_num <= udp_tx_num + 16'd4;
                                collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                t_index <= t_index + 32'd4;
                            end

                            else begin
                                deal_cnt <= 3'd0;
                                en_write_to_fifo <= 1'b1;
                                udp_tx_num <= udp_tx_num + 16'd4;
                                collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                t_index <= t_index + 32'd4;
                                en_read_to_mm_1 <= 1'b0;
                                state_machine_tracker <= IDLE;
                            end
                        end

                        44'b0000_0000_000_0000_0000_000_1000_0000_000_0000_0000_000:begin
                            if(deal_cnt != 3'd7)begin
                                deal_cnt <= deal_cnt + 3'd1;
                                en_write_to_fifo <= 1'b1;
                                udp_tx_num <= udp_tx_num + 16'd4;
                                collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                t_index <= t_index + 32'd4;
                            end

                            else begin
                                deal_cnt <= 3'd0;
                                en_write_to_fifo <= 1'b1;
                                udp_tx_num <= udp_tx_num + 16'd4;
                                collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                t_index <= t_index + 32'd4;
                                en_read_to_mm_1 <= 1'b0;
                                state_machine_tracker <= IDLE;
                            end
                        end

                        44'b0000_0000_000_0000_0000_000_1000_0000_000_1000_0000_000:begin
                            if(deal_cnt != 3'd7)begin
                                if(deal_in_cnt == 2'd0)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= deal_cnt + 3'd1;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                end
                            end

                            else begin
                                if(deal_in_cnt == 2'd0)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= 3'd0;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                    en_read_to_mm_1 <= 1'b0;
                                    state_machine_tracker <= IDLE;
                                end
                            end
                        end

                        44'b0000_0000_000_1000_0000_000_0000_0000_000_0000_0000_000:begin     //0100
                            if(deal_cnt != 3'd7)begin
                                deal_cnt <= deal_cnt + 3'd1;
                                en_write_to_fifo <= 1'b1;
                                udp_tx_num <= udp_tx_num + 16'd4;
                                collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                t_index <= t_index + 32'd4;
                            end

                            else begin
                                deal_cnt <= 3'd0;
                                en_write_to_fifo <= 1'b1;
                                udp_tx_num <= udp_tx_num + 16'd4;
                                collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                t_index <= t_index + 32'd4;
                                en_read_to_mm_1 <= 1'b0;
                                state_machine_tracker <= IDLE;
                            end
                        end

                        44'b0000_0000_000__1000_0000_000__0000_0000_000__1000_0000_000:begin     //0101
                            if(deal_cnt != 3'd7)begin
                                if(deal_in_cnt == 2'd0)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= deal_cnt + 3'd1;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                end
                            end

                            else begin
                                if(deal_in_cnt == 2'd0)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= 3'd0;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                    en_read_to_mm_1 <= 1'b0;
                                    state_machine_tracker <= IDLE;
                                end
                            end
                        end

                        44'b0000_0000_000__1000_0000_000__1000_0000_000__0000_0000_000:begin     //0110
                            if(deal_cnt != 3'd7)begin
                                if(deal_in_cnt == 2'd0)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= deal_cnt + 3'd1;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                end
                            end

                            else begin
                                if(deal_in_cnt == 2'd0)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= 3'd0;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                    en_read_to_mm_1 <= 1'b0;
                                    state_machine_tracker <= IDLE;
                                end
                            end
                        end

                        44'b0000_0000_000__1000_0000_000__1000_0000_000__1000_0000_000:begin     //0111
                            if(deal_cnt != 3'd7)begin
                                if(deal_in_cnt == 2'd0)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else if(deal_in_cnt == 2'd1)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= deal_cnt + 3'd1;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                end
                            end

                            else begin
                                if(deal_in_cnt == 2'd0)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;

                                end

                                else if(deal_in_cnt == 2'd1)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= 3'd0;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                    en_read_to_mm_1 <= 1'b0;
                                    state_machine_tracker <= IDLE;
                                end
                            end
                        end

                        44'b1000_0000_000__0000_0000_000__0000_0000_000__0000_0000_000:begin     //1000
                            if(deal_cnt != 3'd7)begin
                                deal_cnt <= deal_cnt + 3'd1;
                                en_write_to_fifo <= 1'b1;
                                udp_tx_num <= udp_tx_num + 16'd4;
                                collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                t_index <= t_index + 32'd4;
                            end

                            else begin
                                deal_cnt <= 3'd0;
                                en_write_to_fifo <= 1'b1;
                                udp_tx_num <= udp_tx_num + 16'd4;
                                collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                t_index <= t_index + 32'd4;
                                en_read_to_mm_1 <= 1'b0;
                                state_machine_tracker <= IDLE;
                            end
                        end

                        44'b1000_0000_000__0000_0000_000__0000_0000_000__1000_0000_000:begin     //1001
                            if(deal_cnt != 3'd7)begin
                                if(deal_in_cnt == 2'd0)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt +2'd1;
                                end

                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= deal_cnt + 3'd1;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                end
                            end

                            else begin
                                if(deal_in_cnt == 2'd0)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= 3'd0;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                    en_read_to_mm_1 <= 1'b0;
                                    state_machine_tracker <= IDLE;
                                end
                            end
                        end

                        44'b1000_0000_000__0000_0000_000__1000_0000_000__0000_0000_000:begin     //1010
                            if(deal_cnt != 3'd7)begin
                                if(deal_in_cnt == 2'd0)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= deal_cnt + 3'd1;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                end
                            end

                            else begin
                                if(deal_in_cnt == 2'd0)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= 3'd0;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                    en_read_to_mm_1 <= 1'b0;
                                    state_machine_tracker <= IDLE;
                                end
                            end
                        end

                        44'b1000_0000_000__0000_0000_000__1000_0000_000__1000_0000_000:begin     //1011
                            if(deal_cnt != 3'd7)begin
                                if(deal_in_cnt == 2'd0)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;

                                end

                                else if(deal_in_cnt == 2'd1)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= deal_cnt + 3'd1;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                end
                            end

                            else begin
                                if(deal_in_cnt == 2'd0)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else if(deal_in_cnt == 2'd1)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= 3'd0;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                    en_read_to_mm_1 <= 1'b0;
                                    state_machine_tracker <= IDLE;
                                end
                            end
                        end

                        44'b1000_0000_000__1000_0000_000__0000_0000_000__0000_0000_000:begin     //1100
                            if(deal_cnt != 3'd7)begin
                                if(deal_in_cnt == 2'd0)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= deal_cnt + 3'd1;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                end
                            end

                            else begin
                                if(deal_in_cnt == 2'd0)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= 3'd0;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                    en_read_to_mm_1 <= 1'b0;
                                    state_machine_tracker <= IDLE;
                                end
                            end
                        end

                        44'b1000_0000_000__1000_0000_000__0000_0000_000__1000_0000_000:begin     //1101
                            if(deal_cnt != 3'd7)begin
                                if(deal_in_cnt == 2'd0)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;

                                end

                                else if(deal_in_cnt == 2'd1)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= deal_cnt + 3'd1;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                end
                            end

                            else begin
                                if(deal_in_cnt == 2'd0)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;

                                end

                                else if(deal_in_cnt == 2'd1)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= 3'd0;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                    en_read_to_mm_1 <= 1'b0;
                                    state_machine_tracker <= IDLE;
                                end
                            end
                        end

                        44'b1000_0000_000__1000_0000_000__1000_0000_000__0000_0000_000:begin     //1110
                            if(deal_cnt != 3'd7)begin
                                if(deal_in_cnt == 2'd0)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else if(deal_in_cnt == 2'd1)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= deal_cnt + 3'd1;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                end
                            end

                            else begin
                                if(deal_in_cnt == 2'd0)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else if(deal_in_cnt == 2'd1)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= 3'd0;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                    en_read_to_mm_1 <= 1'b0;
                                    state_machine_tracker <= IDLE;
                                end
                            end
                        end

                        44'b1000_0000_000__1000_0000_000__1000_0000_000__1000_0000_000:begin     //1111
                            if(deal_cnt != 3'd7)begin
                                if(deal_in_cnt == 2'd0)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else if(deal_in_cnt == 2'd1)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else if(deal_in_cnt == 2'd2)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= deal_cnt + 3'd1;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                end
                            end

                            else begin
                                if(deal_in_cnt == 2'd0)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else if(deal_in_cnt == 2'd1)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else if(deal_in_cnt == 2'd2)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end

                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= 3'd0;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                    en_read_to_mm_1 <= 1'b0;
                                    state_machine_tracker <= IDLE;
                                end
                            end
                        end

                        default:;
                    endcase
                end

                if(track_end)begin
                    start_en_1 <= 1'b1;
                end
            end
			 */

            default:state_machine_tracker <= IDLE;
        endcase
    end
end

endmodule

