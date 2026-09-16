// UDP payload, network byte order:
//   0x53545455 ("STTU"), {version=1, opcode=1, count[15:0]},
//   count * {address[31:0], state[31:0]}, checksum[31:0].
// The unsigned 32-bit sum of ALL words, including checksum, must be zero.
// Validate the entire packet before changing the live table. A busy-time packet
// is rejected in full. Only COMMIT stalls the matching pipeline.
module stt_inband_update #(
    parameter ADDR_WIDTH = 18,
    parameter STATE_WIDTH = 11,
    parameter MAX_ENTRIES = 128
)(
    input wire clk,
    input wire rst_n,
    input wire packet_start,
    input wire packet_done,
    input wire packet_abort,
    input wire [15:0] payload_bytes,
    input wire word_valid,
    input wire [31:0] word_data,
    output wire busy,
    output wire write_en,
    output wire [ADDR_WIDTH-1:0] write_addr,
    output wire [STATE_WIDTH-1:0] write_data,
    output reg update_done,
    output reg update_error
);
    localparam IDLE = 2'd0, RECEIVE = 2'd1,
               CHECK = 2'd2, COMMIT = 2'd3;
    localparam BUFFER_BITS = (MAX_ENTRIES <= 1) ? 1 : $clog2(MAX_ENTRIES);
    reg [1:0] state;
    reg [15:0] bytes_expected, word_index, entry_count;
    reg [31:0] checksum;
    reg invalid;
    reg [BUFFER_BITS-1:0] commit_index;
    reg [ADDR_WIDTH-1:0] addr_buffer [0:MAX_ENTRIES-1];
    reg [STATE_WIDTH-1:0] data_buffer [0:MAX_ENTRIES-1];
    wire [15:0] entry_index = (word_index - 16'd2) >> 1;

    assign busy = (state == COMMIT);
    assign write_en = busy && rst_n;
    assign write_addr = addr_buffer[commit_index];
    assign write_data = data_buffer[commit_index];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= IDLE;
            bytes_expected <= 0;
            word_index <= 0;
            entry_count <= 0;
            checksum <= 0;
            invalid <= 0;
            commit_index <= 0;
            update_done <= 0;
            update_error <= 0;
        end else begin
            update_done <= 0;
            update_error <= 0;
            case (state)
                IDLE: if (packet_start) begin
                    state <= RECEIVE;
                    bytes_expected <= payload_bytes;
                    word_index <= 0;
                    entry_count <= 0;
                    checksum <= 0;
                    invalid <= (payload_bytes < 20 || payload_bytes[1:0] != 0 ||
                                payload_bytes > 12 + 8 * MAX_ENTRIES);
                end
                RECEIVE: begin
                    if (word_valid) begin
                        word_index <= word_index + 1'b1;
                        checksum <= checksum + word_data;
                        if (word_index == 0) begin
                            if (word_data != 32'h53545455) invalid <= 1;
                        end else if (word_index == 1) begin
                            entry_count <= word_data[15:0];
                            if (word_data[31:16] != 16'h0101 ||
                                word_data[15:0] == 0 || word_data[15:0] > MAX_ENTRIES ||
                                {16'b0, bytes_expected} != 32'd12 + 8 * word_data[15:0])
                                invalid <= 1;
                        end else if (entry_index < entry_count && entry_index < MAX_ENTRIES) begin
                            if (!word_index[0]) begin
                                addr_buffer[entry_index[BUFFER_BITS-1:0]] <= word_data[ADDR_WIDTH-1:0];
                                if ((word_data >> ADDR_WIDTH) != 0) invalid <= 1;
                            end else begin
                                data_buffer[entry_index[BUFFER_BITS-1:0]] <= word_data[STATE_WIDTH-1:0];
                                if ((word_data >> STATE_WIDTH) != 0) invalid <= 1;
                            end
                        end
                    end
                    // CHECK is a separate cycle: the final word and done may coincide.
                    if (packet_done) state <= CHECK;
                    if (packet_abort || packet_start) begin
                        state <= IDLE;
                        update_error <= 1;
                    end
                end
                CHECK: begin
                    if (invalid || checksum != 0 ||
                        {word_index, 2'b00} != {2'b00, bytes_expected}) begin
                        state <= IDLE;
                        update_error <= 1;
                    end else begin
                        commit_index <= 0;
                        state <= COMMIT;
                    end
                end
                COMMIT: begin
                    if (packet_start) update_error <= 1;
                    if ({{(16-BUFFER_BITS){1'b0}}, commit_index} == entry_count - 1'b1) begin
                        state <= IDLE;
                        update_done <= 1;
                    end else commit_index <= commit_index + 1'b1;
                end
                default: state <= IDLE;
            endcase
        end
    end
endmodule
