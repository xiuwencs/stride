// Serialize result words as Ethernet/IPv4/UDP frames.
// The outer controller divides the result payload into packets of at most
// 1472 bytes and inserts inter-packet gaps. The inner controller emits headers,
// payload, and Ethernet FCS, then requests a fresh CRC seed for the next frame.

`timescale  1ns/1ns
////////////////////////////////////////////////////////////////////////
// Author  : EmbedFire / Modified by AI Assistant
// Platform: EmbedFire FPGA development boards.
////////////////////////////////////////////////////////////////////////

module udp_tx(
    input                clk        , // Module clock.
    input                rst_n      , // Active-low asynchronous reset.

    input                tx_start_en, // Start request; the transmitter detects its rising edge.
    input        [31:0]  tx_data    , // Next 32-bit payload word from the result FIFO.
    input        [15:0]  tx_byte_num, // Total payload size in bytes across all transmitted packets.
    input        [31:0]  crc_data   , // Registered CRC accumulator.
    input         [7:0]  crc_next   , // Combinational CRC value after the current byte.
    output  reg          tx_done    , // One-cycle pulse after all output packets have been sent.
    output  reg          tx_req     , // Result FIFO read request.
    output  reg          gmii_tx_en , // GMII transmit-data valid.
    output  reg  [7:0]   gmii_txd   , // Eight-bit GMII transmit data.
    output  reg          crc_en     , // Enables the CRC update for the current byte.
    output  reg          crc_clr      // Restores the CRC seed between frames.
    );

//parameter define
parameter BOARD_MAC = 48'hff_ff_ff_ff_ff_ff;
parameter BOARD_IP  = {8'd0,8'd0,8'd0,8'd0};
parameter  DES_MAC   = 48'hff_ff_ff_ff_ff_ff;
parameter  DES_IP    = {8'd0,8'd0,8'd0,8'd0};

localparam  st_idle      = 7'b000_0001;
localparam  st_check_sum = 7'b000_0010;
localparam  st_preamble  = 7'b000_0100;
localparam  st_eth_head  = 7'b000_1000;
localparam  st_ip_head   = 7'b001_0000;
localparam  st_tx_data   = 7'b010_0000;
localparam  st_crc       = 7'b100_0000;

localparam  ETH_TYPE     = 16'h0800  ;
localparam  MIN_DATA_NUM = 16'd18    ;

//---------------------------------------------------------
// Multi-packet transmit control.
//---------------------------------------------------------
localparam MAX_TX_DATA_NUM = 16'd1472; // Maximum UDP payload: 1500-byte MTU minus IPv4/UDP headers, word aligned.
localparam M_IDLE = 3'd0;
localparam M_SEND = 3'd1;
localparam M_WAIT = 3'd2;
localparam M_IPG  = 3'd3;

//reg define
reg  [6:0]   cur_state      ;
reg  [6:0]   next_state     ;

reg  [7:0]   preamble[7:0]  ;
reg  [7:0]   eth_head[13:0] ;
reg  [31:0]  ip_head[6:0]   ;

reg          start_en_d0    ;
reg          start_en_d1    ;
reg  [15:0]  tx_data_num    ; // Payload size of the current packet in bytes.
reg  [15:0]  total_num      ;
reg          trig_tx_en     ;
reg  [15:0]  udp_num        ;
reg          skip_en        ;
reg  [4:0]   cnt            ;
reg  [31:0]  check_buffer   ;
reg  [1:0]   tx_bit_sel     ;
reg  [15:0]  data_cnt       ;
reg          tx_done_t      ; // Completion pulse for one Ethernet frame.
reg  [4:0]   real_add_cnt   ;

// Multi-packet transmit state.
reg  [2:0]   m_state;
reg  [15:0]  remain_bytes;    // Payload bytes still to be transmitted.
reg  [15:0]  current_bytes;   // Payload bytes in the current packet.
reg  [7:0]   ipg_timer;       // Inter-packet gap timer.
reg          sub_tx_start;    // Starts the single-packet transmitter.

//wire define
wire         pos_start_en    ;
wire [15:0]  real_tx_data_num;

//*****************************************************
//** main code
//*****************************************************

assign  pos_start_en = (~start_en_d1) & start_en_d0;
assign  real_tx_data_num = (tx_data_num >= MIN_DATA_NUM)
                           ? tx_data_num : MIN_DATA_NUM;

// Detect the rising edge of the transmit request.
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        start_en_d0 <= 1'b0;
        start_en_d1 <= 1'b0;
    end
    else begin
        start_en_d0 <= tx_start_en;
        start_en_d1 <= start_en_d0;
    end
end

//---------------------------------------------------------
// Split the result stream into UDP packets of at most 1472 bytes.
//---------------------------------------------------------
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        m_state <= M_IDLE;
        remain_bytes <= 16'd0;
        current_bytes <= 16'd0;
        sub_tx_start <= 1'b0;
        ipg_timer <= 8'd0;
        tx_done <= 1'b0;
    end else begin
        sub_tx_start <= 1'b0;
        tx_done <= 1'b0;
        case(m_state)
            M_IDLE: begin
                if(pos_start_en) begin
                    remain_bytes <= tx_byte_num;
                    m_state <= M_SEND;
                end
            end
            M_SEND: begin
                // Limit this packet to the configured maximum payload size.
                if(remain_bytes > MAX_TX_DATA_NUM) begin
                    current_bytes <= MAX_TX_DATA_NUM;
                    remain_bytes <= remain_bytes - MAX_TX_DATA_NUM;
                end else begin
                    current_bytes <= remain_bytes;
                    remain_bytes <= 16'd0;
                end
                sub_tx_start <= 1'b1;
                m_state <= M_WAIT;
            end
            M_WAIT: begin
                if(tx_done_t) begin
                    if(remain_bytes == 16'd0) begin
                        m_state <= M_IDLE;
                        tx_done <= 1'b1;
                    end else begin
                        m_state <= M_IPG;
                        ipg_timer <= 8'd0;
                    end
                end
            end
            M_IPG: begin
                // Wait for the Ethernet inter-packet gap before starting the next frame.
                if(ipg_timer >= 8'd20) begin
                    m_state <= M_SEND;
                end else begin
                    ipg_timer <= ipg_timer + 1'b1;
                end
            end
            default: m_state <= M_IDLE;
        endcase
    end
end

// Latch the payload byte count for the current packet.
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        tx_data_num <= 16'd0;
        total_num <= 16'd0;
        udp_num <= 16'd0;
    end
    else begin
        // Latch packet metadata on the per-packet start request.
        if(sub_tx_start && cur_state==st_idle) begin
            tx_data_num <= current_bytes;
            total_num <= current_bytes + 16'd28;
            udp_num <= current_bytes + 16'd8;
        end
    end
end

// Start the single-packet transmit sequencer.
always @(posedge clk or negedge rst_n) begin
    if(!rst_n)
        trig_tx_en <= 1'b0;
    else
        // Use the per-packet controller to start this frame.
        trig_tx_en <= sub_tx_start;
end

always @(posedge clk or negedge rst_n) begin
    if(!rst_n)
        cur_state <= st_idle;
    else
        cur_state <= next_state;
end

always @(*) begin
    next_state = st_idle;
    case(cur_state)
        st_idle     : begin
            if(skip_en)
                next_state = st_check_sum;
            else
                next_state = st_idle;
        end
        st_check_sum: begin
            if(skip_en)
                next_state = st_preamble;
            else
                next_state = st_check_sum;
        end
        st_preamble : begin
            if(skip_en)
                next_state = st_eth_head;
            else
                next_state = st_preamble;
        end
        st_eth_head : begin
            if(skip_en)
                next_state = st_ip_head;
            else
                next_state = st_eth_head;
        end
        st_ip_head : begin
            if(skip_en)
                next_state = st_tx_data;
            else
                next_state = st_ip_head;
        end
        st_tx_data : begin
            if(skip_en)
                next_state = st_crc;
            else
                next_state = st_tx_data;
        end
        st_crc: begin
            if(skip_en)
                next_state = st_idle;
            else
                next_state = st_crc;
        end
        default : next_state = st_idle;
    endcase
end

// Serialize Ethernet, IPv4, UDP, payload, and FCS bytes.
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        skip_en <= 1'b0;
        cnt <= 5'd0;
        check_buffer <= 32'd0;
        ip_head[1][31:16] <= 16'd0;
        tx_bit_sel <= 2'b0;
        crc_en <= 1'b0;
        gmii_tx_en <= 1'b0;
        gmii_txd <= 8'd0;
        tx_req <= 1'b0;
        tx_done_t <= 1'b0;
        data_cnt <= 16'd0;
        real_add_cnt <= 5'd0;

        preamble[0] <= 8'h55;
        preamble[1] <= 8'h55;
        preamble[2] <= 8'h55;
        preamble[3] <= 8'h55;
        preamble[4] <= 8'h55;
        preamble[5] <= 8'h55;
        preamble[6] <= 8'h55;
        preamble[7] <= 8'hd5;

        eth_head[0] <= DES_MAC[47:40];
        eth_head[1] <= DES_MAC[39:32];
        eth_head[2] <= DES_MAC[31:24];
        eth_head[3] <= DES_MAC[23:16];
        eth_head[4] <= DES_MAC[15:8];
        eth_head[5] <= DES_MAC[7:0];

        eth_head[6] <= BOARD_MAC[47:40];
        eth_head[7] <= BOARD_MAC[39:32];
        eth_head[8] <= BOARD_MAC[31:24];
        eth_head[9] <= BOARD_MAC[23:16];
        eth_head[10] <= BOARD_MAC[15:8];
        eth_head[11] <= BOARD_MAC[7:0];

        eth_head[12] <= ETH_TYPE[15:8];
        eth_head[13] <= ETH_TYPE[7:0];
    end
    else begin
        skip_en <= 1'b0;
        tx_req <= 1'b0;
        crc_en <= 1'b0;
        gmii_tx_en <= 1'b0;
        tx_done_t <= 1'b0;
        case(next_state)
            st_idle     : begin
                if(trig_tx_en) begin
                    skip_en <= 1'b1;
                    ip_head[0] <= {8'h45,8'h00,total_num};
                    // Increment the IPv4 identification field for each transmitted packet.
                    ip_head[1][31:16] <= ip_head[1][31:16] + 1'b1;
                    ip_head[1][15:0] <= 16'h4000;
                    ip_head[2] <= {8'h40,8'd17,16'h0};
                    ip_head[3] <= BOARD_IP;
                    ip_head[4] <= DES_IP;
                    ip_head[5] <= {16'd1234,16'd1234};
                    ip_head[6] <= {udp_num,16'h0000};
                end
            end
            st_check_sum: begin
                cnt <= cnt + 5'd1;
                if(cnt == 5'd0) begin
                    check_buffer <= ip_head[0][31:16] + ip_head[0][15:0]
                                    + ip_head[1][31:16] + ip_head[1][15:0]
                                    + ip_head[2][31:16] + ip_head[2][15:0]
                                    + ip_head[3][31:16] + ip_head[3][15:0]
                                    + ip_head[4][31:16] + ip_head[4][15:0];
                end
                else if(cnt == 5'd1)
                    check_buffer <= check_buffer[31:16] + check_buffer[15:0];
                else if(cnt == 5'd2) begin
                    check_buffer <= check_buffer[31:16] + check_buffer[15:0];
                end
                else if(cnt == 5'd3) begin
                    skip_en <= 1'b1;
                    cnt <= 5'd0;
                    ip_head[2][15:0] <= ~check_buffer[15:0];
                end
            end
            st_preamble : begin
                gmii_tx_en <= 1'b1;
                gmii_txd <= preamble[cnt];
                if(cnt == 5'd7) begin
                    skip_en <= 1'b1;
                    cnt <= 5'd0;
                end
                else
                    cnt <= cnt + 5'd1;
            end
            st_eth_head : begin
                gmii_tx_en <= 1'b1;
                crc_en <= 1'b1;
                gmii_txd <= eth_head[cnt];
                if (cnt == 5'd13) begin
                    skip_en <= 1'b1;
                    cnt <= 5'd0;
                end
                else
                    cnt <= cnt + 5'd1;
            end
            st_ip_head  : begin
                crc_en <= 1'b1;
                gmii_tx_en <= 1'b1;
                tx_bit_sel <= tx_bit_sel + 2'd1;
                if(tx_bit_sel == 3'd0)
                    gmii_txd <= ip_head[cnt][31:24];
                else if(tx_bit_sel == 3'd1)
                    gmii_txd <= ip_head[cnt][23:16];
                else if(tx_bit_sel == 3'd2) begin
                    gmii_txd <= ip_head[cnt][15:8];
                    if(cnt == 5'd6) begin
                        tx_req <= 1'b1;
                    end
                end
                else if(tx_bit_sel == 3'd3) begin
                    gmii_txd <= ip_head[cnt][7:0];
                    if(cnt == 5'd6) begin
                        skip_en <= 1'b1;
                        cnt <= 5'd0;
                    end
                    else
                        cnt <= cnt + 5'd1;
                end
            end
            st_tx_data  : begin
                if(tx_data_num != 16'd0)begin
                    crc_en <= 1'b1;
                    gmii_tx_en <= 1'b1;
                    tx_bit_sel <= tx_bit_sel + 3'd1;
                    if(data_cnt < tx_data_num - 16'd1)
                        data_cnt <= data_cnt + 16'd1;
                    else if(data_cnt == tx_data_num - 16'd1)begin
                        gmii_txd <= 8'd0;
                        if(data_cnt + real_add_cnt < real_tx_data_num - 16'd1)
                            real_add_cnt <= real_add_cnt + 5'd1;
                        else begin
                            skip_en <= 1'b1;
                            data_cnt <= 16'd0;
                            real_add_cnt <= 5'd0;
                            tx_bit_sel <= 3'd0;
                        end
                    end
                    if(tx_bit_sel == 1'b0)
                        gmii_txd <= tx_data[31:24];
                    else if(tx_bit_sel == 3'd1)
                        gmii_txd <= tx_data[23:16];
                    else if(tx_bit_sel == 3'd2) begin
                        gmii_txd <= tx_data[15:8];
                        if(data_cnt != tx_data_num - 16'd2)
                            tx_req <= 1'b1;
                    end
                    else if(tx_bit_sel == 3'd3)
                        gmii_txd <= tx_data[7:0];
                end
                else begin
                    crc_en <= 1'b1;
                    gmii_tx_en <= 1'b1;
                    if(data_cnt < real_tx_data_num - 16'd1)begin
                        data_cnt <= data_cnt + 16'd1;
                        gmii_txd <= 8'h30;
                    end
                    else begin
                        skip_en <= 1'b1;
                        data_cnt <= 16'd0;
                    end
                end
            end
            st_crc      : begin
                gmii_tx_en <= 1'b1;
                tx_bit_sel <= tx_bit_sel + 3'd1;
                if(tx_bit_sel == 3'd0)
                    gmii_txd <= {~crc_next[0], ~crc_next[1], ~crc_next[2],~crc_next[3],
                                 ~crc_next[4], ~crc_next[5], ~crc_next[6],~crc_next[7]};
                else if(tx_bit_sel == 3'd1)
                    gmii_txd <= {~crc_data[16], ~crc_data[17], ~crc_data[18],~crc_data[19],
                                 ~crc_data[20], ~crc_data[21], ~crc_data[22],~crc_data[23]};
                else if(tx_bit_sel == 3'd2) begin
                    gmii_txd <= {~crc_data[8], ~crc_data[9], ~crc_data[10],~crc_data[11],
                                 ~crc_data[12], ~crc_data[13], ~crc_data[14],~crc_data[15]};
                end
                else if(tx_bit_sel == 3'd3) begin
                    gmii_txd <= {~crc_data[0], ~crc_data[1], ~crc_data[2],~crc_data[3],
                                 ~crc_data[4], ~crc_data[5], ~crc_data[6],~crc_data[7]};
                    tx_done_t <= 1'b1;
                    skip_en <= 1'b1;
                end
            end
            default :;
        endcase
    end
end

// Reset the CRC accumulator between frames.
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        crc_clr <= 1'b0;
    end
    else begin
        crc_clr <= tx_done_t; // Reset CRC after each transmitted frame.
    end
end

endmodule
