// GMII Ethernet/IPv4/UDP receive parser and 8-to-32-bit payload assembler.
// Packet-start metadata classifies the STT update port before payload words
// arrive. Ordinary completion levels are preserved across update packets.
// A truncated payload generates rec_abort. Update traffic must be UDP and
// unfragmented; this parser does not validate Ethernet FCS or IP/UDP checksums.

`timescale  1ns/1ns
////////////////////////////////////////////////////////////////////////
// Author  : EmbedFire
// Platform: EmbedFire FPGA development boards.
// Company : http://www.embedfire.com
// Forum   : http://www.firebbs.cn
// Store   : https://fire-stm32.taobao.com
////////////////////////////////////////////////////////////////////////

module udp_rx(
    input                clk         ,    // Module clock.
    input                rst_n       ,    // Active-low asynchronous reset.

    input                gmii_rx_dv  ,    // GMII receive-data valid.
    input        [7:0]   gmii_rxd    ,    // Eight-bit GMII receive data.
    output  reg          rec_one_done,    // Completion indication for an ordinary data packet.
    output  reg          rec_all_done,    // Ordinary input-stream completion level; update packets leave it unchanged.
    output  reg          rec_en      ,    // One-cycle valid strobe for the assembled payload word.
    output  reg  [31:0]  rec_data    ,    // Payload word, with the earliest byte in bits [31:24].
    output reg           rec_start, // Packet start; rec_update and rec_payload_len are valid with this pulse.
    output reg           rec_done, // Payload complete; may coincide with the final rec_en word.
    output reg           rec_abort, // Truncated-payload indication.
    output reg           rec_update, // True for the reserved STT update destination port.
    output wire [15:0]   rec_payload_len, // Declared UDP payload length, available before the first word.
    output  reg  [15:0]  rec_byte_num     // Payload byte count reported at packet completion.
    );

//parameter define

parameter STT_UPDATE_PORT = 16'h5354;
parameter BOARD_MAC = 48'hff_ff_ff_ff_ff_ff;

parameter BOARD_IP = {8'd0,8'd0,8'd0,8'd0};

localparam  st_idle     = 7'b000_0001; // Wait for the next frame.
localparam  st_preamble = 7'b000_0010; // Receive the preamble and start delimiter.
localparam  st_eth_head = 7'b000_0100; // Process the Ethernet header.
localparam  st_ip_head  = 7'b000_1000; // Process the IPv4 header.
localparam  st_udp_head = 7'b001_0000; // Process the UDP header.
localparam  st_rx_data  = 7'b010_0000; // Assemble payload words.
localparam  st_rx_end   = 7'b100_0000; // Finish this receive transaction.

localparam  ETH_TYPE    = 16'h0800   ; // Ethernet type for IPv4.

//reg define
reg  [6:0]   cur_state       ;
reg  [6:0]   next_state      ;

reg          skip_en         ; // Advances the receive parser to the next header or payload stage.
reg          error_en        ; // Rejects the current frame after a parser error.
reg  [4:0]   cnt             ; // Byte offset within the current header.
reg  [47:0]  des_mac         ; // Destination MAC address assembled from the frame.
reg  [15:0]  eth_type        ; // Received Ethernet type field.
reg  [31:0]  des_ip          ; // Destination IPv4 address assembled from the frame.
reg  [5:0]   ip_head_byte_num; // IPv4 header length in bytes.
reg  [15:0]  udp_byte_num    ; // UDP header plus payload length in bytes.
reg  [15:0]  data_byte_num   ; // UDP payload length in bytes.
reg  [15:0]  data_cnt        ; // Payload byte counter.
reg  [1:0]   rec_en_cnt      ; // Byte position within a 32-bit payload word.
reg [15:0] udp_dest_port;
reg [15:0] ip_fragment;
reg [7:0] ip_protocol;
assign rec_payload_len = data_byte_num;
reg          sharding_end    ; // Legacy end-of-stream indication derived from the IPv4 MF bit.

//*****************************************************
//**                    main code
//*****************************************************

always @(posedge clk or negedge rst_n) begin
    if(!rst_n)
        cur_state <= st_idle;
    else
        cur_state <= next_state;
end

always @(*) begin
    next_state = st_idle;
    case(cur_state)
        st_idle : begin                                     // Wait for the next frame.
            if(skip_en)
                next_state = st_preamble;
            else
                next_state = st_idle;
        end
        st_preamble : begin                                 // Receive the preamble and start delimiter.
            if(skip_en)
                next_state = st_eth_head;
            else if(error_en)
                next_state = st_rx_end;
            else
                next_state = st_preamble;
        end
        st_eth_head : begin                                 // Process the Ethernet header.
            if(skip_en)
                next_state = st_ip_head;
            else if(error_en)
                next_state = st_rx_end;
            else
                next_state = st_eth_head;
        end
        st_ip_head : begin                                  // Process the IPv4 header.
            if(skip_en)
                next_state = st_udp_head;
            else if(error_en)
                next_state = st_rx_end;
            else
                next_state = st_ip_head;
        end
        st_udp_head : begin                                 // Process the UDP header.
            if(error_en)
                next_state = st_rx_end;
            else if(skip_en)
                next_state = st_rx_data;
            else
                next_state = st_udp_head;
        end
        st_rx_data : begin                                  // Assemble payload words.
            if(skip_en)
                next_state = st_rx_end;
            else
                next_state = st_rx_data;
        end
        st_rx_end : begin                                   // Finish this receive transaction.
            if(skip_en)
                next_state = st_idle;
            else
                next_state = st_rx_end;
        end
        default : next_state = st_idle;
    endcase
    // Recover from a frame that ends before its declared headers or payload are complete.
    if (!gmii_rx_dv && cur_state != st_idle && cur_state != st_rx_end)
        next_state = st_idle;
end

always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        skip_en <= 1'b0;
        error_en <= 1'b0;
        cnt <= 5'd0;
        des_mac <= 48'd0;
        eth_type <= 16'd0;
        des_ip <= 32'd0;
        ip_head_byte_num <= 6'd0;
        udp_byte_num <= 16'd0;
        data_byte_num <= 16'd0;
        data_cnt <= 16'd0;
        rec_en_cnt <= 2'd0;
        rec_en <= 1'b0;
        rec_data <= 32'd0;
        rec_all_done <= 1'b0;
        rec_byte_num <= 16'd0;
        sharding_end <= 1'd0;
        rec_one_done <= 1'd0;
        rec_start <= 0;
        rec_done <= 0;
        rec_abort <= 0;
        rec_update <= 0;
        udp_dest_port <= 0;
        ip_fragment <= 0;
        ip_protocol <= 0;
    end
    else begin
        skip_en <= 1'b0;
        error_en <= 1'b0;
        rec_en <= 1'b0;
        rec_start <= 0;
        rec_done <= 0;
        rec_abort <= !gmii_rx_dv && cur_state == st_rx_data && !skip_en;
        case(next_state)
            st_idle : begin
                cnt <= 5'd0;
                des_mac <= 48'd0;
                eth_type <= 16'd0;
                des_ip <= 32'd0;
                ip_head_byte_num <= 6'd0;
                udp_byte_num <= 16'd0;
                data_byte_num <= 16'd0;
                data_cnt <= 16'd0;
                rec_en_cnt <= 2'd0;
                rec_data <= 32'd0;
                rec_byte_num <= 16'd0;
                rec_one_done <= 1'd0;
                if((gmii_rx_dv == 1'b1) && (gmii_rxd == 8'h55))begin
                    skip_en <= 1'b1;
                    sharding_end <= 1'd0;
                    // Keep the data-stream completion level across update packets.
                end
            end
            st_preamble : begin
                if(gmii_rx_dv) begin                         // Validate the Ethernet preamble and start-of-frame delimiter.
                    cnt <= cnt + 5'd1;
                    if((cnt < 5'd6) && (gmii_rxd != 8'h55))  // Seven preamble bytes of 0x55.
                        error_en <= 1'b1;
                    else if(cnt==5'd6) begin
                        cnt <= 5'd0;
                        if(gmii_rxd==8'hd5)                  // Start-of-frame delimiter 0xD5.
                            skip_en <= 1'b1;
                        else
                            error_en <= 1'b1;
                    end
                end
            end
            st_eth_head : begin
                if(gmii_rx_dv) begin
                    cnt <= cnt + 5'b1;
                    if(cnt < 5'd6)
                        des_mac <= {des_mac[39:0],gmii_rxd};
                    else if(cnt == 5'd12)
                        eth_type[15:8] <= gmii_rxd;
                    else if(cnt == 5'd13) begin
                        eth_type[7:0] <= gmii_rxd;
                        cnt <= 5'd0;
                        // Accept the local or broadcast destination MAC address.
                        if(((des_mac == BOARD_MAC) ||(des_mac == 48'hff_ff_ff_ff_ff_ff))
                       && eth_type[15:8] == ETH_TYPE[15:8] && gmii_rxd == ETH_TYPE[7:0])
                            skip_en <= 1'b1;
                        else
                            error_en <= 1'b1;
                    end
                end
            end
            st_ip_head : begin
                if(gmii_rx_dv) begin
                    cnt <= cnt + 5'd1;
                    if(cnt == 5'd0)
                        ip_head_byte_num <= {gmii_rxd[3:0],2'd0};
                    else if(cnt == 5'd6)begin
                        ip_fragment[15:8] <= gmii_rxd;
                        if(gmii_rxd[5] == 0)  // MF=0 marks the end of the legacy input stream.
                            sharding_end <= 1'b1;
                    end
                    else if(cnt == 5'd7)
                        ip_fragment[7:0] <= gmii_rxd;
                    else if(cnt == 5'd9)
                        ip_protocol <= gmii_rxd;
                    else if((cnt >= 5'd16) && (cnt <= 5'd18))
                        des_ip <= {des_ip[23:0],gmii_rxd};
                    else if(cnt == 5'd19) begin
                        des_ip <= {des_ip[23:0],gmii_rxd};
                        // Require the local destination IPv4 address.
                        if((des_ip[23:0] == BOARD_IP[31:8])
                            && (gmii_rxd == BOARD_IP[7:0])) begin
                            if(cnt == ip_head_byte_num - 1'b1) begin
                                skip_en <=1'b1;
                                cnt <= 5'd0;
                            end
                        end
                        else begin
                        // Reject a frame addressed to a different IPv4 destination.
                            error_en <= 1'b1;
                            cnt <= 5'd0;
                        end
                    end
                    else if(cnt == ip_head_byte_num - 1'b1) begin
                        skip_en <=1'b1;
                        cnt <= 5'd0;
                    end
                end
            end
            st_udp_head : begin
                if(gmii_rx_dv) begin
                    cnt <= cnt + 5'd1;
                    if(cnt == 5'd2)
                        udp_dest_port[15:8] <= gmii_rxd;
                    else if(cnt == 5'd3)
                        udp_dest_port[7:0] <= gmii_rxd;
                    else if(cnt == 5'd4)
                        udp_byte_num[15:8] <= gmii_rxd;
                    else if(cnt == 5'd5)
                        udp_byte_num[7:0] <= gmii_rxd;
                    else if(cnt == 5'd7) begin
                        // Subtract the eight-byte UDP header to obtain the payload length.
                        data_byte_num <= udp_byte_num - 16'd8;
                        // Classify the packet before any payload word is emitted. Only ordinary
                        // traffic may clear rec_all_done; control traffic must not restart the scan.
                        rec_update <= (udp_dest_port == STT_UPDATE_PORT);
                        if (udp_byte_num <= 8 ||
                            (udp_dest_port == STT_UPDATE_PORT &&
                             (ip_protocol != 8'd17 || ip_fragment[13:0] != 0))) begin
                            error_en <= 1'b1;
                        end else begin
                            skip_en <= 1'b1;
                            rec_start <= 1'b1;
                            if (udp_dest_port != STT_UPDATE_PORT)
                                rec_all_done <= 1'b0;
                        end
                        cnt <= 5'd0;
                    end
                end
            end
            st_rx_data : begin
                // Pack incoming bytes into 32-bit words in network byte order.
                if(gmii_rx_dv) begin
                    data_cnt <= data_cnt + 16'd1;
                    rec_en_cnt <= rec_en_cnt + 2'd1;
                    if(data_cnt == data_byte_num - 16'd1) begin
                        skip_en <= 1'b1;                    // The declared UDP payload has been received.
                        data_cnt <= 16'd0;
                        rec_en_cnt <= 2'd0;
                        rec_en <= 1'b1;
                        rec_byte_num <= data_byte_num;
                        rec_done <= 1'b1;
                        if (!rec_update) begin
                            rec_one_done <= 1'b1;
                            if (sharding_end) rec_all_done <= 1'b1;
                        end
                    end
                    // The earliest byte occupies the most significant byte of rec_data.
                    // For a partial final word, use rec_byte_num to identify valid bytes.
                    if(rec_en_cnt == 2'd0)
                        rec_data[31:24] <= gmii_rxd;
                    else if(rec_en_cnt == 2'd1)
                        rec_data[23:16] <= gmii_rxd;
                    else if(rec_en_cnt == 2'd2)
                        rec_data[15:8] <= gmii_rxd;
                    else if(rec_en_cnt==2'd3) begin
                        rec_en <= 1'b1;
                        rec_data[7:0] <= gmii_rxd;
                    end
                end
            end
            st_rx_end : begin                               // Finish this receive transaction.
                skip_en <= 1'b1;
            end
            default : ;
        endcase
    end
end

endmodule
