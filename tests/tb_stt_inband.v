`timescale 1ns/1ps
module tb_stt_inband;
 reg clk=0,rst_n=0,dv=0; reg [7:0] rxd=0;
 always #4 clk=~clk;
 wire start,done,abort_pkt,update_pkt,word_valid,one_done,all_done;
 wire [31:0] word_data; wire [15:0] bytes_len,byte_num;
 wire busy,we,updated,error; wire [17:0] addr;wire [10:0] data;
 udp_rx #(.BOARD_MAC(48'h123456789abc),.BOARD_IP(32'hc0a800ea)) rx(
 .clk(clk),.rst_n(rst_n),.gmii_rx_dv(dv),.gmii_rxd(rxd),
 .rec_start(start),.rec_done(done),.rec_abort(abort_pkt),.rec_update(update_pkt),
 .rec_payload_len(bytes_len),.rec_one_done(one_done),.rec_all_done(all_done),
 .rec_en(word_valid),.rec_data(word_data),.rec_byte_num(byte_num));
 stt_inband_update dut(.clk(clk),.rst_n(rst_n),.packet_start(start&&update_pkt),
 .packet_done(done&&update_pkt),.packet_abort(abort_pkt&&update_pkt),
 .payload_bytes(bytes_len),.word_valid(word_valid&&update_pkt),.word_data(word_data),
 .busy(busy),.write_en(we),.write_addr(addr),.write_data(data),.update_done(updated),.update_error(error));
 reg scan_en=1,verify_en=1;reg [17:0] scan_addr=18'h61,verify_addr=18'h3ffff;
 wire [10:0] scan_data,verify_data;
 reme #(.STATE_WIDTH(11),.LITERAL_WIDTH(8)) ram(.sys_clk(clk),.rst_n(rst_n),.pipeline_ce(!busy),
 .update_we(we),.update_addr(addr),.update_data(data),.enable_from_scanning(scan_en),
 .addr_from_scanning(scan_addr),.enable_from_verification(verify_en),.addr_from_verification(verify_addr),
 .state_to_scanning(scan_data),.state_to_verification(verify_data));
 integer writes=0,commits=0,errors=0,normal_words=0,i;
 reg [31:0] words[0:300];integer nwords;reg [31:0] sum;
 reg [10:0] saved_scan,saved_verify;
 reg was_busy=0;
 always @(posedge clk) if(rst_n) begin
   if(we) begin
     if(!busy) $fatal(1,"write while running");
     writes=writes+1;
   end
   if(updated) commits=commits+1;
   if(error) errors=errors+1;
   if(word_valid&&!update_pkt) normal_words=normal_words+1;
   if(busy&&!was_busy) begin saved_scan=scan_data;saved_verify=verify_data;end
   if(was_busy && (scan_data!==saved_scan || verify_data!==saved_verify))
     $fatal(1,"in-flight STT response changed before resume");
   was_busy=busy;
 end
 task byte_out(input [7:0] b);begin @(negedge clk);dv=1;rxd=b;end endtask
 task header(input [15:0] port,input integer payload_len,input [15:0] fragment);
 integer j;reg [15:0] total,udp_len;
 begin
   total=payload_len+28;udp_len=payload_len+8;
   for(j=0;j<7;j=j+1) byte_out(8'h55);byte_out(8'hd5);
   byte_out('h12);byte_out('h34);byte_out('h56);byte_out('h78);byte_out('h9a);byte_out('hbc);
   for(j=0;j<6;j=j+1) byte_out(0);byte_out(8'h08);byte_out(0);
   byte_out('h45);byte_out(0);byte_out(total[15:8]);byte_out(total[7:0]);
   byte_out(0);byte_out(0);byte_out(fragment[15:8]);byte_out(fragment[7:0]);
   byte_out(64);byte_out(17);byte_out(0);byte_out(0);
   byte_out(192);byte_out(168);byte_out(0);byte_out(145);
   byte_out(192);byte_out(168);byte_out(0);byte_out(234);
   byte_out('h12);byte_out('h34);byte_out(port[15:8]);byte_out(port[7:0]);
   byte_out(udp_len[15:8]);byte_out(udp_len[7:0]);byte_out(0);byte_out(0);
 end endtask
 task end_frame;begin @(negedge clk);dv=0;rxd=0;repeat(16) @(negedge clk);end endtask
 task send_words(input [15:0] port,input integer byte_count,input integer actual_bytes,input [15:0] fragment);
 integer j;begin
   header(port,byte_count,fragment);
   for(j=0;j<actual_bytes;j=j+1) byte_out(words[j/4] >> (24-8*(j%4)));
   end_frame;
 end endtask
 task checksum_packet;integer j;begin
   sum=0;for(j=0;j<nwords-1;j=j+1)sum=sum+words[j];words[nwords-1]=-sum;
 end endtask
 task make_packet(input integer count);integer j;begin
   nwords=3+2*count;words[0]=32'h53545455;words[1]=32'h01010000|count;
   for(j=0;j<count;j=j+1)begin words[2+2*j]=j;words[3+2*j]=j+100;end
   checksum_packet;
 end endtask
 task expect_no_write(input integer old_writes);begin
   repeat(150) @(negedge clk);
   if(writes!=old_writes || busy) $fatal(1,"invalid packet wrote or stalled");
 end endtask
 initial begin
   repeat(4) @(negedge clk);rst_n=1;
   // Ordinary payload beginning with magic is never misclassified.
   make_packet(2);send_words(16'd1234,28,28,0);
   if(normal_words!=7 || !all_done || writes!=0) $fatal(1,"ordinary traffic");
   // A two-entry patch, including highest address and accepting-state flag.
   words[2]='h61;words[3]='h401;words[4]='h3ffff;words[5]='h7ff;checksum_packet;
   send_words('h5354,28,28,0);repeat(8) @(negedge clk);
   if(writes!=2 || commits!=1 || scan_data!='h401 || verify_data!='h7ff || !all_done)
     $fatal(1,"patch readback/completion failed");
   // Every failure must leave both the table and pause signal untouched.
   make_packet(1);words[0]=0;checksum_packet;send_words('h5354,20,20,0);expect_no_write(2);
   make_packet(1);words[1]='h02010001;checksum_packet;send_words('h5354,20,20,0);expect_no_write(2);
   make_packet(1);words[2]='h40000;checksum_packet;send_words('h5354,20,20,0);expect_no_write(2);
   make_packet(1);words[3]='h800;checksum_packet;send_words('h5354,20,20,0);expect_no_write(2);
   make_packet(1);words[4]=words[4]+1;send_words('h5354,20,20,0);expect_no_write(2);
   make_packet(1);send_words('h5354,19,19,0);expect_no_write(2);
   make_packet(1);send_words('h5354,24,20,0);expect_no_write(2); // truncated
   make_packet(1);send_words('h5354,20,12,0);expect_no_write(2); // truncated before state
   make_packet(1);send_words('h5354,20,20,'h2000);expect_no_write(2); // MF
   make_packet(1);send_words('h5354,20,20,1);expect_no_write(2); // fragment offset
   make_packet(0);send_words('h5354,12,12,0);expect_no_write(2);
   make_packet(129);send_words('h5354,1044,1044,0);expect_no_write(2);
   make_packet(2);send_words('h5354,24,24,0);expect_no_write(2); // count/length mismatch
   make_packet(1);words[1]='h01020001;checksum_packet;send_words('h5354,20,20,0);expect_no_write(2);
   // Max-size commit, plus a second packet arriving while the table is busy.
   make_packet(128);send_words('h5354,1036,1036,0);
   make_packet(1);send_words('h5354,20,20,0);
   repeat(150) @(negedge clk);
   if(writes!=130 || commits!=2) $fatal(1,"max/busy handling %d %d",writes,commits);
   // Recover immediately after failures, and permit duplicate addresses (last wins).
   make_packet(2);words[2]=7;words[3]=21;words[4]=7;words[5]=22;checksum_packet;
   send_words('h5354,28,28,0);scan_addr=7;repeat(8) @(negedge clk);
   if(writes!=132 || commits!=3 || scan_data!=22 || errors<12) $fatal(1,"recovery");
   // Reset during receive must discard the partial update.
   header('h5354,20,0);byte_out('h53);byte_out('h54);
   @(negedge clk);rst_n=0;dv=0;repeat(4) @(negedge clk);rst_n=1;
   expect_no_write(132);
   $display("PASS packet parsing, atomic validation, boundaries, busy rejection, reset, dual-port readback");
   $finish;
 end
 initial begin #1000000;$fatal(1,"timeout");end
endmodule
