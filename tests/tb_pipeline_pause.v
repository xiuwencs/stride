`timescale 1ns/1ps
module tb_pipeline_pause;
 reg clk=0,rst_n=0,dv=0;reg [7:0] rxd=0;
 always #4 clk=~clk;
 main dut(.sys_clk(clk),.sys_rst_n(rst_n),.eth_rxc(clk),.eth_rx_ctl(dv),.eth_rxd(rxd[3:0]),
 .eth_txc(),.eth_tx_ctl(),.eth_txd(),.eth_rst_n());
 initial force dut.gmii_rxd=rxd;
 integer inject=0,offset=0,pointers=0,tokens=128,entries=2,j,pauses=0,results=0,writes=0;reg [31:0] sum;
 reg last_ce=1;
 `include "freeze_checks.vh"
 always @(posedge clk) if(rst_n) begin
   if(dut.stt_update_busy) begin
     pauses=pauses+1;
     if(dut.data_in_inst.rd_en || dut.pointer_queue_inst.en_read ||
        dut.pointer_queue_inst.en_write || dut.data_out_inst.wr_en)
       $fatal(1,"FIFO advanced during pause");
     if(dut.reme_inst.STT_inst.enb) $fatal(1,"verification lookup during update");
     if(dut.scan_inst.l_index==0) $fatal(1,"test did not interrupt active scanning");
   end
   if(dut.stt_update_we) writes=writes+1;
   if(dut.data_out_inst.wr_en) begin
     $display("RESULT %08x",dut.collect_index_and_states);
     results=results+1;
   end
 end
 task byte_out(input [7:0] b);begin @(negedge clk);dv=1;rxd=b;end endtask
 task word_out(input [31:0] w);begin byte_out(w[31:24]);byte_out(w[23:16]);byte_out(w[15:8]);byte_out(w[7:0]);end endtask
 task header(input [15:0] port,input integer payload_len);
 integer k;reg [15:0] total,udp_len;
 begin
   total=payload_len+28;udp_len=payload_len+8;
   for(k=0;k<7;k=k+1)byte_out('h55);byte_out('hd5);
   byte_out('h12);byte_out('h34);byte_out('h56);byte_out('h78);byte_out('h9a);byte_out('hbc);
   for(k=0;k<6;k=k+1)byte_out(0);byte_out(8);byte_out(0);
   byte_out('h45);byte_out(0);byte_out(total[15:8]);byte_out(total[7:0]);
   byte_out(0);byte_out(0);byte_out(0);byte_out(0);byte_out(64);byte_out(17);byte_out(0);byte_out(0);
   byte_out(192);byte_out(168);byte_out(0);byte_out(145);
   byte_out(192);byte_out(168);byte_out(0);byte_out(234);
   byte_out(0);byte_out(1);byte_out(port[15:8]);byte_out(port[7:0]);
   byte_out(udp_len[15:8]);byte_out(udp_len[7:0]);byte_out(0);byte_out(0);
 end endtask
 task end_frame;begin @(negedge clk);dv=0;rxd=0;repeat(12) @(negedge clk);end endtask
 initial begin
   if($value$plusargs("INJECT=%d",inject))begin end
   if($value$plusargs("OFFSET=%d",offset))begin end
   if($value$plusargs("POINTERS=%d",pointers))begin end
   if($value$plusargs("TOKENS=%d",tokens))begin end
   if($value$plusargs("ENTRIES=%d",entries))begin end
   repeat(5)@(negedge clk);rst_n=1;repeat(5)@(negedge clk);
   header(1234,4*tokens);
   for(j=0;j<tokens;j=j+1) begin
     if(pointers && j>=64 && j%8==0) word_out(32'h00030020);
     else word_out((32'h61+j%20)<<24);
   end
   end_frame;
   if(inject)begin
     repeat(offset)@(negedge clk);
     // Rewrite existing entries to the same values: pause must be invisible
     // in the ordered matching output compared with the unpaused run.
     header('h5354,12+8*entries);
     word_out('h53545455);word_out(32'h01010000|entries);
     sum=32'h53545455+(32'h01010000|entries);
     for(j=0;j<entries;j=j+1)begin
       word_out(j);word_out(j+1);sum=sum+j+(j+1);
     end
     word_out(-sum);end_frame;
   end
   wait(dut.tracker_inst.start_en_1);
   repeat(16)@(negedge clk);
   if(results==0 || (inject && (writes!=entries || pauses!=entries)))
     $fatal(1,"no results or wrong pause length %d %d %d",results,writes,pauses);
   if(dut.data_in_inst.model.wp!=tokens) $fatal(1,"update words leaked into data FIFO");
   if(dut.data_in_inst.model.count!=0 || dut.data_in_overflow || dut.stt_update_error)
     $fatal(1,"input loss or incomplete processing");
   $display("PASS pipeline results=%0d pause_cycles=%0d",results,pauses);
   $finish;
 end
 initial begin #1000000;$fatal(1,"pipeline timeout");end
endmodule
