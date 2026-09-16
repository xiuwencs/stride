`timescale 1ns/1ps
// Behavioral models for the configured one-cycle BRAM and standard FIFO IPs.
// Used only by Icarus tests, never added to the Vivado synthesis fileset.
module STT(input clka, ena, wea, input [17:0] addra,
 input [10:0] dina, output reg [10:0] douta,
 input clkb, enb, web, input [17:0] addrb,
 input [10:0] dinb, output reg [10:0] doutb);
 reg [10:0] mem[0:262143];
 integer i;
 initial begin
   douta=0; doutb=0;
   for(i=0;i<262144;i=i+1) mem[i]=(i+1)%1024;
 end
 always @(posedge clka) if(ena) begin
   if(wea) mem[addra]<=dina; else douta<=mem[addra];
 end
 always @(posedge clkb) if(enb) begin
   if(web) mem[addrb]<=dinb; else doutb<=mem[addrb];
 end
endmodule
module test_ram #(parameter W=176)(
 input clka,ena,wea,input [9:0] addra,input [W-1:0] dina,output reg [W-1:0] douta,
 input clkb,enb,web,input [9:0] addrb,input [W-1:0] dinb,output reg [W-1:0] doutb);
 reg [W-1:0] mem[0:1023];
 integer i;
 initial begin douta=0; doutb=0; for(i=0;i<1024;i=i+1) mem[i]=0; end
 always @(posedge clka) if(ena) begin
   if(wea) begin mem[addra]<=dina; douta<=dina; end else douta<=mem[addra];
 end
 always @(posedge clkb) if(enb) begin
   if(web) begin mem[addrb]<=dinb; doutb<=dinb; end else doutb<=mem[addrb];
 end
endmodule
`define RAM_MODULE(NAME,WIDTH) \
module NAME(input clka,ena,wea,input [9:0] addra,input [WIDTH-1:0] dina,output [WIDTH-1:0] douta, \
 input clkb,enb,web,input [9:0] addrb,input [WIDTH-1:0] dinb,output [WIDTH-1:0] doutb); \
 test_ram #(WIDTH) model(.*); endmodule
`RAM_MODULE(literals_bram,128)
`RAM_MODULE(states_bram,176)
`RAM_MODULE(cp_state_bram,176)
module test_fifo #(parameter W=32, D=16384)(
 input clk,srst,input [W-1:0] din,input wr_en,rd_en,
 output reg [W-1:0] dout,output full,empty);
 reg [W-1:0] mem[0:D-1]; integer wp=0,rp=0,count=0;
 assign full=count==D; assign empty=count==0;
 always @(posedge clk) begin
   if(srst) begin wp<=0;rp<=0;count<=0;dout<=0; end
   else begin
     if(wr_en && !full) begin mem[wp]<=din;wp<=(wp+1)%D;end
     if(rd_en && !empty) begin dout<=mem[rp];rp<=(rp+1)%D;end
     case({wr_en && !full,rd_en && !empty})
       2'b10:count<=count+1;
       2'b01:count<=count-1;
     endcase
   end
 end
endmodule
`define FIFO_MODULE(NAME,WIDTH,DEPTH) \
module NAME(input clk,srst,input [WIDTH-1:0] din,input wr_en,rd_en,output [WIDTH-1:0] dout,output full,empty); \
 test_fifo #(WIDTH,DEPTH) model(.*); endmodule
`FIFO_MODULE(data_in,32,16384)
`FIFO_MODULE(data_out,32,16384)
`FIFO_MODULE(pq_fifo,56,131072)
module clk_wiz_0(input clk_in1,reset,output clk_out1,locked);
 assign clk_out1=clk_in1;assign locked=!reset;
endmodule
module gmii_to_rgmii(output gmii_rx_clk,gmii_rx_dv,output [7:0] gmii_rxd,
 output gmii_tx_clk,input gmii_tx_en,input [7:0] gmii_txd,
 input rgmii_rxc,rgmii_rx_ctl,input [3:0] rgmii_rxd,
 output rgmii_txc,rgmii_tx_ctl,output [3:0] rgmii_txd);
 assign gmii_rx_clk=rgmii_rxc;assign gmii_tx_clk=rgmii_rxc;
 assign gmii_rx_dv=rgmii_rx_ctl;assign gmii_rxd={4'b0,rgmii_rxd};
 assign rgmii_txc=rgmii_rxc;assign rgmii_tx_ctl=gmii_tx_en;assign rgmii_txd=gmii_txd[3:0];
endmodule
