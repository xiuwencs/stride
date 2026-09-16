// RGMII transmit adapter: serialize GMII bytes into two four-bit nibbles.
// ODDRs forward the transmit clock and drive the data/control pins.

`timescale  1ns/1ns
////////////////////////////////////////////////////////////////////////
// Author  : EmbedFire
// Platform: EmbedFire FPGA development boards.
// Company : http://www.embedfire.com
// Forum   : http://www.firebbs.cn
// Store   : https://fire-stm32.taobao.com
////////////////////////////////////////////////////////////////////////

module rgmii_tx(
    // GMII transmit interface.
    input              gmii_tx_clk , // GMII transmit clock.
    input              gmii_tx_en  , // GMII transmit-data valid.
    input       [7:0]  gmii_txd    , // Eight-bit GMII transmit data.

    // RGMII transmit interface.
    output             rgmii_txc   , // Forwarded RGMII transmit clock.
    output             rgmii_tx_ctl, // DDR transmit control to the PHY.
    output      [3:0]  rgmii_txd     // DDR transmit data to the PHY.
    );

//*****************************************************
//**                    main code
//*****************************************************

assign rgmii_txc = gmii_tx_clk;

ODDR2 #(
   .DDR_ALIGNMENT("C0"), // Sets output alignment to "NONE", "C0" or "C1"
   .INIT(1'b0),    // Sets initial state of the Q output to 1'b0 or 1'b1
   .SRTYPE("ASYNC") // Specifies "SYNC" or "ASYNC" set/reset
) ODDR_inst (
   .Q(rgmii_tx_ctl),   // 1-bit DDR output data
   .C0(gmii_tx_clk),   // 1-bit clock input
   .C1(~gmii_tx_clk),   // 1-bit clock input
   .CE(1'b1), // 1-bit clock enable input
   .D0(gmii_tx_en), // 1-bit data input (associated with C0)
   .D1(gmii_tx_en), // 1-bit data input (associated with C1)
   .R(1'b0),   // 1-bit reset input
   .S(1'b0)    // 1-bit set input
);

genvar i;
generate for (i=0; i<4; i=i+1)
    begin : txdata_bus
        // Serialize each GMII byte using a DDR output register.

    ODDR2 #(
       .DDR_ALIGNMENT("C0"), // Sets output alignment to "NONE", "C0" or "C1"
       .INIT(1'b0),    // Sets initial state of the Q output to 1'b0 or 1'b1
       .SRTYPE("ASYNC") // Specifies "SYNC" or "ASYNC" set/reset
    ) ODDR_inst (
       .Q(rgmii_txd[i]),   // 1-bit DDR output data
       .C0(gmii_tx_clk),   // 1-bit clock input
       .C1(~gmii_tx_clk),   // 1-bit clock input
       .CE(1'b1), // 1-bit clock enable input
       .D0(gmii_txd[i]), // 1-bit data input (associated with C0)
       .D1(gmii_txd[4+i]), // 1-bit data input (associated with C1)
       .R(1'b0),   // 1-bit reset input
       .S(1'b0)    // 1-bit set input
    );
    end
endgenerate

endmodule
