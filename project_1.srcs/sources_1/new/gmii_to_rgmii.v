// GMII/RGMII bridge connecting the receive and transmit DDR adapters.
// The transmit GMII clock is the same clock as the receive GMII clock.

`timescale  1ns/1ns
////////////////////////////////////////////////////////////////////////
// Author  : EmbedFire
// Platform: EmbedFire FPGA development boards.
// Company : http://www.embedfire.com
// Forum   : http://www.firebbs.cn
// Store   : https://fire-stm32.taobao.com
////////////////////////////////////////////////////////////////////////

module gmii_to_rgmii(
    // GMII interface.
    output             gmii_rx_clk , // GMII receive clock.
    output             gmii_rx_dv  , // GMII receive-data valid.
    output      [7:0]  gmii_rxd    , // Eight-bit GMII receive data.
    output             gmii_tx_clk , // GMII transmit clock.
    input              gmii_tx_en  , // GMII transmit-data valid.
    input       [7:0]  gmii_txd    , // Eight-bit GMII transmit data.
    // RGMII interface.
    input              rgmii_rxc   , // RGMII receive clock.
    input              rgmii_rx_ctl, // DDR receive control from the PHY.
    input       [3:0]  rgmii_rxd   , // DDR receive data from the PHY.
    output             rgmii_txc   , // Forwarded RGMII transmit clock.
    output             rgmii_tx_ctl, // DDR transmit control to the PHY.
    output      [3:0]  rgmii_txd     // DDR transmit data to the PHY.
    );

//*****************************************************
//**                    main code
//*****************************************************

assign gmii_tx_clk = gmii_rx_clk;

rgmii_rx u_rgmii_rx(
    .gmii_rx_clk   (gmii_rx_clk ),
    .rgmii_rxc     (rgmii_rxc   ),
    .rgmii_rx_ctl  (rgmii_rx_ctl),
    .rgmii_rxd     (rgmii_rxd   ),

    .gmii_rx_dv    (gmii_rx_dv  ),
    .gmii_rxd      (gmii_rxd    )
    );

rgmii_tx u_rgmii_tx(
    .gmii_tx_clk   (gmii_tx_clk ),
    .gmii_tx_en    (gmii_tx_en  ),
    .gmii_txd      (gmii_txd    ),

    .rgmii_txc     (rgmii_txc   ),
    .rgmii_tx_ctl  (rgmii_tx_ctl),
    .rgmii_txd     (rgmii_txd   )
    );

endmodule
