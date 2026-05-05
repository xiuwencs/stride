 module main(
    input              sys_clk   , //系统时钟
    input              sys_rst_n , //系统复位信号，低电平有效
    //PL以太网RGMII接口
    input              eth_rxc   , //RGMII接收数据时钟
    input              eth_rx_ctl, //RGMII输入数据有效信号
    input       [3:0]  eth_rxd   , //RGMII输入数据
    output             eth_txc   , //RGMII发?数据时钿
    output             eth_tx_ctl, //RGMII输出数据有效信号
    output      [3:0]  eth_txd   , //RGMII输出数据
    output             eth_rst_n   //以太网芯片复位信号，低电平有敿
    );
    
parameter STATE_WIDTH = 11;
parameter INDEX_WIDTH = 32;
parameter LITERAL_WIDTH = 8;    // 字符位宽
parameter UNIT_PER_LINE = 16;
parameter BRAM_ADDR_DEPTH = 10;     //mm中的地址深度

wire    en_indata_fifo;
wire    data_in_fifo_empty;
wire    v_pq_full ;         
wire  [STATE_WIDTH-1:0]   state_from_stt ;
wire                      enable_to_stt;
wire  [INDEX_WIDTH + 24 - 1:0] ptr_to_v_pq;
wire                                        is_pointer_to_mm;
wire  [INDEX_WIDTH - 1:0]                                pointer_lastliteral_index_to_mm;
wire                                     en_v_pq;
wire  [LITERAL_WIDTH + STATE_WIDTH-1-1:0]  addr_to_stt;
wire                                     enable_from_verification ;
wire  [STATE_WIDTH + 6 : 0]               addr_from_verification   ;
wire   [STATE_WIDTH - 1 : 0]  state_to_verification        ;    
wire                         is_matching_state_to_verification;
wire  [INDEX_WIDTH + 24 - 1:0]  data_to_v;
wire    pq_empty;
wire  [31:0]   data_from_fifo;     
wire  [STATE_WIDTH-1:0]     state_to_mm;  
wire  [LITERAL_WIDTH-1:0]   literal_to_mm;
wire  [7:0]     length_to_mm;
wire  [INDEX_WIDTH + 24 - 1:0]     ptr_to_mm;          
wire          en_read;
wire          rd_to_mm;     
wire          v_success;          
wire          v_continue; 
wire          en_read_fido;
wire  [31:0]  outdata;
wire  [INDEX_WIDTH - 1:0]  v_index_to_tracker;                    
wire  [31:0]  collect_index_and_states;  
wire          en_write_to_fifo;          
wire          en_read_to_mm;             
wire  [2*UNIT_PER_LINE*LITERAL_WIDTH - 1:0] literals_from_mm;  
wire  [2*UNIT_PER_LINE*STATE_WIDTH - 1:0]    states_from_mm;  
wire           data_vaild_from_mm;   
wire  [2*UNIT_PER_LINE*STATE_WIDTH-1:0]    t_states_from_mm;   
wire          data_vaild_from_scan;
wire          start_en;              //udp_tx发送使能
wire  [STATE_WIDTH - 1 : 0]      pointer_lastliteral_state_from_mm;       //给scan的指针最后一个状态
wire  [2*UNIT_PER_LINE*LITERAL_WIDTH-1:0]      literals_to_mm;
wire  [2*UNIT_PER_LINE*STATE_WIDTH-1:0]         states_to_mm;
wire          data_vaild_to_tracker;
wire  [INDEX_WIDTH - 1:0]  addr_to_mm;
wire          mm_end;
wire          verification_end;
wire          rec_one_done;
wire          laststate_vaild;
wire  [STATE_WIDTH - 1 : 0]      before_ptr_state;

//parameter define
//开发板MAC地址
parameter  BOARD_MAC = 48'h12_34_56_78_9a_bc;
//开发板IP地址
parameter  BOARD_IP  = {8'd192,8'd168,8'd0,8'd234};
//目的MAC地址
parameter  DES_MAC   = 48'hff_ff_ff_ff_ff_ff;
//目的IP地址
parameter  DES_IP    = {8'd192,8'd168,8'd0,8'd145};

//wire define
wire          clk_phase   ; //用于IO延时的时钟

wire          gmii_rx_clk; //GMII接收时钟
wire          gmii_rx_dv ; //GMII接收数据有效信号
wire  [7:0]   gmii_rxd   ; //GMII接收数据
wire          gmii_tx_clk; //GMII发送时钟?
wire          gmii_tx_en ; //GMII发送数据使能信号
wire  [7:0]   gmii_txd   ; //GMII发送数据?

wire          udp_gmii_tx_en; //UDP GMII输出数据有效信号
wire  [7:0]   udp_gmii_txd  ; //UDP GMII输出数据
wire          rec_all_done  ; //UDP单包数据接收完成信号
wire          rec_en        ; //UDP接收的数据使能信号
wire  [31:0]  rec_data      ; //UDP接收的数据
wire  [15:0]  rec_byte_num  ; //UDP接收的有效字节数 单位:byte
wire  [15:0]  tx_byte_num   ; //UDP发送的有效字节数 单位:byte
wire          udp_tx_done   ; //UDP发送完成信号
wire  [31:0]  tx_data_fifo;
wire  [INDEX_WIDTH - 1:0]  l_index ;
wire          lastliteral_index_to_mm_vaild;
wire          last_literal_to_mm;
wire  [15:0]  udp_tx_num;
wire  [31:0]  crc_data;
wire  [31:0]  crc_next;
wire          crc_en;
wire          crc_clr;
wire  [7:0]   crc_d8;  
       

assign  crc_d8 = gmii_txd;



clk_wiz_0 u_clk_phase
(
    .clk_in1   (eth_rxc     ),  //以太网接收时钟
    .clk_out1  (clk_phase   ),  //经过相位偏移后的时钟
    .reset     (~sys_rst_n  ),  //pll复位
    .locked    (      )   //pll时钟稳定标识
);


//GMII接口与RGMII接口 互转
gmii_to_rgmii u_gmii_to_rgmii(
    .gmii_rx_clk   (gmii_rx_clk ),  //gmii接收
    .gmii_rx_dv    (gmii_rx_dv  ),
    .gmii_rxd      (gmii_rxd    ),
    .gmii_tx_clk   (gmii_tx_clk ),  //gmii发送
    .gmii_tx_en    (gmii_tx_en  ),
    .gmii_txd      (gmii_txd    ),

    .rgmii_rxc     (clk_phase   ),  //rgmii接收
    .rgmii_rx_ctl  (eth_rx_ctl  ),
    .rgmii_rxd     (eth_rxd     ),
    .rgmii_txc     (eth_txc     ),  //rgmii发送
    .rgmii_tx_ctl  (eth_tx_ctl  ),
    .rgmii_txd     (eth_txd     )
    );


//以太网接收模块
udp_rx
   #(
    .BOARD_MAC       (BOARD_MAC),         //参数例化
    .BOARD_IP        (BOARD_IP )
    )
   u_udp_rx(
    .clk             (gmii_rx_clk ),
    .rst_n           (sys_rst_n       ),
    .gmii_rx_dv      (gmii_rx_dv  ),
    .gmii_rxd        (gmii_rxd    ),
    .rec_one_done    (rec_one_done),
    .rec_all_done    (rec_all_done),
    .rec_en          (rec_en      ),
    .rec_data        (rec_data    ),
    .rec_byte_num    (rec_byte_num)
    );


    

data_in data_in_inst (
  .clk(gmii_rx_clk),      // input wire clk
  .srst(~sys_rst_n),    // input wire srst
  .din(rec_data),      // input wire [31 : 0] din
  .wr_en(rec_en),  // input wire wr_en
  .rd_en(en_indata_fifo),  // input wire rd_en
  .dout(data_from_fifo),    // output wire [31 : 0] dout
  .full(),    // output wire full
  .empty(data_in_fifo_empty)  // output wire empty
);


scan 
#(
    .STATE_WIDTH   (STATE_WIDTH),  // 状态位宽
    .INDEX_WIDTH   (INDEX_WIDTH),
    .LITERAL_WIDTH (LITERAL_WIDTH)   // 字符位宽
)
scan_inst (
    // 时钟和复位
    .clk  (gmii_rx_clk),
    .rst_n(sys_rst_n),
    
    // 输入信号
    .rec_one_done       (rec_one_done),
    .rec_all_done       (rec_all_done),        
    .fifoin_empty       (data_in_fifo_empty),
    .data_in            (data_from_fifo),          //输入的数据
    .v_pq_full          (v_pq_full),        // 验证指针队列满
    .state_from_stt     (state_from_stt),   // 来自状态转换表的状态
    .pointer_lastliteral_state_from_mm   (pointer_lastliteral_state_from_mm),  //遇到pointer时，从mm中读取该pointer的最后一个字符状态
    .laststate_vaild    (laststate_vaild),
    
    
    // 输出信号
    
    .en_indata_fifo     (en_indata_fifo),   //给暂存接收数据的FIFO的读使能信号
    .enable_to_stt(enable_to_stt),   //给STT的工作使能信号
    .state_to_mm  (state_to_mm),
    .literal_to_mm(literal_to_mm),
    .ptr_to_v_pq  (ptr_to_v_pq), // 到验证指针队列
    .length_to_mm (length_to_mm),  // 到mm
    .last_literal       (last_literal_to_mm),
    .data_vaild_to_mm   (data_vaild_from_scan),
    .is_pointer_to_mm (is_pointer_to_mm),
    .pointer_lastliteral_index_to_mm(pointer_lastliteral_index_to_mm),  //遇到pointer时，将pointer参考串的最后一个字符的全局位置给mm，以查找该字符的状态
    .lastliteral_index_to_mm_vaild       (lastliteral_index_to_mm_vaild),
    .en_v_pq  (en_v_pq),
    .addr_to_stt(addr_to_stt), // 到状态转换表
    .l_index    (l_index)
);

     
    

reme 
#(
    .STATE_WIDTH(STATE_WIDTH),
    .LITERAL_WIDTH(LITERAL_WIDTH)
)
reme_inst (
    .sys_clk                    (gmii_rx_clk),
    
    .enable_from_scanning       (enable_to_stt),
    .addr_from_scanning         (addr_to_stt),

    .enable_from_verification   (enable_from_verification),
    .addr_from_verification     (addr_from_verification),

    .state_to_scanning          (state_from_stt),

    .state_to_verification            (state_to_verification)
);


mm #(
    .STATE_WIDTH     (STATE_WIDTH),  // 状态位宽
    .LITERAL_WIDTH   (LITERAL_WIDTH),  // 字符位宽
    .DATA_WIDTH      (UNIT_PER_LINE),     // 数据宽度默认16
    .INDEX_WIDTH     (INDEX_WIDTH),
    .BRAM_ADDR_DEPTH (BRAM_ADDR_DEPTH)
)
mm_inst(
    // 时钟和复位位
    .clk                (gmii_rx_clk),     // 系统时钟
    .rst_n              (sys_rst_n),   // 低电平复位信号
    
    // 输入接口 - 来自scan模块
    .length_from_scan            (length_to_mm),       // 指针长度
    .is_pointer_to_mm            (is_pointer_to_mm),       // 是否为指针信号
    .data_vaild_from_scan        (data_vaild_from_scan),
    .literal_from_scan           (literal_to_mm),      // 字符数据
    .state_from_scan             (state_to_mm),        // 状态数据
    .last_state_index            (pointer_lastliteral_index_to_mm),       // 指针最后一个字符索引
    .lastliteral_index_to_mm_vaild (lastliteral_index_to_mm_vaild),
    .last_literal                (last_literal_to_mm),

    // 输入接口 - 来自verification模块
    .ptr_from_v                  (ptr_to_mm),             // 指针信息(l_index + pointer)
    .v_ptr_valid                 (rd_to_mm),            // 指针有效信号
    .states_from_v               (states_to_mm),    // 来自verification的状态数据(输出)
    .literals_from_v             (literals_to_mm), // 来自verification的字符数据(输出)
    .v_success                   (v_success),              // 校验成功信号
    .v_continue                  (v_continue),             // 需要继续校验信号
    .v_first                     (v_first),                // 是否为第一次校验

    // 输入接口 - 来自tracker模块
    .tracker_addr                 (addr_to_mm),           // tracker的地址
    .tracker_addr_valid          (en_read_to_mm),     // tracker地址有效信号
    
    // 输出接口 - 到verification模块
    .v_literals_cache            (literals_from_mm), // 校验用的字符数据
    .v_states_cache              (states_from_mm),    // 校验用的状态数据
    .before_ptr_state_to_v       (before_ptr_state),
    .v_enable                    (data_vaild_from_mm),          // 校验数据有效信号

    // 输出接口 - 到tracker模块
    .states_to_tracker           (t_states_from_mm), // 到tracker的状态数据
    .data_vaild_to_tracker       (data_vaild_to_tracker),
    .mm_end                      (mm_end),

    // 输出接口 - 到scan模块
    .last_state                  (pointer_lastliteral_state_from_mm),          // 最后状态
    .laststate_vaild             (laststate_vaild)
);


pointer_queue 
#(
	.STATE_WIDTH     (STATE_WIDTH),
    .INDEX_WIDTH    (INDEX_WIDTH)
)
pointer_queue_inst (
	.sys_clk         (gmii_rx_clk),    
	.sys_rst_n       (~sys_rst_n), 
	.en_read         (en_read),
	.en_write        (en_v_pq),
	.data_from_scan  (ptr_to_v_pq),
    
	.data_to_v       (data_to_v),
	.full            (v_pq_full),
	.empty           (pq_empty)
);


verification#(
    .STATE_WIDTH    (STATE_WIDTH),
    .UNIT_PER_LINE (UNIT_PER_LINE),
    .INDEX_WIDTH   (INDEX_WIDTH),
    .LITERAL_WIDTH (LITERAL_WIDTH)    // 字符位宽
)
verification_inst(
    .clk                (gmii_rx_clk),
    .rst_n              (sys_rst_n),
    
    .fifo_empty         (data_in_fifo_empty),

    .v_pq_empty         (pq_empty),   //判断pq是否为空
    .ptr_from_vpq        (data_to_v),    //ptr_from_vpq      

    .state_from_stt     (state_to_verification),

    .literals_from_mm   (literals_from_mm),
    .states_from_mm     (states_from_mm),
    .before_ptr_state   (before_ptr_state),
    .data_vaild_from_mm (data_vaild_from_mm),

    .rd_v_pq            (en_read),

    .enable_stt         (enable_from_verification),
    .addr_to_stt        (addr_from_verification),  
    
    .ptr_to_mm          (ptr_to_mm),     //给mm的指针  
    .states_to_mm       (states_to_mm),   //给mm的状态
    .rd_to_mm           (rd_to_mm),     //从mm中读取数据使能信号
    .literals_to_mm     (literals_to_mm),
    .v_success          (v_success),     //校验成功
    .v_continue         (v_continue),    //继续校验
    .v_first            (v_first),
    
    .v_index_to_tracker (v_index_to_tracker),
    .verification_end   (verification_end)
);


    
tracker#(
    .STATE_WIDTH   (STATE_WIDTH),
    .UNIT_PER_LINE (UNIT_PER_LINE),
    .INDEX_WIDTH   (INDEX_WIDTH),
    .LITERAL_WIDTH (LITERAL_WIDTH)   // 字符位宽
)
tracker_inst(
    .clk                       (gmii_rx_clk),
    .rst_n                     (sys_rst_n),
    .v_index                   (v_index_to_tracker),      //从v中获取的全局位置
    .v_success                 (v_success),
    .v_continue                (v_continue),
    .t_states_from_mm          (t_states_from_mm),        //从mm中拿的两行state数据
    .t_data_vaild_from_mm      (data_vaild_to_tracker),    //从mm中获取的数据有效信号
    .mm_end                    (mm_end),
    .verification_end          (verification_end),   
    .datain_empty              (data_in_fifo_empty),
    .l_index                   (l_index),
    .t_pq_empty                (pq_empty),

    .collect_index_and_states  (collect_index_and_states),   //给数据收集fifo的数据，包括了全局位置和状态
    .en_write_to_fifo          (en_write_to_fifo),           //给fifo的数据写信号
    .en_read_to_mm             (en_read_to_mm),         //给mm的读数据请求信号
    .addr_to_mm                (addr_to_mm),
    
    .udp_tx_num                (udp_tx_num),
    .start_en                  (start_en)
    );



data_out data_out_inst (
  .clk(gmii_rx_clk),      // input wire clk
  .srst(~sys_rst_n ),    // input wire srst
  .din(collect_index_and_states),      // input wire [31 : 0] din
  .wr_en(en_write_to_fifo),  // input wire wr_en
  .rd_en(en_read_fido),  // input wire rd_en
  .dout(outdata),    // output wire [31 : 0] dout
  .full(),    // output wire full
  .empty()  // output wire empty
);


//以太网发送模块
udp_tx
   #(
    .BOARD_MAC       (BOARD_MAC ),         //参数例化
    .BOARD_IP        (BOARD_IP  ),
    .DES_MAC         (DES_MAC   ),
    .DES_IP          (DES_IP    )
    )
   u_udp_tx(
    .clk             (gmii_tx_clk),
    .rst_n           (sys_rst_n  ),
    .tx_start_en     (start_en   ),
    .tx_data         (outdata    ),
    .tx_byte_num     (udp_tx_num),
    .crc_data        (crc_data   ),
    .crc_next        (crc_next[31:24]),
    .tx_done         (udp_tx_done    ),
    .tx_req          (en_read_fido   ),
    .gmii_tx_en      (gmii_tx_en ),
    .gmii_txd        (gmii_txd   ),
    .crc_en          (crc_en     ),
    .crc_clr         (crc_clr    )
    );

//以太网发送CRC校验模块
crc32_d8   u_crc32_d8(
    .clk             (gmii_tx_clk),
    .rst_n           (sys_rst_n  ),
    .data            (crc_d8     ),
    .crc_en          (crc_en     ),
    .crc_clr         (crc_clr    ),
    .crc_data        (crc_data   ),
    .crc_next        (crc_next   )
    );
    

endmodule

