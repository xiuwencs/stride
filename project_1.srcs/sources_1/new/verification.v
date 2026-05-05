module verification#(
    parameter STATE_WIDTH = 4,
    parameter UNIT_PER_LINE = 16,
    parameter INDEX_WIDTH = 15,
    parameter LITERAL_WIDTH = 7    // 字符位宽
)
(
    input wire clk,
    input wire rst_n,
    
    // signals from fifo
    input wire                    fifo_empty,
    
    // signals from pq
    input wire                                         v_pq_empty,   //判断pq是否为空
    input wire [INDEX_WIDTH + 24 - 1 : 0]              ptr_from_vpq,    //ptr_from_vpq      
    
    // signals from reme
    input wire [STATE_WIDTH - 1 : 0] state_from_stt,

    // signals from mm
    input wire  [2*UNIT_PER_LINE*LITERAL_WIDTH - 1:0] literals_from_mm,    //从mm中获取的两行数据 
    input wire  [2*UNIT_PER_LINE*STATE_WIDTH - 1:0]   states_from_mm,    
    input wire  [STATE_WIDTH - 1 : 0]                 before_ptr_state,     //指针前字符的状态
    input wire                                        data_vaild_from_mm,   //mm给予的数据有效信号

    // signals to pointer queue
    output reg              rd_v_pq,     //向pq读取数据信号
    
    // signals to reme
    output reg                                      enable_stt,
    output reg [STATE_WIDTH + LITERAL_WIDTH - 1 -1:0]  addr_to_stt,  

    // signals to mm
    output reg  [INDEX_WIDTH + 24 - 1:0]   ptr_to_mm,     //给mm的指针  
    output reg  [2*UNIT_PER_LINE*LITERAL_WIDTH - 1:0] literals_to_mm,   //给mm的状态
    output reg  [2*UNIT_PER_LINE*STATE_WIDTH - 1:0]    states_to_mm , 
    output reg                             rd_to_mm,     //从mm中读取数据使能信号(指针数据有效信号)
    output reg                             v_success,     //校验成功
    output reg                             v_continue,    //继续校验
    output reg                             v_first,       //为一时表示是第一次校验成功或校验失败
    
    //to tracker
    output reg  [INDEX_WIDTH - 1:0]       v_index_to_tracker,         //给tracker的index
    output reg               verification_end
);


parameter    RECEIVE         = 2'b00;
parameter    WORK            = 2'b01;
parameter    WAIT            = 2'b11;
parameter    END_OR_CONTINUE = 2'b10;

reg [2:0]   state_machine;    //状态机
reg [4:0]   deal_cnt;        //记录单次从mm获取数据后处理的次数，方便使用完单次数据后重新取用
reg         ptr_first_literal;  //记录当前处理的是否是第一个字符
reg         rd_to_mm_1;      //记录是否是第一次把rd_to_mm信号拉高
reg [7:0]   ptr_length;      //记录指针的长度
reg [15:0]  ptr_distance;    //记录指针的距离
reg  [2*UNIT_PER_LINE*LITERAL_WIDTH - 1 : 0]  literals_from_mm_ram;     //寄存从mm中获取的两行字符数据
reg  [2*UNIT_PER_LINE*STATE_WIDTH - 1:0]      states_from_mm_ram  ;        //寄存从mm中获取的两行状态数据
reg [4:0]   copy_address;        //处理的参考串数据在两行中的位置
reg [INDEX_WIDTH - 1 :0]  writeback_address;
reg         first_verification;     //记录当前校验的是否是第一次获取的数据
reg         first_verify_out;       //记录是否是第一次校验穿
reg         verification_end;       //标记着v完成校验
reg         read_data_again;      //判断是否校验穿，重新获取数据

reg [STATE_WIDTH - 1 : 0] current_state;   //当前处理字符的旧状态
reg [STATE_WIDTH - 1 : 0] pre_state;   //当前处理字符前一个字符的状态

always@(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        state_machine <= RECEIVE;
        rd_to_mm <= 1'b0;
        rd_v_pq <= 1'b0;
        enable_stt <= 1'b0;
        addr_to_stt <= 0;
        v_success <= 1'b0;
        v_continue <= 1'b0;
        deal_cnt <= 5'd0;
        ptr_first_literal <= 1'b1;
        ptr_to_mm <= 0;
        literals_to_mm <= 0;
        states_to_mm <= 0;
        rd_to_mm_1 <= 1'b0;
        ptr_length <= 8'd0;
        ptr_distance <= 0;
        copy_address <= 0;
        writeback_address <= 0;
        literals_from_mm_ram <= {(2*UNIT_PER_LINE*LITERAL_WIDTH - 1){1'b0}};
        states_from_mm_ram   <= {(2*UNIT_PER_LINE*STATE_WIDTH - 1){1'b0}};
        first_verification <= 1'b1; 
        first_verify_out <= 1'b1; 
        v_first <= 1'd1;      //初始化为一表示是第一次 
        verification_end <= 1'd0; 
        v_index_to_tracker <= 0;
        read_data_again <= 1;
    end
    else begin
        case(state_machine)
            RECEIVE:begin
                v_success <= 1'b0;	//校验成功
                v_first <= 1'b1;	//为一时表示是第一次校验成功或校验失败
                if(v_index_to_tracker != 32'd0 && fifo_empty && v_pq_empty)	//给tracker的index//判断pq是否为空
                    verification_end <= 1'd1;	//标记着v完成校验
                    
                if(!v_pq_empty) begin       //当pq不为空时，开始校验
                    // get a new pointer from pq
                    rd_v_pq <= 1'b1;			//向pq读取数据信号
                    ptr_first_literal <= 1'b1;	//记录当前处理的是否是第一个字符
                    first_verification <= 1'b1;	//记录当前校验的是否是第一次获取的数据                     
                    state_machine <= WORK;
                end 
                
                
            end

            WORK: begin
                rd_v_pq <= 1'b0;
                v_success <= 1'b0;
                //从mm中拿字符和状态
                if(ptr_first_literal)begin   //第一次从mm中获取数据//初始任务加载
                    v_first <= 1'b1;
                    deal_cnt <= 5'd0;	//记录单次从mm获取数据后处理的次数，方便使用完单次数据后重新取用 
                    ptr_to_mm <= ptr_from_vpq;	//给mm的指针
                    v_index_to_tracker <= ptr_from_vpq[INDEX_WIDTH + 24 - 1 : 24];     //记录下v的index
                    ptr_length <= ptr_from_vpq[23 : 16];
                    ptr_distance <= ptr_from_vpq[15 : 0];
                    if(!rd_to_mm_1)begin    //保证rd_to_mm只拉高一个时钟周期//记录是否是第一次把rd_to_mm信号拉高
                        rd_to_mm <= 1'b1;	//从mm中读取数据使能信号(指针数据有效信号)
                        rd_to_mm_1 <= 1'b1;	//记录是否是第一次把rd_to_mm信号拉高
                    end
                    else
                        rd_to_mm <= 1'b0;
                        
                    if(data_vaild_from_mm)begin
                        ptr_first_literal <= 1'b0;       //表示处理过了第一个字符
                        literals_from_mm_ram <= literals_from_mm;   //将从mm收到的数据暂存起来//寄存从mm中获取的两行字符数据
                        states_from_mm_ram <= states_from_mm;            //将从mm收到的数据暂存起来
                        addr_to_stt <= {before_ptr_state[STATE_WIDTH-2:0], literals_from_mm[deal_cnt*LITERAL_WIDTH +:LITERAL_WIDTH]};	//指针前字符的状态
                        enable_stt <= 1'b1;
                        v_index_to_tracker <= v_index_to_tracker + 1'd1; 
                        current_state <= states_from_mm[deal_cnt*STATE_WIDTH +:STATE_WIDTH];    //拿到当前字符对应的参考串字符的状态
                        state_machine <= WAIT;
                    end
                end
            
                else if(deal_cnt != ptr_length)begin   //数据还有时(对应的是第一次取数据时，即只有参考串时)//块内连续处理
                    addr_to_stt <= {pre_state[STATE_WIDTH-2:0], literals_from_mm_ram[deal_cnt*LITERAL_WIDTH +: LITERAL_WIDTH]};	//当前处理字符前一个字符的状态
                    enable_stt <= 1'b1;
                    v_index_to_tracker <= v_index_to_tracker + 1'd1;        //每处理一个字符就将全局位置加一
                    current_state <= states_from_mm_ram[deal_cnt*STATE_WIDTH +: STATE_WIDTH];
                    state_machine <= WAIT;
                end
                
                else if(read_data_again)begin  //数据用完后，再从mm中获取数据（包括了第一次校验穿和后续的情况//判断是否校验穿，重新获取数据
                    copy_address <= v_index_to_tracker[3:0];    //只取后四位，因为拼接的时候会将起始的半块放在前面//处理的参考串数据在两行中的位置
                    
                    if(!rd_to_mm_1)begin    //ptr_valid和v_continue只需拉高一个时钟周期
                        rd_to_mm <= 1'b1;
                        rd_to_mm_1 <= 1'b1;
                        literals_to_mm <= literals_from_mm_ram;    //把第一次校验的数据送回，正常写入
                        states_to_mm   <= states_from_mm_ram; 
                        ptr_to_mm[INDEX_WIDTH + 24 - 1 : 24] <= v_index_to_tracker;    //实时的全局位置
                        v_continue <= 1'b1;    //取来的数据用完，需再次从mm中读取//继续校验
                        first_verification <= 1'b0;        //第一次数据用完，校验穿了
                    end
                    else begin
                        rd_to_mm <= 1'b0;
                        v_continue <= 1'b0; 
                        v_first <= 1'b0;   //为1时表示是第一次校验成功或校验失败 
                    end 
                        
                    if(data_vaild_from_mm)begin
                        read_data_again <= 1'd0; 
                        literals_from_mm_ram <= literals_from_mm;   //将从mm收到的数据暂存起来
                        states_from_mm_ram <= states_from_mm;            //将从mm收到的数据暂存起来
                        addr_to_stt <= {pre_state[STATE_WIDTH-2:0], literals_from_mm[copy_address*LITERAL_WIDTH +: LITERAL_WIDTH]};
                        enable_stt <= 1'b1;
                        v_index_to_tracker <= v_index_to_tracker + 15'd1;
                        current_state <= states_from_mm[copy_address*STATE_WIDTH +: STATE_WIDTH];
                        state_machine <= WAIT;
                    end
                end                
                
                else begin   //数据还有时(校验穿后情况,包括第一次和后续)
                    addr_to_stt <= {pre_state[STATE_WIDTH-2:0], literals_from_mm_ram[copy_address*LITERAL_WIDTH +: LITERAL_WIDTH]};
                    enable_stt <= 1'b1;
                    v_index_to_tracker <= v_index_to_tracker + 15'd1;
                    current_state <= states_from_mm_ram[copy_address*STATE_WIDTH +: STATE_WIDTH];
                    if(v_index_to_tracker[4:0] == 5'd31)
                        read_data_again <= 1'd1;	//判断是否校验穿，重新获取数据
                        
                    state_machine <= WAIT;
                end
            end
            
            WAIT: begin
                // wait reme to return 
                enable_stt <= 1'b0;
                rd_to_mm <= 1'b0;
                rd_to_mm_1 <= 1'b0;    //信号归零以便下次使用
                state_machine <= END_OR_CONTINUE;
            end
            
            END_OR_CONTINUE: begin
                if(state_from_stt == current_state) begin        //找到了第一个相同的匹配状态，校验完成
                    v_success <= 1'b1;
                    read_data_again <= 1'd1; 
                    literals_to_mm <= literals_from_mm_ram; 
                    states_to_mm   <= states_from_mm_ram ; 
                    
                    if(!v_pq_empty) begin       //提前预取下一次的数据
                        // get a new pointer from pq
                        rd_v_pq <= 1'b1;
                        ptr_first_literal <= 1'b1;   
                        first_verification <= 1'b1;        
                        state_machine <= WORK;
                    end 
                    else
                        state_machine <= RECEIVE;
                end
                
                else if(deal_cnt != ptr_length)begin      //当前字符状态不匹配，继续向后找（第一次）
                    states_from_mm_ram[deal_cnt*STATE_WIDTH +: STATE_WIDTH] <= state_from_stt;
                    deal_cnt <= deal_cnt + 5'd1;
                    pre_state <= state_from_stt;
                    state_machine <= WORK;
                end
                
                else begin      //校验穿
                    states_from_mm_ram[copy_address*STATE_WIDTH +: STATE_WIDTH] <= state_from_stt;
                    copy_address <= copy_address + 5'd1;
                    pre_state <= state_from_stt;
                    state_machine <= WORK;
                end
            end
            
            default:state_machine <= RECEIVE;
        endcase

    end
end

endmodule
