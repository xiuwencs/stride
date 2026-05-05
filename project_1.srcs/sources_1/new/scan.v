module scan #(
    parameter STATE_WIDTH   = 4,  // 状态位宽
    parameter INDEX_WIDTH = 15,
    parameter LITERAL_WIDTH = 7    // 字符位宽
)(
    // 时钟和复位
    input                       clk,
    input                       rst_n,
    
    // in_fifo
    input [31:0]                    data_in,          //输入的数据
    input                           fifoin_empty,     //fifo不为空，则scan开始工作
    //udp_rx
    input                           rec_all_done,           //文件的最后一个分片接收完
    input                           rec_one_done,
    
    //pq  last_valid
    input                           v_pq_full,        // 验证指针队列满
    //stt
    input [STATE_WIDTH-1:0]         state_from_stt,   // 来自状态转换表的状态
    //mm
    input [STATE_WIDTH-1:0]         pointer_lastliteral_state_from_mm,  //遇到pointer时，从mm中读取该pointer的最后一个字符状态
    input                           laststate_vaild,        //pointer前一个字符状态有效信号
    
    //out_fifo
    output reg                      en_indata_fifo,   	//给暂存接收数据的FIFO的读使能信号
    //stt
    output reg                      enable_to_stt,   	//给STT的工作使能信号
    output reg [LITERAL_WIDTH + STATE_WIDTH-1 -1:0] addr_to_stt, // 到状态转换表
    //mm
    output reg                       data_vaild_to_mm,    //数据有效信号
    output reg [STATE_WIDTH-1:0]     state_to_mm,
    output reg [LITERAL_WIDTH-1:0]   literal_to_mm,
    output reg [7:0]                 length_to_mm,      // 到mm
    output reg                       is_pointer_to_mm,
    output reg [INDEX_WIDTH - 1:0]   pointer_lastliteral_index_to_mm,  //遇到pointer时，将pointer最后一个字符的全局位置给mm
    output reg                       lastliteral_index_to_mm_vaild,   
    output reg                       last_literal,                     //处理完最后一个字符时拉高
    //pq
    output reg [INDEX_WIDTH + 24 - 1:0] ptr_to_v_pq,// 到验证指针队列
    output reg                       en_v_pq,		//给pq写使能信号
    //tracker
    output reg [INDEX_WIDTH - 1:0]   l_index
);

    // 状态定义
    parameter ZONE   = 4'd0;
    parameter IDLE   = 4'd1;   // 处理第一个字符
    parameter IDLE_1 = 4'd2;     
    parameter IDLE_2 = 4'd3;  
    parameter ONE    = 4'd4;   // 处理状态
    parameter TWO    = 4'd5;   // 气泡周期
	parameter END_ONE    = 4'd6;   // 处理结束
	parameter END_TWO    = 4'd7;   // 处理结束
	parameter END_THREE  = 4'd8;   // 处理结束

    // 内部寄存器
    reg [3:0] current_state;                     //状态机当前处于的状态
    reg [3:0] next_state;                        //状态机下一要跳转的状态
    reg [INDEX_WIDTH - 1:0]            l_index;      //字符的全局位置
    reg [INDEX_WIDTH - 1:0]            s_index;
    reg                   is_pointer_delay;     //记录上次处理的数据是否是指针
    reg [7:0]             length_delay;         //记录上次处理的指针的长度，以方便index的更新
    reg [6:0]             data_reg;             //记录上次的数据，保证传输正确
    reg                   fifoin_empty2;        //对fifo空信号打一拍
    reg                   laststate_vaild_reg;  //记录laststate_vaild的状态
                                        
    // 指针解包
    wire [15:0] distance;
    wire [7:0]  length;
    
    assign distance = data_in[15:0];
    assign length   = data_in[23:16];




    
    
always @(posedge clk or negedge rst_n) begin
    if(!rst_n)
        current_state <= ZONE;
    else
        current_state <= next_state;
end
     
   
	// 组合逻辑 - 状态转移
always @(*) begin        
    if(!rst_n)begin
        last_literal = 1'b0;	//处理完最后一个字符时拉高
        next_state = ZONE;
    end
    else begin
        case (current_state)    // 默认保持当前状态，当输入数据有效信号为高，即有数据待处理时，不断自动跳转至下一状态
            ZONE:begin
                if(rec_all_done && (l_index == 0)) begin	//文件的最后一个分片接收完并且第一次开始处理
                    next_state = IDLE;
                end
                else begin
                    next_state = ZONE;	// 处理第一个字符
                end
            end
            
            IDLE: begin					// 处理第一个字符
                next_state = IDLE_1;
            end
            
            IDLE_1: begin
                next_state = IDLE_2;	//观察到需要两个时钟周期才能从FIFO中读取数据，故设计这个状态，等待一个时钟周期
            end
            
            IDLE_2: begin
                next_state = TWO;
            end
            
            ONE: begin					// 处理状态	
				next_state = TWO;
            end
            
            TWO: begin	// 气泡周期
						//fifo不为空，则scan开始工作
						//fifo不为空，上次处理的数据不是是指针 
						//fifo不为空，上次处理的数据是指针，指针前一个字符状态有效信号
						//fifo不为空，上次处理的数据是指针，记录laststate_vaild的状态
                if((!fifoin_empty && !is_pointer_delay) || (!fifoin_empty && is_pointer_delay && laststate_vaild) || (!fifoin_empty && is_pointer_delay && laststate_vaild_reg))begin   //fifo不为空时，持续扫描，否则在TWO空转（若上次处理的是指针，还得状态数据有效）
                    next_state = ONE;
                end
                else if((fifoin_empty && !is_pointer_delay) || (fifoin_empty && is_pointer_delay && laststate_vaild) || (fifoin_empty && is_pointer_delay && laststate_vaild_reg))begin
					next_state = END_ONE;
				end
                else begin
                    next_state = TWO;
                end
            end
			
			END_ONE:begin
				next_state = END_TWO;
			end
			
			END_TWO:begin
				if((!is_pointer_delay) || (is_pointer_delay && laststate_vaild) || (is_pointer_delay && laststate_vaild_reg))
					next_state = END_THREE;
                else 
                    next_state = END_TWO;

			end
			
			END_THREE:begin
				next_state = ZONE;
				last_literal = 1'b1;
			end
            default:next_state = ZONE;
        endcase
    end
end
    
    
    // 时序逻辑
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        en_indata_fifo <= 1'b0;    
        enable_to_stt <= 1'b0; 
        data_vaild_to_mm <= 1'b0;
        state_to_mm      <= {STATE_WIDTH{1'b0}};
        literal_to_mm    <= {LITERAL_WIDTH{1'b0}};
        ptr_to_v_pq      <= 0;
        length_to_mm     <= {8{1'b0}};
        is_pointer_to_mm <= 1'b0;
        en_v_pq          <= 1'b0;
        addr_to_stt      <= {(STATE_WIDTH + LITERAL_WIDTH - 1-1){1'b0}};
        l_index          <= {(INDEX_WIDTH){1'b0}};
        s_index          <= {(INDEX_WIDTH){1'b0}};
        pointer_lastliteral_index_to_mm <= 0;
        is_pointer_delay <= 1'b0;
        length_delay     <= 8'b0;
        lastliteral_index_to_mm_vaild <= 1'b0;
        fifoin_empty2 <= 1'b0;
        data_reg <= 0;
        laststate_vaild_reg <= 1'b0;
    end
    else begin
        case(next_state)
            ZONE:begin    //初始状态，
                is_pointer_to_mm <= 1'b0;  //避免工作完成后错误的持续拉高
                en_v_pq     <= 1'b0;       //避免工作完成后错误的持续拉高
                en_indata_fifo <= 1'b0;    //避免工作完成后错误的持续拉高
                enable_to_stt <= 1'b0;     //避免工作完成后错误的持续拉高
                data_vaild_to_mm <= 1'b0;
                fifoin_empty2 <= 1'b0; 
            end
            
            IDLE: begin
                en_indata_fifo <= 1'b1;		//给暂存接收数据的FIFO的读使能信号
            end
            
            IDLE_1: begin
                en_indata_fifo <= 1'b0;    	//观察到需要两个时钟周期才能从FIFO中读取数据，故设计这个状态，等待一个时钟周期
            end
            
            IDLE_2:begin            //处理第一个字符
                addr_to_stt <= {{STATE_WIDTH{1'b0}}, data_in[24 + LITERAL_WIDTH - 1:24]};	//到状态转换表
                en_indata_fifo <= 1'b1;        	//提前拿到下一次数据//给暂存接收数据的FIFO的读使能信号
                enable_to_stt <= 1'b1;        	//获取到第一个的字符，拉高使能，让STT开始工作//给STT的工作使能信号
                data_reg <= data_in[24 + LITERAL_WIDTH - 1:24];	//记录上次的数据，保证传输正确
                l_index <= l_index + 1;			//字符的全局位置
            end
            
            ONE: begin        		//循环体，处理输入数据 
                laststate_vaild_reg <= 1'b0;	//记录laststate_vaild的状态
                if(length != 8'h0) begin 		//本次输入是指针
                    if(is_pointer_delay == 0) begin //上个输入是字符
					//====>lp
                        literal_to_mm <= data_reg;     //保证输出的字符数据与状态数据保持同步//记录上次的数据，保证传输正确
                        state_to_mm   <= state_from_stt;	// 来自状态转换表的状态
                        s_index <= s_index + 1;
                        if(!v_pq_full) begin     //若pq不满，则将指针写入pq
                            ptr_to_v_pq <= {l_index, length, distance};    
                            en_v_pq     <= 1'b1;	//给pq写使能信号    
                        end
                    end
                    else begin  //上个输入是指针
					//====>pp
                        s_index <= s_index + length_delay;	//记录上次处理的指针的长度，以方便index的更新
                        if(!v_pq_full) begin
                            ptr_to_v_pq <= {l_index, length, distance};     
                            en_v_pq     <= 1'b1; 
                        end
                    end
                    
                    // 指针处理
					data_vaild_to_mm <= 1'b1;		//数据有效信号
                    length_to_mm <= length;
                    is_pointer_to_mm <= 1'b1;       //告知mm，这次处理的是指针
                    is_pointer_delay <= 1'b1;
                    length_delay <= length;
                    l_index <= l_index + length;
                    pointer_lastliteral_index_to_mm <= l_index + length - distance - 15'd1;	//把指针最后一个字符对应参考串字符的位置给mm，以获取该字符的状态
                    lastliteral_index_to_mm_vaild <= 1'b1;
					if(!fifoin_empty)
						en_indata_fifo <= 1'b1;       //若还有数据，则提前拿到下一次数据
                end
                
                else begin //本次输入是字符
                    if(is_pointer_delay == 0) begin //上个输入也是字符
					//====>ll
                        addr_to_stt <= {state_from_stt[STATE_WIDTH-1-1 : 0], data_in[24 + LITERAL_WIDTH - 1:24]};
                        literal_to_mm <= data_reg;     //保证输出的字符数据与状态数据保持同步
                        state_to_mm   <= state_from_stt;
                        s_index <= s_index + 1;
                    end
                    else begin //上个输入是指针
					//====>pl
                        addr_to_stt <= {pointer_lastliteral_state_from_mm[STATE_WIDTH-1-1 : 0], data_in[24 + LITERAL_WIDTH - 1:24]};
                        s_index <= s_index + length_delay;
                    end
                    
					data_vaild_to_mm <= 1'b1;		//数据有效信号
                    data_reg <= data_in[24 + LITERAL_WIDTH - 1:24];
                    is_pointer_delay <= 1'b0;
                    l_index <= l_index + 1;
                    enable_to_stt <= 1'b1;     //获取到新的字符，拉高使能，让STT开始工作
					if(!fifoin_empty)
						en_indata_fifo <= 1'b1;       //若还有数据，则提前拿到下一次数据
                end
            end
            
            TWO: begin      //循环体，针对第一个数据之外其余数据的气泡周期
                en_indata_fifo <= 1'b0;    //拉低使能信号//给暂存接收数据的FIFO的读使能信号
                enable_to_stt <= 1'b0;     //气泡周期，STT使能拉低//给STT的工作使能信号
                is_pointer_to_mm <= 1'b0;  //使用后清零，避免持续拉高
                en_v_pq     <= 1'b0;       //使用后清零，避免持续拉高//给pq写使能信号
                lastliteral_index_to_mm_vaild <= 1'b0;  //使用后清零，避免持续拉高
                if(laststate_vaild)        //记录下laststate_vaild，避免因fifo为空错过信号
                    laststate_vaild_reg <= 1'b1;
                
                if(!is_pointer_to_mm)       //当前处理的是字符才拉低，否则持续拉高，让mm继续处理，确保字符与指针都是两个时钟周期
                    data_vaild_to_mm <= 1'b0;	//数据有效信号
                    
                if(rec_all_done && fifoin_empty)begin  //处理数据包的最后一个字符//文件的最后一个分片接收完,fifo为空 
                    fifoin_empty2 <= 1'b1;	//对fifo空信号打一拍
                end
            end
			
			END_ONE:begin
				laststate_vaild_reg <= 1'b0;	//记录laststate_vaild的状态
				if(laststate_vaild)        //记录下laststate_vaild，避免因fifo为空错过信号
                    laststate_vaild_reg <= 1'b1;
                if(length != 8'h0) begin 		//本次输入是指针
                    if(is_pointer_delay == 0) begin //上个输入是字符
					//====>lp
                        literal_to_mm <= data_reg;     //保证输出的字符数据与状态数据保持同步//记录上次的数据，保证传输正确
                        state_to_mm   <= state_from_stt;	// 来自状态转换表的状态
                        s_index <= s_index + 1;
                        if(!v_pq_full) begin     //若pq不满，则将指针写入pq
                            ptr_to_v_pq <= {l_index, length, distance};    
                            en_v_pq     <= 1'b1;	//给pq写使能信号    
                        end
                    end
                    else begin  //上个输入是指针
					//====>pp
                        s_index <= s_index + length_delay;	//记录上次处理的指针的长度，以方便index的更新
                        if(!v_pq_full) begin
                            ptr_to_v_pq <= {l_index, length, distance};     
                            en_v_pq     <= 1'b1; 
                        end
                    end
                    
                    // 指针处理
					data_vaild_to_mm <= 1'b1;		//数据有效信号
                    length_to_mm <= length;
                    is_pointer_to_mm <= 1'b1;       //告知mm，这次处理的是指针
                    is_pointer_delay <= 1'b1;
                    length_delay <= length;
                    l_index <= l_index + length;
                    pointer_lastliteral_index_to_mm <= l_index + length - distance - 15'd1;	//把指针最后一个字符对应参考串字符的位置给mm，以获取该字符的状态
                    lastliteral_index_to_mm_vaild <= 1'b1;
                end
                
                else begin //本次输入是字符
                    if(is_pointer_delay == 0) begin //上个输入也是字符
					//====>ll
                        addr_to_stt <= {state_from_stt[STATE_WIDTH-1-1 : 0], data_in[24 + LITERAL_WIDTH - 1:24]};
                        literal_to_mm <= data_reg;     //保证输出的字符数据与状态数据保持同步
                        state_to_mm   <= state_from_stt;
                        s_index <= s_index + 1;
                    end
                    else begin //上个输入是指针
					//====>pl
                        addr_to_stt <= {pointer_lastliteral_state_from_mm[STATE_WIDTH-1-1 : 0], data_in[24 + LITERAL_WIDTH - 1:24]};
                        s_index <= s_index + length_delay;
                    end
                    
					data_vaild_to_mm <= 1'b1;		//数据有效信号
                    data_reg <= data_in[24 + LITERAL_WIDTH - 1:24];
                    is_pointer_delay <= 1'b0;
                    l_index <= l_index + 1;
                    enable_to_stt <= 1'b1;     //获取到新的字符，拉高使能，让STT开始工作
                end
			end
            
			END_TWO:begin
				en_indata_fifo <= 1'b0;    //拉低使能信号//给暂存接收数据的FIFO的读使能信号
                enable_to_stt <= 1'b0;     //气泡周期，STT使能拉低//给STT的工作使能信号
                is_pointer_to_mm <= 1'b0;  //使用后清零，避免持续拉高
                en_v_pq     <= 1'b0;       //使用后清零，避免持续拉高//给pq写使能信号
                lastliteral_index_to_mm_vaild <= 1'b0;  //使用后清零，避免持续拉高
                if(laststate_vaild)        //记录下laststate_vaild，避免因fifo为空错过信号
                    laststate_vaild_reg <= 1'b1;
                
                if(!is_pointer_to_mm)       //当前处理的是字符才拉低，否则持续拉高，让mm继续处理，确保字符与指针都是两个时钟周期
                    data_vaild_to_mm <= 1'b0;	//数据有效信号
			end
			
			END_THREE:begin
				laststate_vaild_reg <= 1'b0;	//记录laststate_vaild的状态
                if(length != 8'h0) begin 		//最后一个数据是指针
                    if(!v_pq_full) begin
                        ptr_to_v_pq <= {l_index, length, distance};     
                        en_v_pq     <= 1'b1; 
                    end
                    
					data_vaild_to_mm <= 1'b1;		//数据有效信号
                    length_to_mm <= length;
                    is_pointer_to_mm <= 1'b1;       //告知mm，这次处理的是指针
                    is_pointer_delay <= 1'b1;
                    length_delay <= length;
                end
                
                else begin //最后一个数据是字符
					//====>ll
                    literal_to_mm <= data_reg;     //保证输出的字符数据与状态数据保持同步
                    state_to_mm   <= state_from_stt;
                    s_index <= s_index + 1;
					data_vaild_to_mm <= 1'b1;		//数据有效信号
                end
			end
            default:;
        endcase  
    end
end

endmodule