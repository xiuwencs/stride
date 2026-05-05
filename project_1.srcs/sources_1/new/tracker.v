module tracker#(
    parameter STATE_WIDTH = 11,
    parameter UNIT_PER_LINE = 16,
    parameter INDEX_WIDTH =15,
    parameter LITERAL_WIDTH = 7    // 字符位宽
)(
    input                                           clk,
    input                                           rst_n,
    //v
    input   [INDEX_WIDTH - 1:0]                     v_index,               //从v中获取的全局位置
    input                                           verification_end,              //v校验成功
    input                                           v_success,
    input                                           v_continue,
    
    //mm
    input   [2*UNIT_PER_LINE*STATE_WIDTH - 1:0]     t_states_from_mm,        //从mm中拿的两行state数据
    input                                           t_data_vaild_from_mm,    //从mm中获取的数据有效信号
    input                                           mm_end,
    //in_fifo
    input                                           datain_empty,           //看输入数据是否被scan全部扫描完
    //scan
    input   [INDEX_WIDTH - 1:0]                     l_index,
    //pq
    input                                           t_pq_empty,
    
    //output_fifo（扩充10K）
    output  reg       [31: 0]                       collect_index_and_states,   //给数据收集fifo的数据，包括了全局位置和状态
    output  reg                                     en_write_to_fifo,           //给fifo的数据写信号
    //mm
    output  reg                                     en_read_to_mm,              //给mm的读数据请求信号
    output  reg       [INDEX_WIDTH - 1:0]           addr_to_mm,                 //给mm的地址
    //udp_tx
    output  reg       [15:0]                        udp_tx_num,	//发送字节总数统计
    output  reg                                     start_en	//最终发送触发信号
    );
    
parameter   IDLE     = 2'b00;    
parameter   WORK     = 2'b01;  
    
reg  [1:0]   state_machine_tracker;        
reg  [INDEX_WIDTH - 1:0]  t_index;              //tracker中处理到的全局位置
reg  [2*UNIT_PER_LINE*STATE_WIDTH - 1:0]   check_num = {(2*UNIT_PER_LINE){11'b1000_0000_000}};    //与从mm中获得的数据相与以获得标志数据
reg  [2*UNIT_PER_LINE*STATE_WIDTH - 1:0]   sign_num;     //标志数据，
reg  [5:0]   deal_cnt;       //处理计数器，记录处理了多少次四bit数据
reg  [1:0]   deal_in_cnt;    //计数器，记录在四bit数据里共输出了多少次数据
reg          en_read_to_mm_1;  //辅助信号，保证en_read_to_mm只拉高一个时钟周期
reg          track_end;   //标志信号，为一代表最后一次收尾的数据收集结束
reg          start_en_1;

    
    
always@(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        state_machine_tracker <= IDLE;
        t_index <= {(INDEX_WIDTH){1'b0}};
        deal_cnt <= 6'd0;
        sign_num <= 0;
        deal_in_cnt <= 2'd0;
        en_read_to_mm <= 1'b0;
        en_read_to_mm_1 <= 1'b0; 
        track_end <= 1'b0;
        en_write_to_fifo <= 1'b0;
        udp_tx_num <= 16'd0;
        start_en <= 1'b0;
        start_en_1 <= 1'b0;
        addr_to_mm <= {(INDEX_WIDTH){1'b0}};
        collect_index_and_states <= 32'd0;
    end
    else begin
        case(state_machine_tracker)
            IDLE:begin
                en_write_to_fifo <= 1'b0;
                //当校验的位置不等于tracker位置时（对32取余），表示超过了两行，可以获取数据开始收集结果;第二种可能，指针队列为空，而scan模块的index大于t，则也可以获取数据(track_end避免在最后一次收集结束后，t与v的index相差超过32而错误的继续工作)
//                if(((v_index[INDEX_WIDTH - 1:5] > t_index[INDEX_WIDTH - 1:5]) || (l_index[INDEX_WIDTH - 1:5] > t_index[INDEX_WIDTH - 1:5] && t_pq_empty)) && !en_read_to_mm_1 && !track_end)begin     
                
                //当校验完成的位置不等于tracker位置时（对32取余），表示超过了两行，可以获取数据开始收集结果(track_end避免在最后一次收集结束后，t与v的index相差超过32而错误的继续工作)
                //v处理的位置超出tracker当前所在位置的32字节边界（进入下一块bram），tracker被允许读这一块
				if(((v_index[INDEX_WIDTH - 1:5] > t_index[INDEX_WIDTH - 1:5]) && (v_success || v_continue)) && !en_read_to_mm_1 && !track_end)begin	//v没有结束工作
                    en_read_to_mm <= 1'b1;	//给mm的读数据请求信号
                    addr_to_mm <= t_index;	//给mm的地址
                    en_read_to_mm_1 <= 1'b1;//辅助信号，保证en_read_to_mm只拉高一个时钟周期
                end
				//数据流结束后的收尾处理
                else if(datain_empty && t_pq_empty && !en_read_to_mm_1 && !track_end && (l_index != 0))begin     //scan，v都完全结束了工作，可以获取数据开始收集结果
                    en_read_to_mm 	<= 1'b1;
                    en_read_to_mm_1 <= 1'b1;
                    addr_to_mm      <= t_index;
					//addr_to_mm 	<= addr_to_mm + 15'd32;
                    if(t_index + 6'd32 >= l_index)begin	//tracker中处理到的全局位置
                        track_end <= 1'b1;
                    end
                end
                else begin
                    en_read_to_mm <= 1'b0;
                end
                // 当 MM 返回有效数据时，进入 WORK 状态开始写 FIFO
				if (t_data_vaild_from_mm) begin
                    state_machine_tracker <= WORK;
                    deal_cnt              <= 6'd0; 
                end
				
				/*
                if(t_data_vaild_from_mm)begin	//从mm中获取的数据有效信号
                    sign_num <= check_num & t_states_from_mm;     //用相与操作获取标志数据//与从mm中获得的数据相与以获得标志数据//从mm中拿的两行state数据
                    state_machine_tracker <= WORK;
                end
                else
                    state_machine_tracker <= state_machine_tracker;
                end 
				*/
				
				// 发送触发逻辑
                if(start_en_1)begin	//track_end
                    start_en <= 1'b1;
                    start_en_1 <= 1'b0;
                end
                else begin
                    start_en <= 1'b0;
                end
            end
			
			WORK:begin	// --- 改写后的全量输出逻辑 ---
				if(!track_end)begin
					en_write_to_fifo <= 1'b1;
					udp_tx_num       <= udp_tx_num + 16'd4;
						
					// 拼接数据：[31:11] 为 Index，[10:0] 为 State (假设 STATE_WIDTH=11)
					collect_index_and_states <= { (t_index + 32'd1), t_states_from_mm[deal_cnt*STATE_WIDTH +: STATE_WIDTH] };
					if (deal_cnt < 6'd31) 
					begin
						// 继续在 WORK 状态循环输出
						deal_cnt <= deal_cnt + 6'd1;
						t_index  <= t_index + 32'd1;
					end 
					else begin
						// 32 字节块处理完毕，归零并返回 IDLE
						deal_cnt              <= 6'd0;
						t_index               <= t_index + 32'd1;
						en_read_to_mm_1       <= 1'b0; // 释放读请求锁
						state_machine_tracker <= IDLE;
					end
				end
				else begin
					en_write_to_fifo <= 1'b1;
					udp_tx_num       <= udp_tx_num + 16'd4;
						
					// 拼接数据：[31:11] 为 Index，[10:0] 为 State (假设 STATE_WIDTH=11)
					collect_index_and_states <= { (t_index + 32'd1), t_states_from_mm[deal_cnt*STATE_WIDTH +: STATE_WIDTH] };
					if (t_index < l_index - 32'd1) 
					begin
						// 继续在 WORK 状态循环输出
						deal_cnt <= deal_cnt + 6'd1;
						t_index  <= t_index + 32'd1;
					end 
					else begin
						// 32 字节块处理完毕，归零并返回 IDLE
						deal_cnt              <= 6'd0;
						t_index               <= t_index + 32'd1;
						en_read_to_mm_1       <= 1'b0; // 释放读请求锁
						state_machine_tracker <= IDLE;
						start_en_1 <= 1'b1;
					end
				end
			end
	
			/*
            WORK:begin    //根据标志数据情况进入到不同的状态机
                if(sign_num == 0)begin   //没有一个是接受状态，收集结束
                    state_machine_tracker <= IDLE;
                    t_index <= t_index + 6'd32;		//tracker中处理到的全局位置
                    en_read_to_mm_1 <= 1'b0;     	//状态恢复，等待下一次使用
                end

                else begin     //逐四个校验,分为八轮，每轮处理 4 个 状态，轮次用deal_cnt计数
                
                    case(sign_num[deal_cnt*44 +: 44])	//处理计数器，记录处理了多少次四bit数据
                        44'b0000_0000_000_0000_0000_000_0000_0000_000_0000_0000_000:begin     //没有一位是接受状态 （0000）
                            if(deal_cnt != 3'd7)begin   //还未处理完32个数据
                                en_write_to_fifo <= 1'b0;
                                deal_cnt <= deal_cnt + 3'd1; 
                                t_index <= t_index + 32'd4;	//tracker中处理到的全局位置
                            end
                            
                            else begin       //处理完，跳转回IDLE状态
                                en_write_to_fifo <= 1'b0;
                                deal_cnt <= 3'd0;
                                state_machine_tracker <= IDLE;
                                en_read_to_mm_1 <= 1'b0;
                                t_index <= t_index + 32'd4;
                            end
                        end
                        
                        44'b0000_0000_000_0000_0000_000_0000_0000_000_1000_0000_000:begin     //第一位是接受状态（0001）（从右往左看）
                            if(deal_cnt != 3'd7)begin   //还未处理完32个数据
                                deal_cnt <= deal_cnt + 3'd1;
                                en_write_to_fifo <= 1'b1;	//给fifo的数据写信号
                                udp_tx_num <= udp_tx_num + 16'd4;
                                collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};	//给数据收集fifo的数据，包括了全局位置和状态
                                t_index <= t_index + 32'd4;
                            end    
                            
                            else begin       //处理完，跳转回IDLE状态
                                deal_cnt <= 3'd0;
                                en_write_to_fifo <= 1'b1;
                                udp_tx_num <= udp_tx_num + 16'd4;
                                collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                t_index <= t_index + 32'd4;
                                en_read_to_mm_1 <= 1'b0;
                                state_machine_tracker <= IDLE;
                            end
                        end
                        
                        44'b0000_0000_000_0000_0000_000_1000_0000_000_0000_0000_000:begin     //第二位是接受状态（0010）
                            if(deal_cnt != 3'd7)begin   //还未处理完32个数据
                                deal_cnt <= deal_cnt + 3'd1;
                                en_write_to_fifo <= 1'b1;
                                udp_tx_num <= udp_tx_num + 16'd4;
                                collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                t_index <= t_index + 32'd4;
                            end    
                            
                            else begin       //处理完，跳转回IDLE状态
                                deal_cnt <= 3'd0;
                                en_write_to_fifo <= 1'b1;
                                udp_tx_num <= udp_tx_num + 16'd4;
                                collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                t_index <= t_index + 32'd4;
                                en_read_to_mm_1 <= 1'b0;
                                state_machine_tracker <= IDLE;
                            end
                        end
                        
                        44'b0000_0000_000_0000_0000_000_1000_0000_000_1000_0000_000:begin     //前两位是接受状态（0011）
                            if(deal_cnt != 3'd7)begin   //还未处理完32个数据
                                if(deal_in_cnt == 2'd0)begin     //计数器为零表示这是输出的第一个数据（从右往左）
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= deal_cnt + 3'd1;     //两个都输出完才加一
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                end
                            end    
                            
                            else begin       //处理完，跳转回IDLE状态
                                if(deal_in_cnt == 2'd0)begin     //计数器为零表示这是输出的第一个数据（从右往左）
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= 3'd0;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                    en_read_to_mm_1 <= 1'b0;
                                    state_machine_tracker <= IDLE;
                                end
                            end
                        end
                        
                        44'b0000_0000_000_1000_0000_000_0000_0000_000_0000_0000_000:begin     //0100
                            if(deal_cnt != 3'd7)begin   //还未处理完32个数据
                                deal_cnt <= deal_cnt + 3'd1;
                                en_write_to_fifo <= 1'b1;
                                udp_tx_num <= udp_tx_num + 16'd4;
                                collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                t_index <= t_index + 32'd4;
                            end    
                            
                            else begin       //处理完，跳转回IDLE状态
                                deal_cnt <= 3'd0;
                                en_write_to_fifo <= 1'b1;
                                udp_tx_num <= udp_tx_num + 16'd4;
                                collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                t_index <= t_index + 32'd4;
                                en_read_to_mm_1 <= 1'b0;
                                state_machine_tracker <= IDLE;
                            end
                        end
                        
                        44'b0000_0000_000__1000_0000_000__0000_0000_000__1000_0000_000:begin     //0101
                            if(deal_cnt != 3'd7)begin   //还未处理完32个数据
                                if(deal_in_cnt == 2'd0)begin     //计数器为零表示这是输出的第一个数据（从右往左）
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= deal_cnt + 3'd1;     //两个都输出完才加一
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                end
                            end    
                            
                            else begin       //处理完，跳转回IDLE状态
                                if(deal_in_cnt == 2'd0)begin     //计数器为零表示这是输出的第一个数据（从右往左）
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= 3'd0;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                    en_read_to_mm_1 <= 1'b0;
                                    state_machine_tracker <= IDLE;
                                end
                            end
                        end
                        
                        44'b0000_0000_000__1000_0000_000__1000_0000_000__0000_0000_000:begin     //0110
                            if(deal_cnt != 3'd7)begin   //还未处理完32个数据
                                if(deal_in_cnt == 2'd0)begin     //计数器为零表示这是输出的第一个数据（从右往左）
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= deal_cnt + 3'd1;     //两个都输出完才加一
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                end
                            end    
                            
                            else begin       //处理完，跳转回IDLE状态
                                if(deal_in_cnt == 2'd0)begin     //计数器为零表示这是输出的第一个数据（从右往左）
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= 3'd0;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                    en_read_to_mm_1 <= 1'b0;
                                    state_machine_tracker <= IDLE;
                                end
                            end
                        end
                        
                        44'b0000_0000_000__1000_0000_000__1000_0000_000__1000_0000_000:begin     //0111
                            if(deal_cnt != 3'd7)begin   //还未处理完32个数据
                                if(deal_in_cnt == 2'd0)begin     //计数器为零表示这是输出的第一个数据（从右往左）
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else if(deal_in_cnt == 2'd1)begin     
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= deal_cnt + 3'd1;     //两个都输出完才加一
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                end
                            end    
                            
                            else begin       //处理完，跳转回IDLE状态
                                if(deal_in_cnt == 2'd0)begin     //计数器为零表示这是输出的第一个数据（从右往左）
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                    
                                end
                                
                                else if(deal_in_cnt == 2'd1)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= 3'd0;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                    en_read_to_mm_1 <= 1'b0;
                                    state_machine_tracker <= IDLE;
                                end
                            end
                        end
                        
                        44'b1000_0000_000__0000_0000_000__0000_0000_000__0000_0000_000:begin     //1000
                            if(deal_cnt != 3'd7)begin   //还未处理完32个数据
                                deal_cnt <= deal_cnt + 3'd1;
                                en_write_to_fifo <= 1'b1;
                                udp_tx_num <= udp_tx_num + 16'd4;
                                collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                t_index <= t_index + 32'd4;
                            end    
                            
                            else begin       //处理完，跳转回IDLE状态
                                deal_cnt <= 3'd0;
                                en_write_to_fifo <= 1'b1;
                                udp_tx_num <= udp_tx_num + 16'd4;
                                collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                t_index <= t_index + 32'd4;
                                en_read_to_mm_1 <= 1'b0;
                                state_machine_tracker <= IDLE;
                            end
                        end
                        
                        44'b1000_0000_000__0000_0000_000__0000_0000_000__1000_0000_000:begin     //1001
                            if(deal_cnt != 3'd7)begin   //还未处理完32个数据
                                if(deal_in_cnt == 2'd0)begin     //计数器为零表示这是输出的第一个数据（从右往左）
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt +2'd1;
                                end
                                
                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= deal_cnt + 3'd1;     //两个都输出完才加一
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                end
                            end    
                            
                            else begin       //处理完，跳转回IDLE状态
                                if(deal_in_cnt == 2'd0)begin     //计数器为零表示这是输出的第一个数据（从右往左）
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= 3'd0;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                    en_read_to_mm_1 <= 1'b0;
                                    state_machine_tracker <= IDLE;
                                end
                            end
                        end
                        
                        44'b1000_0000_000__0000_0000_000__1000_0000_000__0000_0000_000:begin     //1010
                            if(deal_cnt != 3'd7)begin   //还未处理完32个数据
                                if(deal_in_cnt == 2'd0)begin     //计数器为零表示这是输出的第一个数据（从右往左）
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= deal_cnt + 3'd1;     //两个都输出完才加一
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                end
                            end    
                            
                            else begin       //处理完，跳转回IDLE状态
                                if(deal_in_cnt == 2'd0)begin     //计数器为零表示这是输出的第一个数据（从右往左）
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= 3'd0;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                    en_read_to_mm_1 <= 1'b0;
                                    state_machine_tracker <= IDLE;
                                end
                            end
                        end
                        
                        44'b1000_0000_000__0000_0000_000__1000_0000_000__1000_0000_000:begin     //1011
                            if(deal_cnt != 3'd7)begin   //还未处理完32个数据
                                if(deal_in_cnt == 2'd0)begin     //计数器为零表示这是输出的第一个数据（从右往左）
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                    
                                end
                                
                                else if(deal_in_cnt == 2'd1)begin     
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= deal_cnt + 3'd1;     //两个都输出完才加一
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                end
                            end    
                            
                            else begin       //处理完，跳转回IDLE状态
                                if(deal_in_cnt == 2'd0)begin     //计数器为零表示这是输出的第一个数据（从右往左）
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else if(deal_in_cnt == 2'd1)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= 3'd0;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                    en_read_to_mm_1 <= 1'b0;
                                    state_machine_tracker <= IDLE;
                                end
                            end
                        end
                        
                        44'b1000_0000_000__1000_0000_000__0000_0000_000__0000_0000_000:begin     //1100
                            if(deal_cnt != 3'd7)begin   //还未处理完32个数据
                                if(deal_in_cnt == 2'd0)begin     //计数器为零表示这是输出的第一个数据（从右往左）
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= deal_cnt + 3'd1;     //两个都输出完才加一
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                end
                            end    
                            
                            else begin       //处理完，跳转回IDLE状态
                                if(deal_in_cnt == 2'd0)begin     //计数器为零表示这是输出的第一个数据（从右往左）
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= 3'd0;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                    en_read_to_mm_1 <= 1'b0;
                                    state_machine_tracker <= IDLE;
                                end
                            end
                        end
                        
                        44'b1000_0000_000__1000_0000_000__0000_0000_000__1000_0000_000:begin     //1101
                            if(deal_cnt != 3'd7)begin   //还未处理完32个数据
                                if(deal_in_cnt == 2'd0)begin     //计数器为零表示这是输出的第一个数据（从右往左）
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                    
                                end
                                
                                else if(deal_in_cnt == 2'd1)begin     
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= deal_cnt + 3'd1;     //两个都输出完才加一
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                end
                            end    
                            
                            else begin       //处理完，跳转回IDLE状态
                                if(deal_in_cnt == 2'd0)begin     //计数器为零表示这是输出的第一个数据（从右往左）
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                    
                                end
                                
                                else if(deal_in_cnt == 2'd1)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= 3'd0;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                    en_read_to_mm_1 <= 1'b0;
                                    state_machine_tracker <= IDLE;
                                end
                            end
                        end
                        
                        44'b1000_0000_000__1000_0000_000__1000_0000_000__0000_0000_000:begin     //1110
                            if(deal_cnt != 3'd7)begin   //还未处理完32个数据
                                if(deal_in_cnt == 2'd0)begin     //计数器为零表示这是输出的第一个数据（从右往左）
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else if(deal_in_cnt == 2'd1)begin     
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= deal_cnt + 3'd1;     //两个都输出完才加一
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                end
                            end    
                            
                            else begin       //处理完，跳转回IDLE状态
                                if(deal_in_cnt == 2'd0)begin     //计数器为零表示这是输出的第一个数据（从右往左）
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else if(deal_in_cnt == 2'd1)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= 3'd0;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                    en_read_to_mm_1 <= 1'b0;
                                    state_machine_tracker <= IDLE;
                                end
                            end
                        end
                        
                        44'b1000_0000_000__1000_0000_000__1000_0000_000__1000_0000_000:begin     //1111
                            if(deal_cnt != 3'd7)begin   //还未处理完32个数据
                                if(deal_in_cnt == 2'd0)begin     //计数器为零表示这是输出的第一个数据（从右往左）
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else if(deal_in_cnt == 2'd1)begin     
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else if(deal_in_cnt == 2'd2)begin     
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= deal_cnt + 3'd1;     //两个都输出完才加一
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                end
                            end    
                            
                            else begin       //处理完，跳转回IDLE状态
                                if(deal_in_cnt == 2'd0)begin     //计数器为零表示这是输出的第一个数据（从右往左）
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd1) , t_states_from_mm[(deal_cnt*4 + 1 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else if(deal_in_cnt == 2'd1)begin
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd2) , t_states_from_mm[(deal_cnt*4 + 2 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else if(deal_in_cnt == 2'd2)begin     
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd3) , t_states_from_mm[(deal_cnt*4 + 3 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    deal_in_cnt <= deal_in_cnt + 2'd1;
                                end
                                
                                else begin
                                    deal_in_cnt <= 2'd0;
                                    deal_cnt <= 3'd0;
                                    en_write_to_fifo <= 1'b1;
                                    udp_tx_num <= udp_tx_num + 16'd4;
                                    collect_index_and_states <= {(t_index + 32'd4) , t_states_from_mm[(deal_cnt*4 + 4 - 1)*STATE_WIDTH  +: STATE_WIDTH]};
                                    t_index <= t_index + 32'd4;
                                    en_read_to_mm_1 <= 1'b0;
                                    state_machine_tracker <= IDLE;
                                end
                            end
                        end
                        
                        default:;
                    endcase
                end
            
                if(track_end)begin      //最后一次匹配完成后即可发送数据回上端
                    start_en_1 <= 1'b1;
                end
            end
			*/
            
            default:state_machine_tracker <= IDLE;
        endcase
    end
end
    
endmodule

























