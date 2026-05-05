module mm #(
    parameter STATE_WIDTH   = 10,  // ״̬λ��
    parameter LITERAL_WIDTH = 7,   // �ַ�λ��
    parameter DATA_WIDTH = 16,      // ���ݿ��Ĭ��16
    parameter INDEX_WIDTH = 15,
    parameter BRAM_ADDR_DEPTH = 10
)(
    // ʱ�Ӻ͸�λλ
    input  wire                     clk,     // ϵͳʱ��
    input  wire                     rst_n,   // �͵�ƽ��λ�ź�
    
    // ����ӿ� - ����scanģ��
    input wire [7:0]                length_from_scan,       // ָ�볤��
    input wire                      is_pointer_to_mm,       // �Ƿ�Ϊָ���ź�
    input wire                      data_vaild_from_scan,   //������Ч�ź�
    input wire [LITERAL_WIDTH-1:0]  literal_from_scan,      // �ַ�����
    input wire [STATE_WIDTH-1:0]    state_from_scan,        // ״̬����
    input wire [INDEX_WIDTH - 1:0]  last_state_index,       // ���״̬����
    input wire                      lastliteral_index_to_mm_vaild,  //���״̬����������Ч�ź�
    input wire                      last_literal,          //�������һ���ַ�

    // ����ӿ� - ����verificationģ��
    input wire [INDEX_WIDTH  + 24 - 1:0]   ptr_from_v,             // ָ����Ϣ(l_index + pointer)
    input wire                      v_ptr_valid,            // ָ����Ч�ź�
    input wire [2*DATA_WIDTH*STATE_WIDTH-1:0] states_from_v,    // ����verification��״̬����(���)
    input wire [2*DATA_WIDTH*LITERAL_WIDTH-1:0] literals_from_v, // ����verification���ַ�����(���)
    input wire                      v_success,              // У��ɹ��ź�
    input wire                      v_continue,             // ��Ҫ����У���ź�
    input wire                      v_first,                // �Ƿ�Ϊ��һ��У��

    // ����ӿ� - ����trackerģ��
    input wire [INDEX_WIDTH - 1:0]  tracker_addr,           // tracker�ĵ�ַ
    input wire                      tracker_addr_valid,     // tracker��ַ��Ч�ź�
    
    // ����ӿ� - ��verificationģ��
    output reg [2*DATA_WIDTH*LITERAL_WIDTH-1:0] v_literals_cache,  // У���õ��ַ�����
    output reg [2*DATA_WIDTH*STATE_WIDTH-1:0]   v_states_cache,    // У���õ�״̬����
    output reg [STATE_WIDTH-1:0]                before_ptr_state_to_v,
    output reg                                  v_enable,          // У��������Ч�ź�

    // ����ӿ� - ��trackerģ��
    output reg [2*DATA_WIDTH*STATE_WIDTH-1:0]  states_to_tracker, // ��tracker��״̬����
    output reg                                 data_vaild_to_tracker,
    output reg                                 mm_end,       //���������ź�

    // ����ӿ� - ��scanģ��
    output reg [STATE_WIDTH-1:0]    last_state,             // ���״̬
    output reg                      laststate_vaild
);

    // =============================================
    // ״̬����
    // =============================================
    /* ����״̬��״̬���� */
    localparam 
        IDLE               = 4'd0,   // ��ʼ����״̬
        V_CALCUATE_ADDRESS = 4'd1,   // ����Դ��ַ
        WAIT_FULL_BRAM     = 4'd2,   // �ȴ�BRAM��ȫд��
        FULL_BRAM          = 4'd3,   // BRAM����ȫд��׼����ȡ
        WAIT               = 4'd4,   // �ȴ�״̬(����)
        RECIEVE_DATA       = 4'd5,   // ��RAM��������
        COPY_DATA          = 4'd6,   // �������ݵ�У��ģ��
        C_CALCUATE_ADDRESS = 4'd7,   // ����У��Ŀ���ַ
        C_WAIT_FULL_BRAM   = 4'd8,   // �ȴ�BRAM��ȫд��(����У��)
        C_FULL_BRAM        = 4'd9,   // BRAM����ȫд��׼����ȡ(����У��)
        C_WAIT             = 4'd10,  // �ȴ�״̬(����)(����У��)
        C_RECIEVE_DATA     = 4'd11;  // ��RAM��������(����У��)

    // =============================================
    // BRAM����ź�
    // =============================================
    /* BRAM��ȡ���� */
    wire [DATA_WIDTH*STATE_WIDTH-1:0]         states_from_bram0;  		// ��RAM0��ȡ��״̬����
    wire [DATA_WIDTH*STATE_WIDTH-1:0]         states_from_bram1;  		// ��RAM1��ȡ��״̬����
    wire [DATA_WIDTH*STATE_WIDTH-1:0]         cp_states_from_bram0; 	// ��RAM0��ȡ��״̬����
    wire [DATA_WIDTH*STATE_WIDTH-1:0]         cp_states_from_bram1; 	// ��RAM1��ȡ��״̬����
    wire [DATA_WIDTH*LITERAL_WIDTH-1:0]       literals_from_bram0; 		// ��RAM0��ȡ���ַ�����
    wire [DATA_WIDTH*LITERAL_WIDTH-1:0]       literals_from_bram1; 		// ��RAM1��ȡ���ַ�����

    wire [DATA_WIDTH*STATE_WIDTH-1:0]         s_states_from_bram0;  	// ��RAM0��ȡ��״̬����(douta)
    wire [DATA_WIDTH*STATE_WIDTH-1:0]         s_states_from_bram1;  	// ��RAM1��ȡ��״̬����(douta)
    wire [DATA_WIDTH*STATE_WIDTH-1:0]         s_cp_states_from_bram0;  	// ��RAM0��ȡ��״̬����(douta)
    wire [DATA_WIDTH*STATE_WIDTH-1:0]         s_cp_states_from_bram1;  	// ��RAM1��ȡ��״̬����(douta)
    wire [DATA_WIDTH*LITERAL_WIDTH-1:0]       s_literals_from_bram0; 	// ��RAM0��ȡ���ַ�����(douta)
    wire [DATA_WIDTH*LITERAL_WIDTH-1:0]       s_literals_from_bram1; 	// ��RAM1��ȡ���ַ�����(douta)

    /* BRAMд������ */
    // scanģ��д��BRAM������
    reg [DATA_WIDTH*LITERAL_WIDTH-1:0]     s_literals_to_bram0; 	// д��BRAM0���ַ�����(scan)
    reg [DATA_WIDTH*LITERAL_WIDTH-1:0]     s_literals_to_bram1; 	// д��BRAM1���ַ�����(scan)
    reg [DATA_WIDTH*STATE_WIDTH-1:0]       s_states_to_bram0;   	// д��BRAM0��״̬����(scan)
    reg [DATA_WIDTH*STATE_WIDTH-1:0]       s_states_to_bram1;   	// д��BRAM1��״̬����(scan)
    reg [DATA_WIDTH*STATE_WIDTH-1:0]       s_cp_states_to_bram0; 	// д��BRAM0Ŀ��״̬��״̬����(scan)
    reg [DATA_WIDTH*STATE_WIDTH-1:0]       s_cp_states_to_bram1; 	// д��BRAM1Ŀ��״̬��״̬����(scan)

    // verificationģ��д��BRAM������
    reg [DATA_WIDTH*LITERAL_WIDTH-1:0]     v_literals_to_bram0; 	// д��BRAM0���ַ�����(verification)
    reg [DATA_WIDTH*LITERAL_WIDTH-1:0]     v_literals_to_bram1; 	// д��BRAM1���ַ�����(verification)
    reg [DATA_WIDTH*STATE_WIDTH-1:0]       v_states_to_bram0;   	// д��BRAM0��״̬����(verification)
    reg [DATA_WIDTH*STATE_WIDTH-1:0]       v_states_to_bram1;   	// д��BRAM1��״̬����(verification)
    reg [DATA_WIDTH*STATE_WIDTH-1:0]       v_cp_states_to_bram0; 	// д��BRAM0Ŀ��״̬��״̬����(verification)
    reg [DATA_WIDTH*STATE_WIDTH-1:0]       v_cp_states_to_bram1; 	// д��BRAM1Ŀ��״̬��״̬����(verification)


    /* ������Ҫ���ȼ��ٲã����Կ����źſ���Ϊ���ݣ�һ��������BRAM�����źţ�����ģ������ź�ͨ���ٲ��߼�������� */
    reg                                    flag1;                // scanģ�����ݴ����߼��ͻ�ȡ���״̬�߼����ȼ�
    reg                                    flag2;                // ��������ģ�����ȼ�
    /* ������BRAM�����ź�*/
    // scanģ��BRAM�����ź�
    reg                                    s_state_bram0_we;     	// BRAM0״̬дʹ��(scan)
    reg                                    s_state_bram1_we;     	// BRAM1״̬дʹ��(scan)
    reg                                    s_state_enable_bram0; 	// BRAM0״̬ʹ��(scan)
    reg                                    s_state_enable_bram1; 	// BRAM1״̬ʹ��(scan)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s_state_bram0_addr;   	// BRAM0״̬��ַ(scan)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s_state_bram1_addr;   	// BRAM1״̬��ַ(scan)

    reg                                    s_cp_state_bram0_we;  	// BRAM0Ŀ��״̬дʹ��(scan)
    reg                                    s_cp_state_bram1_we;  	// BRAM1Ŀ��״̬дʹ��(scan)
    reg                                    s_cp_state_enable_bram0; // BRAM0Ŀ��״̬ʹ��(scan)
    reg                                    s_cp_state_enable_bram1; // BRAM1Ŀ��״̬ʹ��(scan)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s_cp_state_bram0_addr; 	// BRAM0Ŀ��״̬��ַ(scan)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s_cp_state_bram1_addr; 	// BRAM1Ŀ��״̬��ַ(scan)

    reg                                    s_literal_bram0_we;   	// BRAM0�ַ�дʹ��(scan)
    reg                                    s_literal_bram1_we;   	// BRAM1�ַ�дʹ��(scan)
    reg                                    s_literal_enable_bram0; 	// BRAM0�ַ�ʹ��(scan)
    reg                                    s_literal_enable_bram1; 	// BRAM1�ַ�ʹ��(scan)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s_literal_bram0_addr; 	// BRAM0�ַ���ַ(scan)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s_literal_bram1_addr; 	// BRAM1�ַ���ַ(scan)
    
    
    

    // verificationģ��BRAM�����ź�
    reg                                    v_state_bram0_we;     // BRAM0״̬дʹ��(verification)
    reg                                    v_state_bram1_we;     // BRAM1״̬дʹ��(verification)
    reg                                    v_state_enable_bram0; // BRAM0״̬ʹ��(verification)
    reg                                    v_state_enable_bram1; // BRAM1״̬ʹ��(verification)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v_state_bram0_addr;   // BRAM0״̬��ַ(verification)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v_state_bram1_addr;   // BRAM1״̬��ַ(verification)

    reg                                    v_cp_state_bram0_we;  // BRAM0Ŀ��״̬дʹ��(verification)
    reg                                    v_cp_state_bram1_we;  // BRAM1Ŀ��״̬дʹ��(verification)
    reg                                    v_cp_state_enable_bram0; // BRAM0Ŀ��״̬ʹ��(verification)
    reg                                    v_cp_state_enable_bram1; // BRAM1Ŀ��״̬ʹ��(verification)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v_cp_state_bram0_addr; // BRAM0Ŀ��״̬��ַ(verification)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v_cp_state_bram1_addr; // BRAM1Ŀ��״̬��ַ(verification)

    reg                                    v_literal_bram0_we;   // BRAM0�ַ�дʹ��(verification)
    reg                                    v_literal_bram1_we;   // BRAM1�ַ�дʹ��(verification)
    reg                                    v_literal_enable_bram0; // BRAM0�ַ�ʹ��(verification)
    reg                                    v_literal_enable_bram1; // BRAM1�ַ�ʹ��(verification)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v_literal_bram0_addr; // BRAM0�ַ���ַ(verification)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v_literal_bram1_addr; // BRAM1�ַ���ַ(verification);

    /* ģ��1 BRAM�����ź� */
    // scanģ��BRAM�����ź�
    reg                                    s1_state_bram0_we;     // BRAM0״̬дʹ��(scan)
    reg                                    s1_state_bram1_we;     // BRAM1״̬дʹ��(scan)
    reg                                    s1_state_enable_bram0; // BRAM0״̬ʹ��(scan)
    reg                                    s1_state_enable_bram1; // BRAM1״̬ʹ��(scan)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s1_state_bram0_addr;   // BRAM0״̬��ַ(scan)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s1_state_bram1_addr;   // BRAM1״̬��ַ(scan)

    reg                                    s1_cp_state_bram0_we;  // BRAM0Ŀ��״̬дʹ��(scan)
    reg                                    s1_cp_state_bram1_we;  // BRAM1Ŀ��״̬дʹ��(scan)
    reg                                    s1_cp_state_enable_bram0; // BRAM0Ŀ��״̬ʹ��(scan)
    reg                                    s1_cp_state_enable_bram1; // BRAM1Ŀ��״̬ʹ��(scan)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s1_cp_state_bram0_addr; // BRAM0Ŀ��״̬��ַ(scan)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s1_cp_state_bram1_addr; // BRAM1Ŀ��״̬��ַ(scan)

   
    // verificationģ��BRAM�����ź�
    reg                                    v1_state_bram0_we;     // BRAM0״̬дʹ��(verification)
    reg                                    v1_state_bram1_we;     // BRAM1״̬дʹ��(verification)
    reg                                    v1_state_enable_bram0; // BRAM0״̬ʹ��(verification)
    reg                                    v1_state_enable_bram1; // BRAM1״̬ʹ��(verification)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v1_state_bram0_addr;
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v1_state_bram1_addr;

   

    reg                                    v1_cp_state_bram0_we;  // BRAM0Ŀ��״̬дʹ��(verification)
    reg                                    v1_cp_state_bram1_we;  // BRAM1Ŀ��״̬дʹ��(verification)
    reg                                    v1_cp_state_enable_bram0; // BRAM0Ŀ��״̬ʹ��(verification)
    reg                                    v1_cp_state_enable_bram1; // BRAM1Ŀ��״̬ʹ��(verification)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v1_cp_state_bram0_addr;
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v1_cp_state_bram1_addr;

    reg                                    v1_literal_bram0_we;   // BRAM0�ַ�дʹ��(verification)
    reg                                    v1_literal_bram1_we;   // BRAM1�ַ�дʹ��(verification)
    reg                                    v1_literal_enable_bram0; // BRAM0�ַ�ʹ��(verification)
    reg                                    v1_literal_enable_bram1; // BRAM1�ַ�ʹ��(verification)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v1_literal_bram0_addr;
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v1_literal_bram1_addr;
  
    /* ģ��2 BRAM�����ź� */
    // scanģ��BRAM�����ź�
    reg                                    s2_state_bram0_we;     // BRAM0״̬дʹ��(scan)
    reg                                    s2_state_bram1_we;     // BRAM1״̬дʹ��(scan)
    reg                                    s2_state_enable_bram0; // BRAM0״̬ʹ��(scan)
    reg                                    s2_state_enable_bram1; // BRAM1״̬ʹ��(scan)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s2_state_bram0_addr;   // BRAM0״̬��ַ(scan)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s2_state_bram1_addr;   // BRAM1״̬��ַ(scan)

    reg                                    s2_cp_state_bram0_we;  // BRAM0Ŀ��״̬дʹ��(scan)
    reg                                    s2_cp_state_bram1_we;  // BRAM1Ŀ��״̬дʹ��(scan)
    reg                                    s2_cp_state_enable_bram0; // BRAM0Ŀ��״̬ʹ��(scan)
    reg                                    s2_cp_state_enable_bram1; // BRAM1Ŀ��״̬ʹ��(scan)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s2_cp_state_bram0_addr; // BRAM0Ŀ��״̬��ַ(scan)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          s2_cp_state_bram1_addr; // BRAM1Ŀ��״̬��ַ(scan)

   
    // verificationģ��BRAM�����ź�
    reg                                    v2_state_bram0_we;     // BRAM0״̬дʹ��(verification)
    reg                                    v2_state_bram1_we;     // BRAM1״̬дʹ��(verification)
    reg                                    v2_state_enable_bram0; // BRAM0״̬ʹ��(verification)
    reg                                    v2_state_enable_bram1; // BRAM1״̬ʹ��(verification)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v2_state_bram0_addr;
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v2_state_bram1_addr;
   

    reg                                    v2_cp_state_bram0_we;  // BRAM0Ŀ��״̬дʹ��(verification)
    reg                                    v2_cp_state_bram1_we;  // BRAM1Ŀ��״̬дʹ��(verification)
    reg                                    v2_cp_state_enable_bram0; // BRAM0Ŀ��״̬ʹ��(verification)
    reg                                    v2_cp_state_enable_bram1; // BRAM1Ŀ��״̬ʹ��(verification)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v2_cp_state_bram0_addr; 
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v2_cp_state_bram1_addr; 

    reg                                    v2_literal_bram0_we;   // BRAM0�ַ�дʹ��(verification)
    reg                                    v2_literal_bram1_we;   // BRAM1�ַ�дʹ��(verification)
    reg                                    v2_literal_enable_bram0; // BRAM0�ַ�ʹ��(verification)
    reg                                    v2_literal_enable_bram1; // BRAM1�ַ�ʹ��(verification)
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v2_literal_bram0_addr;
    reg [BRAM_ADDR_DEPTH - 1 : 0]          v2_literal_bram1_addr;

    
    // =============================================
    // ���ݻ���
    // =============================================
    /* ���ݻ����� */
    reg [2*DATA_WIDTH*LITERAL_WIDTH-1:0]     s_literals_cache;   	// scanģ���ַ����ݻ���
    reg [2*DATA_WIDTH*STATE_WIDTH-1:0]       s_states_cache;      	// scanģ��״̬���ݻ���
    reg [2*DATA_WIDTH*LITERAL_WIDTH-1:0]     literals_block;      	// ��RAM��ȡ���ַ����ݿ�(�������v_cache)
    reg [2*DATA_WIDTH*STATE_WIDTH-1:0]       states_block;        	// ��RAM��ȡ��״̬���ݿ�(�������v_cache)
    reg [2*DATA_WIDTH*LITERAL_WIDTH-1:0]     tmp_literals_block;  	// �ַ����ݿ黺��(��У��ɹ����д)
    reg [2*DATA_WIDTH*STATE_WIDTH-1:0]       tmp_states_block;    	// ״̬���ݿ黺��(��У��ɹ����д)
    reg [2*DATA_WIDTH*LITERAL_WIDTH-1:0]     t_literals_block;  	// �ַ����ݿ黺��(��У��ɹ����д)
    reg [2*DATA_WIDTH*STATE_WIDTH-1:0]       t_states_block;    	// ״̬���ݿ黺��(��У��ɹ����д)

    // =============================================
    // ���Ʊ���
    // =============================================
    reg [STATE_WIDTH - 1 : 0] current_state, next_state;    // ״̬���ĵ�ǰ״̬����һ״̬
    reg [INDEX_WIDTH - 1:0] s_cache_literal_index;        	// scanģ���ַ����ݵ�����
    reg [INDEX_WIDTH - 1:0] s_cache_state_index;          	// scanģ��״̬���ݵ�����
    reg [14:0] copy_addr;                    // ��ǰ������Դ��ַ
    reg [14:0] write_back_addr;              // д�ص�ַ����Ϊbramѭ����Ե�ʣ�����ֻȡindex�ĺ�15λ
    reg [1:0] last_state_step;               // ��ȡ���״̬�ķֲ�����
    reg [1:0] tracker_step;                  // trackerģ��״̬�ķֲ�����
    reg       write_back_step;               // д�����ݵķֲ�����
    reg [7:0] write_back_len;                // д�����ݵĳ���
    reg [INDEX_WIDTH - 1:0] l_index;         // ����λ��
    reg [7:0]  ptr_length;      // ָ�볤��
    reg [15:0] ptr_distance;   	// ָ�����
    reg [31:0] lit_and_st_data_write_cnt;   //��¼д���˶��ٴ�DATA_WIDTH�����ݣ��������У��ǰ�����Ƿ�д����ж�
    reg [5:0]  write_lit_and_st_cnt;   		//��¼��ǰliteral��state��cache��д�˶��ٸ�����
    reg        write_lit_and_st_flag;   	//��¼cache��ǰʮ��λ�Ƿ���д��
   

    

    reg                    is_pointer_delay;
    reg                    write_back_end;             	//�Ƿ���д�����            
    reg                    bram_flag ;      			//�ڶ�ȡָ��ǰ���һ���ַ�״̬������ʹ��
    reg                    is_pointer_to_mm_reg;      	//��ָ���źŴ�һ�ģ���������д��bram֮ʱ
    reg                    mm_end;
    reg                    mm_end1;            			//���mm�������
    reg                    tracker_addr_valid_1;   		//�����ź�
    reg                    pointer_deal;      			//��scan�����ռ������У�������ǰ�Ǵ����ַ�����ָ��
    reg                    ban_continue_write;    		//���ڷ�ֹдcache=32�����ݺ�cache=16����д��
    reg                    lastliteral_index_to_mm_vaild_reg;
    reg  [INDEX_WIDTH - 1:0]  before_ptr_state_index;   //ָ��ǰһ���ַ���λ��

    reg   [15:0]    test;

    
    // =============================================
    // scanģ�����ݴ����߼�
    // =============================================
    /**
     * ��������scanģ������ݣ�
     * 1. ���ַ����ݺ�״̬���ݻ�������
     * 2. ���ʵ�ʱ��д��BRAM
     * 3. ����ָ�����
     */
     
     //��ǰΪ���ܳ��ֵ�ָ���β��Խ��ͷ��׼��
    // ��������
    wire [2*DATA_WIDTH*LITERAL_WIDTH-1:0] mask_literal_head;
    wire [2*DATA_WIDTH*STATE_WIDTH-1:0]  mask_state_head;
    wire [2*DATA_WIDTH*LITERAL_WIDTH-1:0] mask_literal_end;
    wire [2*DATA_WIDTH*STATE_WIDTH-1:0]  mask_state_end;
    
    // ʹ����λ����ͷ�������루��Ҫȷ�� clear_width ������������ȣ�
    assign mask_literal_head = (({2*DATA_WIDTH*LITERAL_WIDTH{1'b1}}) << (((s_cache_literal_index % (2*DATA_WIDTH) + length_from_scan) - 6'd32) * LITERAL_WIDTH));
    assign mask_state_head  = (({2*DATA_WIDTH*STATE_WIDTH{1'b1}})  << (((s_cache_literal_index % (2*DATA_WIDTH) + length_from_scan) - 6'd32) * STATE_WIDTH));

    // ��������β�������루��ӦλΪ0������Ϊ1��
    assign mask_literal_end = ~({(2*DATA_WIDTH*LITERAL_WIDTH){1'b1}} << ((s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH));
    assign mask_state_end = ~({(2*DATA_WIDTH*STATE_WIDTH){1'b1}} << ((s_cache_literal_index % (2*DATA_WIDTH)) * STATE_WIDTH));
    
     
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // ��λ���б���
            s_literals_cache <= 0;
            s_states_cache <= 0;
            s_cache_literal_index <= 0;
            s_cache_state_index <= 0;

            s_literals_to_bram0 <= 0;
            s_literals_to_bram1 <= 0;
            s_states_to_bram0 <= 0;
            s_states_to_bram1 <= 0;
            s_cp_states_to_bram0 <= 0;
            s_cp_states_to_bram1 <= 0;

            flag1 <= 0;

            s_literal_enable_bram0 <= 0;
            s_literal_enable_bram1 <= 0;
            s_literal_bram0_we <= 0;	// BRAM0�ַ�дʹ��(scan)
            s_literal_bram1_we <= 0;
            s_literal_bram0_addr <= 0;
            s_literal_bram1_addr <= 0;

            s1_state_enable_bram0 <= 0;	//ģ��1
            s1_state_enable_bram1 <= 0;
            s1_state_bram0_we <= 0;
            s1_state_bram1_we <= 0;
            s1_state_bram0_addr <= 0;
            s1_state_bram1_addr <= 0;
            

            s1_cp_state_enable_bram0 <= 0;
            s1_cp_state_enable_bram1 <= 0;
            s1_cp_state_bram0_we <= 0;
            s1_cp_state_bram1_we <= 0;
            s1_cp_state_bram0_addr <= 0; 
            s1_cp_state_bram1_addr <= 0; 
            write_lit_and_st_cnt <= 0;
            write_lit_and_st_flag <=0;
            
            is_pointer_delay <= 0;
            lit_and_st_data_write_cnt <= 0;
            is_pointer_to_mm_reg <= 0;
            ban_continue_write <= 0;
            mm_end <= 0;
            mm_end1 <= 0;
            pointer_deal <= 0;
        end
        
        else begin
            s_literal_enable_bram0 <= 0;    //�źŸ�λ
            s_literal_bram0_we <= 0;
            s1_state_enable_bram0 <= 0;
            s1_state_bram0_we <= 0;
			
            s_literal_enable_bram1 <= 0;
            s_literal_bram1_we <= 0;
            s1_state_enable_bram1 <= 0;
            s1_state_bram1_we <= 0;
            
            s1_cp_state_enable_bram0 <= 0;
            s1_cp_state_bram0_we <= 0;
            s1_cp_state_enable_bram1 <= 0;
            s1_cp_state_bram1_we <= 0;
            is_pointer_to_mm_reg <= 0;
            
            flag1 <= 0;
            
			//������д��cache��
            if(data_vaild_from_scan)begin       //����scanģ�飬������Ч�ź�
                if (!pointer_deal) begin		//��scan�����ռ������У���ǰ�����ַ�����ָ��?
                    if(is_pointer_to_mm)     	//��ǰ�������ݰ�����һ�ַ���״̬�뵱ǰָ�룬��д��һ�ַ�״̬//����scanģ�飬��Ϊָ���ź�
                        pointer_deal <= 1'b1;

                    if(is_pointer_delay)	//��¼�ϴδ���������Ƿ���ָ��
                        is_pointer_delay <= 1'b0;
                    else begin// д���ַ�����
                    s_cache_literal_index <= s_cache_literal_index + 1;	// scanģ���ַ����ݵ�����
                    // ���ַ�����д�뻺�����Ӧλ��
                    s_literals_cache[((s_cache_literal_index % (2*DATA_WIDTH)) + 1) * LITERAL_WIDTH - 1 -: LITERAL_WIDTH] <= literal_from_scan;//scanģ���ַ����ݻ���<=//����scanģ���ַ�����
                     
                    s_cache_state_index <= s_cache_state_index + 1;	// scanģ��״̬���ݵ�����
                    // ��״̬����д�뻺�����Ӧλ��
                    s_states_cache[((s_cache_state_index % (2*DATA_WIDTH)) + 1) * STATE_WIDTH - 1 -: STATE_WIDTH] <= state_from_scan;
                    //����cnt��ֵ
						//��¼��ǰliteral��state��cache��д�˶��ٸ�����
                        if(write_lit_and_st_cnt < 6'd32)begin     //s1_cp_state_bram0_cnt����32�����ȥ32��������Զ���⵽����32���Ӷ�д��BRAM
                            write_lit_and_st_cnt <= write_lit_and_st_cnt + 6'd1;
                        end
                        else begin
                            write_lit_and_st_cnt <= write_lit_and_st_cnt + 6'd1 - 6'd32;
                            ban_continue_write <= 1'd0;     //�����cache=16ʱ��д�����//���ڷ�ֹдcache=32�����ݺ�cache=16����д��
                        end
                    end
                end
                else begin
                    //����ָ�����
                    //׷��len����0
                    //length���ȱ䳤��3-15������ͨ��case
                    //s_literals_cache[s_cache_literal_index % (2*DATA_WIDTH) * LITERAL_WIDTH +: length_from_scan * LITERAL_WIDTH] <= (length_from_scan * LITERAL_WIDTH)'b0;
                    //s_states_cache[((s_cache_state_index % (2*DATA_WIDTH)) + length_from_scan + 1) * STATE_WIDTH - 1 -: (length_from_scan + 1) * STATE_WIDTH] <= {(length_from_scan * STATE_WIDTH)'b0 , state_from_scan};
                    pointer_deal <= 1'b0;
                    case (length_from_scan)	// ����scanģ��ָ�볤��
                        8'd3: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin   //ָ��û�д�β��Խ��ͷ
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 3 * LITERAL_WIDTH] <=  {(3 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH +: 3 * STATE_WIDTH] <= {{(3 * STATE_WIDTH){1'b0}}};
                            end
                            else begin   //����cache�������������룬��ͷ��βһ������
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;    
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd4: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 4 * LITERAL_WIDTH] <= {(4 * LITERAL_WIDTH){1'b0}};	//0000000����
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH +: 4 * STATE_WIDTH] <= {{(4 * STATE_WIDTH){1'b0}}};
                            end
                            else begin 
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;    
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd5: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 5 * LITERAL_WIDTH] <= {(5 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH +: 5 * STATE_WIDTH] <= {{(5 * STATE_WIDTH){1'b0}}};
                            end
                            else begin 
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;    
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd6: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 6 * LITERAL_WIDTH] <= {(6 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH +: 6 * STATE_WIDTH] <= {{(6 * STATE_WIDTH){1'b0}}};
                            end
                            else begin 
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;    
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd7: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH))* LITERAL_WIDTH +: 7 * LITERAL_WIDTH] <= {(7 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH))* STATE_WIDTH +: 7 * STATE_WIDTH] <= {{(7 * STATE_WIDTH){1'b0}}};
                            end
                            else begin 
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;    
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd8: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 8 * LITERAL_WIDTH] <= {(8 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH +: 8 * STATE_WIDTH] <= {{(8 * STATE_WIDTH){1'b0}}};
                            end
                            else begin 
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;    
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd9: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 9 * LITERAL_WIDTH] <= {(9 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH +: 9 * STATE_WIDTH] <= {{(9 * STATE_WIDTH){1'b0}}};
                            end
                            else begin 
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;    
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd10: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 10 * LITERAL_WIDTH] <= {(10 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH +: 10 * STATE_WIDTH] <= {{(10 * STATE_WIDTH){1'b0}}};
                            end
                            else begin 
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;    
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd11: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 11 * LITERAL_WIDTH] <= {(11 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH +: 11 * STATE_WIDTH] <= {{(11 * STATE_WIDTH){1'b0}}};
                            end
                            else begin 
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;    
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd12: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 12 * LITERAL_WIDTH] <= {(12 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH +: 12 * STATE_WIDTH] <= {{(12 * STATE_WIDTH){1'b0}}};
                            end
                            else begin 
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;    
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd13: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 13 * LITERAL_WIDTH] <= {(13 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH +: 13 * STATE_WIDTH] <= {{(13 * STATE_WIDTH){1'b0}}};
                            end
                            else begin 
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;    
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd14: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 14 * LITERAL_WIDTH] <= {(14 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH +: 14 * STATE_WIDTH] <= {{(14 * STATE_WIDTH){1'b0}}};
                            end
                            else begin 
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;    
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd15: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 15 * LITERAL_WIDTH] <= {(15 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH+ : 15 * STATE_WIDTH] <= {{(15 * STATE_WIDTH){1'b0}}};
                            end
                            else begin 
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;    
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        8'd16: begin
                            if(s_cache_literal_index[4:0] + length_from_scan <= 6'd32)begin
                                s_literals_cache[(s_cache_literal_index % (2*DATA_WIDTH)) * LITERAL_WIDTH +: 16 * LITERAL_WIDTH] <= {(16 * LITERAL_WIDTH){1'b0}};
                                s_states_cache[(s_cache_state_index % (2*DATA_WIDTH)) * STATE_WIDTH +: 16 * STATE_WIDTH] <= {{(16 * STATE_WIDTH){1'b0}}};
                            end
                            else begin 
                                s_literals_cache <= s_literals_cache & mask_literal_head & mask_literal_end;    
                                s_states_cache <= s_states_cache & mask_state_head & mask_state_end;
                            end
                        end
                        default : ;
                    endcase
                    s_cache_literal_index <= s_cache_literal_index + length_from_scan;
                    s_cache_state_index <= s_cache_state_index + length_from_scan;
                    
					//��¼��ǰliteral��state��cache��д�˶��ٸ�����
                    if(write_lit_and_st_cnt < 6'd32)begin     //s1_cp_state_bram0_cnt����32�����ȥ32��������Զ���⵽����32���Ӷ�д��BRAM
                        write_lit_and_st_cnt <= write_lit_and_st_cnt + length_from_scan;
                    end
                    else begin
                        write_lit_and_st_cnt <= write_lit_and_st_cnt + length_from_scan - 6'd32;
                        ban_continue_write <= 1'd0;     //�����cache=16ʱ��д�����
                    end
                    
                    is_pointer_delay <= 1'b1;
                    is_pointer_to_mm_reg <= 1'b1;	//��ָ���źŴ�һ�ģ���������д��bram֮ʱ
                end
            end
            
            // ���ʵ�ʱ��ˢ��д��BRAM
            // д�뵽[15]λʱ��ˢ��д��BRAM0
            if(write_lit_and_st_cnt >= 6'd16 && !write_lit_and_st_flag && !ban_continue_write)begin	//cache��ǰʮ��λû��д��//�����cache=16ʱ��д�����
                // �ַ�����д�뵽BRAM0
                flag1 <= 1;
                ban_continue_write <= 1'd1;     //��ֹcache=16ʱ��д��
                lit_and_st_data_write_cnt <= lit_and_st_data_write_cnt + 32'd1;	//��¼д���˶��ٴ�DATA_WIDTH�����ݣ��������У��ǰ�����Ƿ�д����ж�
                write_lit_and_st_flag <= 1'b1;	//��¼cache��ǰʮ��λ�Ƿ���д��
                s_literal_enable_bram0 <= 1;
                s_literal_bram0_we <= 1;
                s_literal_bram0_addr <= s_cache_literal_index[INDEX_WIDTH - 1:5];			// BRAM0�ַ���ַ(scan)
                s_literals_to_bram0 <= s_literals_cache[DATA_WIDTH * LITERAL_WIDTH - 1:0];	// scanģ��д��BRAM0���ַ�����(scan)

                // ״̬����д�뵽BRAM0
                s1_state_enable_bram0 <= 1;		//ģ��1// BRAM0״̬ʹ��(scan)
                s1_state_bram0_we <= 1;
                s1_state_bram0_addr <= s_cache_state_index[INDEX_WIDTH - 1:5];
                s_states_to_bram0 <= s_states_cache[DATA_WIDTH * STATE_WIDTH - 1:0];
                
                // Ŀ��״̬����д�뵽BRAM0
                s1_cp_state_enable_bram0 <= 1;
                s1_cp_state_bram0_we <= 1;
                s1_cp_state_bram0_addr <= s_cache_state_index[INDEX_WIDTH - 1:5];
                s_cp_states_to_bram0 <= s_states_cache[DATA_WIDTH * STATE_WIDTH - 1:0];
            end
            
            // д�뵽[31]λʱ��ˢ��д��BRAM1
            if(write_lit_and_st_cnt >= 6'd32 && write_lit_and_st_flag)begin  	//cache��ǰʮ��λ�Ѿ�д��
                flag1 <= 1;
                lit_and_st_data_write_cnt <= lit_and_st_data_write_cnt + 32'd1;	//��¼д���˶��ٴ�DATA_WIDTH�����ݣ��������У��ǰ�����Ƿ�д����ж�
                write_lit_and_st_flag <= 1'b0;
                s_literal_enable_bram1 <= 1;
                s_literal_bram1_we <= 1;
                s_literal_bram1_addr <= s_cache_literal_index[INDEX_WIDTH - 1:5] - 10'd1;	///////////////////////////
                s_literals_to_bram1 <= s_literals_cache[2 * DATA_WIDTH * LITERAL_WIDTH - 1 : DATA_WIDTH * LITERAL_WIDTH];
            
                // ״̬����д�뵽BRAM1
                
                s1_state_enable_bram1 <= 1;
                s1_state_bram1_we <= 1;
                s1_state_bram1_addr <= s_cache_state_index[INDEX_WIDTH - 1:5] -10'd1;
                s_states_to_bram1 <= s_states_cache[2 * DATA_WIDTH * STATE_WIDTH - 1 : DATA_WIDTH * STATE_WIDTH];
                
                // ͬʱд��Ŀ��״̬BRAM1
                s1_cp_state_enable_bram1 <= 1;
                s1_cp_state_bram1_we <= 1;
                s1_cp_state_bram1_addr <= s_cache_state_index[INDEX_WIDTH - 1:5] -10'd1;
                s_cp_states_to_bram1 <= s_states_cache[2 * DATA_WIDTH * STATE_WIDTH - 1 : DATA_WIDTH * STATE_WIDTH];
    
            end
            
            if(last_literal)begin  //���������������ݺ󣬽�����β//�������һ���ַ�
                mm_end1 <= 1'd1;      //��־��mm��������������ĺ�ѽ����źŴ���tracker
                flag1 <= 1;            
                if(!write_lit_and_st_flag)begin    //��ʾ��������bram0//cache��ǰʮ��λû��д��
                    s_literal_enable_bram0 <= 1;       //�����ַ�
                    s_literal_bram0_we <= 1;
                    lit_and_st_data_write_cnt <= lit_and_st_data_write_cnt + 32'd1;
                    s_literal_bram0_addr <= s_cache_literal_index[INDEX_WIDTH - 1:5];
                    
                    
                    s1_state_enable_bram0 <= 1;
                    s1_state_bram0_we <= 1;
                    s1_state_bram0_addr <= s_cache_state_index[INDEX_WIDTH - 1:5];
                
                    // ͬʱд��Ŀ��״̬BRAM0
                    s1_cp_state_enable_bram0 <= 1;
                    s1_cp_state_bram0_we <= 1;
                    s1_cp_state_bram0_addr <= s_cache_state_index[INDEX_WIDTH - 1:5];
                    case(write_lit_and_st_cnt)	//��¼��ǰliteral��state��cache��д�˶��ٸ�����
                        6'd0:begin        		//��ʾ��д����һ�Σ������һ���ַ��պ���ͷ
                            s_literals_to_bram0 <= {{{15 * LITERAL_WIDTH}{1'b0}}, literal_from_scan};
                            s_states_to_bram0 <= {{{15 * STATE_WIDTH}{1'b0}}, state_from_scan};
                            s_cp_states_to_bram0 <= {{{15 * STATE_WIDTH}{1'b0}}, state_from_scan};
                        end
                        6'd1:begin
                            s_literals_to_bram0 <= {{{14 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[1 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{{14 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[1 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{{14 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[1 * STATE_WIDTH - 1:0]};
                        end
                        6'd2:begin
                            s_literals_to_bram0 <= {{{13 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[2 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{{13 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[2 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{{13 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[2 * STATE_WIDTH - 1:0]};
                        end
                        6'd3:begin
                            s_literals_to_bram0 <= {{{12 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[3 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{{12 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[3 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{{12 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[3 * STATE_WIDTH - 1:0]};
                        end
                        6'd4:begin
                            s_literals_to_bram0 <= {{{11 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[4 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{{11 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[4 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{{11 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[4 * STATE_WIDTH - 1:0]};
                        end
                        6'd5:begin
                            s_literals_to_bram0 <= {{{10 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[5 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{{10 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[5 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{{10 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[5 * STATE_WIDTH - 1:0]};
                        end
                        6'd6:begin
                            s_literals_to_bram0 <= {{{9 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[6 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{{9 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[6 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{{9 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[6 * STATE_WIDTH - 1:0]};
                        end
                        6'd7:begin
                            s_literals_to_bram0 <= {{{8 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[7 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{{8 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[7 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{{8 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[7 * STATE_WIDTH - 1:0]};
                        end
                        6'd8:begin
                            s_literals_to_bram0 <= {{{7 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[8 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{{7 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[8 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{{7 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[8 * STATE_WIDTH - 1:0]};
                        end
                        6'd9:begin
                            s_literals_to_bram0 <= {{{6 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[9 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{{6 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[9 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{{6 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[9 * STATE_WIDTH - 1:0]};
                        end
                        6'd10:begin
                            s_literals_to_bram0 <= {{{5 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[10 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{{5 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[10 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{{5 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[10 * STATE_WIDTH - 1:0]};
                        end
                        6'd11:begin
                            s_literals_to_bram0 <= {{{4 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[11 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{{4 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[11 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{{4 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[11 * STATE_WIDTH - 1:0]};
                        end
                        6'd12:begin
                            s_literals_to_bram0 <= {{{3 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[12 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{{3 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[12 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{{3 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[12 * STATE_WIDTH - 1:0]};
                        end
                        6'd13:begin
                            s_literals_to_bram0 <= {{{2 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[13 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{{2 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[13 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{{2 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[13 * STATE_WIDTH - 1:0]};
                        end
                        6'd14:begin
                            s_literals_to_bram0 <= {{{1 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[14 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {{{1 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[14 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {{{1 * STATE_WIDTH}{1'b0}}, state_from_scan, s_states_cache[14 * STATE_WIDTH - 1:0]};
                        end
                        6'd15:begin
                            s_literals_to_bram0 <= {literal_from_scan, s_literals_cache[15 * LITERAL_WIDTH - 1:0]};
                            s_states_to_bram0 <= {state_from_scan, s_states_cache[15 * STATE_WIDTH - 1:0]};
                            s_cp_states_to_bram0 <= {state_from_scan, s_states_cache[15 * STATE_WIDTH - 1:0]};
                        end
                        default: ;
                    endcase    
                end
            
                else begin            //��ʾ��������BRAM1
                    s_literal_enable_bram1 <= 1;
                    s_literal_bram1_we <= 1;
                    lit_and_st_data_write_cnt <= lit_and_st_data_write_cnt + 32'd1;
                    s_literal_bram1_addr <= s_cache_literal_index[INDEX_WIDTH - 1:5];
                
                    s1_state_enable_bram1 <= 1;
                    s1_state_bram1_we <= 1;
                    s1_state_bram1_addr <= s_cache_state_index[INDEX_WIDTH - 1:5];

                    s1_cp_state_enable_bram1 <= 1;
                    s1_cp_state_bram1_we <= 1;
                    s1_cp_state_bram1_addr <= s_cache_state_index[INDEX_WIDTH - 1:5];
                    
                    case(write_lit_and_st_cnt)
                        6'd16:begin
                            s_literals_to_bram1  <= {{{15 * LITERAL_WIDTH}{1'b0}}, literal_from_scan};
                            s_states_to_bram1    <= {{{15 * STATE_WIDTH}{1'b0}},   state_from_scan};
                            s_cp_states_to_bram1 <= {{{15 * STATE_WIDTH}{1'b0}},   state_from_scan};
                        end
                        6'd17:begin
                            s_literals_to_bram1  <= {{{14 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[17 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{{14 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[17 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{{14 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[17 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd18:begin
                            s_literals_to_bram1  <= {{{13 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[18 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{{13 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[18 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{{13 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[18 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd19:begin
                            s_literals_to_bram1  <= {{{12 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[19 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{{12 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[19 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{{12 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[19 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd20:begin
                            s_literals_to_bram1  <= {{{11 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[20 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{{11 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[20 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{{11 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[20 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd21:begin
                            s_literals_to_bram1  <= {{{10 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[21 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{{10 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[21 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{{10 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[21 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd22:begin
                            s_literals_to_bram1  <= {{{9 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[22 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{{9 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[22 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{{9 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[22 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd23:begin
                            s_literals_to_bram1  <= {{{8 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[23 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{{8 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[23 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{{8 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[23 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd24:begin
                            s_literals_to_bram1  <= {{{7 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[24 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{{7 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[24 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{{7 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[24 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd25:begin
                            s_literals_to_bram1  <= {{{6 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[25 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{{6 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[25 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{{6 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[25 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd26:begin
                            s_literals_to_bram1  <= {{{5 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[26 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{{5 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[26 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{{5 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[26 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd27:begin
                            s_literals_to_bram1  <= {{{4 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[27 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{{4 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[27 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{{4 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[27 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd28:begin
                            s_literals_to_bram1  <= {{{3 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[28 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{{3 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[28 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{{3 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[28 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd29:begin
                            s_literals_to_bram1  <= {{{2 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[29 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{{2 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[29 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{{2 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[29 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd30:begin
                            s_literals_to_bram1  <= {{{1 * LITERAL_WIDTH}{1'b0}}, literal_from_scan, s_literals_cache[30 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= {{{1 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[30 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {{{1 * STATE_WIDTH}{1'b0}},   state_from_scan,     s_states_cache[30 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        6'd31:begin
                            s_literals_to_bram1  <= {literal_from_scan, s_literals_cache[31 * LITERAL_WIDTH - 1 : 16 * LITERAL_WIDTH]};
                            s_states_to_bram1    <= { state_from_scan,     s_states_cache[31 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                            s_cp_states_to_bram1 <= {state_from_scan,     s_states_cache[31 * STATE_WIDTH - 1: 16 * STATE_WIDTH]};
                        end
                        default: ;
                    endcase
                end
            end
            
            
        
            if(mm_end1)        //mm���ݴ�����ɣ��ѽ����źŴ���tracker
                mm_end <= 1'd1;
        end
    end
    
            
            
    // =============================================
    // ��ȡ���״̬�߼�
    // =============================================
    /**
     * ��ȡ���״̬�߼���
     * 1. ����������BRAM�򻺳��ж�ȡ
     * 2. �ֲ�����ȷ����ȷ��ȡ
     */
//    always @(posedge clk or negedge rst_n) begin
//        if (!rst_n) begin
//            last_state_step <= 0;
//            last_state <= 0;

//            s2_state_enable_bram0 <= 0;
//            s2_state_enable_bram1 <= 0;
//            s2_state_bram0_we <= 0;
//            s2_state_bram1_we <= 0;
//            s2_state_bram0_addr <= 0;
//            s2_state_bram1_addr <= 0;

//            s2_cp_state_enable_bram0 <= 0;
//            s2_cp_state_enable_bram1 <= 0;
//            s2_cp_state_bram0_we <= 0;
//            s2_cp_state_bram1_we <= 0;
//            s2_cp_state_bram0_addr <= 0;
//            s2_cp_state_bram1_addr <= 0;
//            bram_flag <= 0;
//            laststate_vaild <= 1'b0;
//            lastliteral_index_to_mm_vaild_reg <= 1'd0;
//        end
//        else begin
//            case(last_state_step)	// ��ȡ���״̬�ķֲ�����
//                2'd0: begin
//                    laststate_vaild <= 1'b0;    //�źŸ�λ
//                    if(lastliteral_index_to_mm_vaild || lastliteral_index_to_mm_vaild_reg)begin	//���״̬����������Ч�ź�
//                        // ���״̬�����Ƿ���BRAM��
//                        lastliteral_index_to_mm_vaild_reg <= 1'd1;
//                        if(last_state_index[INDEX_WIDTH - 1:5] != s_cache_state_index[INDEX_WIDTH - 1:5]) begin	// ���״̬���� != // scanģ��״̬���ݵ�����
//                            bram_flag <= 1'b1;	//�ڶ�ȡָ��ǰ���һ���ַ�״̬������ʹ��
//                            // ��BRAM��׼����ȡ
//                            if(last_state_index[4] == 0) begin 
//                                // ��BRAM0��
//                                s2_state_enable_bram0 <= 1;
//                                s2_state_bram0_we <= 0;
//                                s2_state_bram0_addr <= last_state_index[INDEX_WIDTH - 1:5];
//                            end
//                            else begin
//                                // ��BRAM1��
//                                s2_state_enable_bram1 <= 1;
//                                s2_state_bram1_we <= 0;
//                                s2_state_bram1_addr <= last_state_index[INDEX_WIDTH - 1:5];
                                
//                            end
//                            if(!flag1) begin //flag1Ϊ1����scan����д����ֹ��ģ��״̬��ת
//                                last_state_step <= 2'd1; 
//                            end
//                            else begin
//                                last_state_step <= 2'd0; 
//                            end    
//                        end
                        
//                        else begin
//                            // �ڻ�����
//                            last_state_step <= 2'd2;
//                        end
//                    end
//                end
//                2'd1: begin
//                    // �ȴ�BRAM��ȡ
//                    last_state_step <= 2'd2;
//                end
                
//                2'd2: begin
//                    // ��ȡ���״̬
//                    if(bram_flag) begin	//�ڶ�ȡָ��ǰ���һ���ַ�״̬������ʹ��
//                        bram_flag <= 1'b0;
//                        // ��BRAM�ж�ȡ
//                        if(last_state_index[4] == 0) begin 	// ��BRAM0��
//                            last_state <= s_states_from_bram0[(last_state_index % DATA_WIDTH)*STATE_WIDTH +: STATE_WIDTH];
//                            s2_state_enable_bram0 <= 0;
//                            s2_state_bram0_we <= 0;
//                        end
//                        else begin							// ��BRAM1��
//                            last_state <= s_states_from_bram1[(last_state_index % DATA_WIDTH)*STATE_WIDTH +: STATE_WIDTH];
//                            s2_state_enable_bram1 <= 0;
//                            s2_state_bram1_we <= 0;
//                        end
//                    end
//                    else begin
//                        // ��Cache�ж�ȡ
//                        last_state <= s_states_cache[(last_state_index % (2*DATA_WIDTH))*STATE_WIDTH +: STATE_WIDTH];
//                    end
//                    laststate_vaild <= 1'b1;					//�źŸ�λ
//                    lastliteral_index_to_mm_vaild_reg <= 1'd0;	//���״̬����������Ч�ź�
//                    last_state_step <= 2'd0;					// ��ȡ���״̬�ķֲ�����
//                end
                
//                default: last_state_step <= 2'd0;
//            endcase
//        end
//    end
// =============================================
    // 获取最后状态逻辑
    // =============================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            last_state_step <= 0;
            last_state <= 0;
            s2_state_enable_bram0 <= 0;
            s2_state_enable_bram1 <= 0;
            s2_state_bram0_we <= 0;
            s2_state_bram1_we <= 0;
            s2_state_bram0_addr <= 0;
            s2_state_bram1_addr <= 0;
            s2_cp_state_enable_bram0 <= 0;
            s2_cp_state_enable_bram1 <= 0;
            s2_cp_state_bram0_we <= 0;
            s2_cp_state_bram1_we <= 0;
            s2_cp_state_bram0_addr <= 0;
            s2_cp_state_bram1_addr <= 0;
            bram_flag <= 0;
            laststate_vaild <= 1'b0;
            lastliteral_index_to_mm_vaild_reg <= 1'd0;
        end
        else begin
            // 默认复位拉低
            s2_state_enable_bram0 <= 0;
            s2_state_enable_bram1 <= 0;

            case(last_state_step)
                2'd0: begin
                    laststate_vaild <= 1'b0; // 默认复位有效信号
                    if(lastliteral_index_to_mm_vaild || lastliteral_index_to_mm_vaild_reg)begin
                        
                        // Cache 命中
                        if(last_state_index[INDEX_WIDTH - 1:5] == s_cache_state_index[INDEX_WIDTH - 1:5]) begin
                            // 直接在这个周期拿 Cache 数据并拉高 Valid
                            last_state <= s_states_cache[(last_state_index % (2*DATA_WIDTH))*STATE_WIDTH +: STATE_WIDTH];
                            laststate_vaild <= 1'b1; 
                            lastliteral_index_to_mm_vaild_reg <= 1'd0; 
                        end
                        
                        // Cache 未命中，走原有 BRAM 流程
                        else begin
                            lastliteral_index_to_mm_vaild_reg <= 1'd1;
                            bram_flag <= 1'b1;
                            if(!flag1) begin 
                                if(last_state_index[4] == 0) begin 
                                    s2_state_enable_bram0 <= 1;
                                    s2_state_bram0_we <= 0;
                                    s2_state_bram0_addr <= last_state_index[INDEX_WIDTH - 1:5];
                                end
                                else begin
                                    s2_state_enable_bram1 <= 1;
                                    s2_state_bram1_we <= 0;
                                    s2_state_bram1_addr <= last_state_index[INDEX_WIDTH - 1:5];
                                end
                                last_state_step <= 2'd1; 
                            end
                            else begin
                                last_state_step <= 2'd0; 
                            end    
                        end
                    end
                end
                
                2'd1: begin
                    // 等待 BRAM 寻址
                    last_state_step <= 2'd2;
                end
                
                2'd2: begin
                    // 从 BRAM 中读取数据 (逻辑与原版一致，安全第一)
                    if(bram_flag) begin
                        bram_flag <= 1'b0;
                        if(last_state_index[4] == 0) begin 
                            last_state <= s_states_from_bram0[(last_state_index % DATA_WIDTH)*STATE_WIDTH +: STATE_WIDTH];
                        end
                        else begin
                            last_state <= s_states_from_bram1[(last_state_index % DATA_WIDTH)*STATE_WIDTH +: STATE_WIDTH];
                        end
                    end
                    laststate_vaild <= 1'b1;
                    lastliteral_index_to_mm_vaild_reg <= 1'd0;
                    last_state_step <= 2'd0;
                end
                
                default: last_state_step <= 2'd0;
            endcase
        end
    end
    
/*    
reg  [DATA_WIDTH*STATE_WIDTH-1:0]       test_bram0;
reg  [DATA_WIDTH*STATE_WIDTH-1:0]       test_bram1;
reg             test_start;
reg             test_start_1;
    
    always @(*) begin
        // ����Ĭ��ֵ
        if (!rst_n) begin
            s_state_enable_bram0 = 0;
            s_state_enable_bram1 = 0;
            s_state_bram0_we     = 0;
            s_state_bram1_we     = 0;
            s_state_bram0_addr   = 0;
            s_state_bram1_addr   = 0;
    
            s_cp_state_enable_bram0 = 0;
            s_cp_state_enable_bram1 = 0;
            s_cp_state_bram0_we     = 0;
            s_cp_state_bram1_we     = 0;
            s_cp_state_bram0_addr   = 0;
            s_cp_state_bram1_addr   = 0;
            
            test_bram0   = 0;
            test_bram1   = 0;
            test_start   = 0;
            test_start_1 = 0;
        end
        
        // ����flag1ѡ���ź�Դ
        if(!mm_end)begin
            if (flag1) begin
                s_state_enable_bram0 = s1_state_enable_bram0;
                s_state_enable_bram1 = s1_state_enable_bram1;
                s_state_bram0_we     = s1_state_bram0_we;        //����scanģ�������
                s_state_bram1_we     = s1_state_bram1_we;
                s_state_bram0_addr   = s1_state_bram0_addr;
                s_state_bram1_addr   = s1_state_bram1_addr;
    
                s_cp_state_enable_bram0 = s1_cp_state_enable_bram0;
                s_cp_state_enable_bram1 = s1_cp_state_enable_bram1;
                s_cp_state_bram0_we     = s1_cp_state_bram0_we;
                s_cp_state_bram1_we     = s1_cp_state_bram1_we;
                s_cp_state_bram0_addr   = s1_cp_state_bram0_addr;
                s_cp_state_bram1_addr   = s1_cp_state_bram1_addr;
            end
            else begin
                s_state_enable_bram0 = s2_state_enable_bram0;
                s_state_enable_bram1 = s2_state_enable_bram1;
                s_state_bram0_we     = s2_state_bram0_we;     //��ȡ���״̬
                s_state_bram1_we     = s2_state_bram1_we;
                s_state_bram0_addr   = s2_state_bram0_addr;
                s_state_bram1_addr   = s2_state_bram1_addr;
    
                s_cp_state_enable_bram0 = s2_cp_state_enable_bram0;
                s_cp_state_enable_bram1 = s2_cp_state_enable_bram1;
                s_cp_state_bram0_we     = s2_cp_state_bram0_we;
                s_cp_state_bram1_we     = s2_cp_state_bram1_we;
                s_cp_state_bram0_addr   = s2_cp_state_bram0_addr;
                s_cp_state_bram1_addr   = s2_cp_state_bram1_addr;
            end
        end
        else if(mm_end && !test_start)begin
                test_start              = 1;
                s_cp_state_enable_bram0 = 1;
                s_cp_state_enable_bram1 = 1;
                s_cp_state_bram0_we     = 0;
                s_cp_state_bram1_we     = 0;
                s_cp_state_bram0_addr   = 0;
                s_cp_state_bram1_addr   = 0;
        end
        else if(test_start && !test_start_1)begin
                test_start_1            = 1;
                s_cp_state_enable_bram0 = 1;
                s_cp_state_enable_bram1 = 1;
                s_cp_state_bram0_we     = 0;
                s_cp_state_bram1_we     = 0;
                s_cp_state_bram0_addr   = 0;
                s_cp_state_bram1_addr   = 0;
        end
        else begin
                test_bram0 = s_cp_states_from_bram0;
                test_bram1 = s_cp_states_from_bram1;
                s_cp_state_bram0_addr = s_cp_state_bram0_addr + 1'd1;
                s_cp_state_bram1_addr = s_cp_state_bram1_addr + 1'd1;
        end
    end
*/

    //ǰ����ģ������ȼ��ٲ�
    always @(*) begin
        // ����Ĭ��ֵ
        if (!rst_n) begin
            s_state_enable_bram0 = 0;
            s_state_enable_bram1 = 0;
            s_state_bram0_we     = 0;
            s_state_bram1_we     = 0;
            s_state_bram0_addr   = 0;
            s_state_bram1_addr   = 0;
    
            s_cp_state_enable_bram0 = 0;
            s_cp_state_enable_bram1 = 0;
            s_cp_state_bram0_we     = 0;
            s_cp_state_bram1_we     = 0;
            s_cp_state_bram0_addr   = 0;
            s_cp_state_bram1_addr   = 0;
        end
        
        // ����flag1ѡ���ź�Դ
        if (flag1) begin	//flag1Ϊ1����scan����д
            s_state_enable_bram0 = s1_state_enable_bram0;
            s_state_enable_bram1 = s1_state_enable_bram1;
            s_state_bram0_we     = s1_state_bram0_we;        //����scanģ�������
            s_state_bram1_we     = s1_state_bram1_we;
            s_state_bram0_addr   = s1_state_bram0_addr;
            s_state_bram1_addr   = s1_state_bram1_addr;
    
            s_cp_state_enable_bram0 = s1_cp_state_enable_bram0;
            s_cp_state_enable_bram1 = s1_cp_state_enable_bram1;
            s_cp_state_bram0_we     = s1_cp_state_bram0_we;
            s_cp_state_bram1_we     = s1_cp_state_bram1_we;
            s_cp_state_bram0_addr   = s1_cp_state_bram0_addr;
            s_cp_state_bram1_addr   = s1_cp_state_bram1_addr;
        end
        else begin
            s_state_enable_bram0 = s2_state_enable_bram0;
            s_state_enable_bram1 = s2_state_enable_bram1;
            s_state_bram0_we     = s2_state_bram0_we;     //��ȡ���״̬
            s_state_bram1_we     = s2_state_bram1_we;
            s_state_bram0_addr   = s2_state_bram0_addr;
            s_state_bram1_addr   = s2_state_bram1_addr;
    
            s_cp_state_enable_bram0 = s2_cp_state_enable_bram0;
            s_cp_state_enable_bram1 = s2_cp_state_enable_bram1;
            s_cp_state_bram0_we     = s2_cp_state_bram0_we;
            s_cp_state_bram1_we     = s2_cp_state_bram1_we;
            s_cp_state_bram0_addr   = s2_cp_state_bram0_addr;
            s_cp_state_bram1_addr   = s2_cp_state_bram1_addr;
        end
    end


    // =============================================
    // trackerģ�鴦���߼�
    // =============================================
    /**
     * Ϊtrackerģ���ṩ״̬���ݣ�
     * 1. ����tracker�ĵ�ַ����
     * 2. ��BRAM�ж�ȡ��Ӧ����
     * 3. ��Ϻ��ṩ��trackerģ��
     */
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // ��λ�����ź�
            v2_cp_state_enable_bram0 <= 0;
            v2_cp_state_enable_bram1 <= 0;
            v2_cp_state_bram0_we <= 0;
            v2_cp_state_bram1_we <= 0;
            v2_cp_state_bram0_addr <= 0; 
            v2_cp_state_bram1_addr <= 0;

            states_to_tracker <= 0;
            data_vaild_to_tracker <=0;
            tracker_step <= 0;
            tracker_addr_valid_1 <= 0; 
        end
        else begin
            case(tracker_step)	// trackerģ��״̬�ķֲ�����
                2'd0: begin
                    // ��ַ��Чʱ׼����ȡ
                    data_vaild_to_tracker <= 1'b0;
                    if(tracker_addr_valid || tracker_addr_valid_1) begin	// tracker��ַ��Ч�ź�//�����ź�
                        tracker_addr_valid_1 <= 1'd1;	//�����ź�
                        v2_cp_state_enable_bram0 <= 1;	//ģ�����BRAM0Ŀ��״̬ʹ��(verification)
                        v2_cp_state_enable_bram1 <= 1;	//ģ�����BRAM1Ŀ��״̬ʹ��(verification)

                        v2_cp_state_bram0_addr <= tracker_addr[14:5];	// ����ӿ�tracker�ĵ�ַ
                        v2_cp_state_bram1_addr <= tracker_addr[14:5];
                        if(!flag2) begin //flag2��1�������ڻ�д����ֹ��ģ��״̬��ת
                           tracker_step <= 2'd1; 
                        end
                        else begin
                           tracker_step <= 2'd0; 
                        end   
                    end
                end
                
                2'd1: begin
                    // �ر�BRAMʹ��
                    v2_cp_state_enable_bram0 <= 0;
                    v2_cp_state_enable_bram1 <= 0;
                    tracker_addr_valid_1 <= 1'd0;
                    tracker_step <= 2'd2;
                end
                
                2'd2: begin
                    // ������ݺ��ṩ��tracker
                    states_to_tracker <= {cp_states_from_bram1, cp_states_from_bram0};	//�����tracker��״̬����	// ��RAM1��RAM0��ȡ��״̬����
                    data_vaild_to_tracker <= 1'b1;
                    tracker_step <= 2'd0;
                end
                
                default: tracker_step <= 2'd0;
            endcase
        end
    end 
    // =============================================
    // verificationģ�����ݴ����߼�
    // =============================================
    /**
     * ����verificationģ������ݣ�
     * 1. ����У����
     * 2. ����У���������Ƿ��д����
     * 3. �������ݻ�д
     */
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // ��λ�����ź�
            t_literals_block <= 0;
            t_states_block <= 0;

            write_back_step <= 0;

            v_literals_to_bram0 <= 0;
            v_literals_to_bram1 <= 0;
            v_states_to_bram0 <= 0;
            v_states_to_bram1 <= 0;
            v_cp_states_to_bram0 <= 0;
            v_cp_states_to_bram1 <= 0;

            flag2 <= 0;

            v1_literal_enable_bram0 <= 0;
            v1_literal_enable_bram1 <= 0;
            v1_literal_bram0_we <= 0;
            v1_literal_bram1_we <= 0;
            v1_literal_bram0_addr <= 0; 
            v1_literal_bram1_addr <= 0;

            v1_state_enable_bram0 <= 0;
            v1_state_enable_bram1 <= 0;
            v1_state_bram0_we <= 0;
            v1_state_bram1_we <= 0;
            v1_state_bram0_addr <= 0; 
            v1_state_bram1_addr <= 0;

            v1_cp_state_enable_bram0 <= 0;
            v1_cp_state_enable_bram1 <= 0;
            v1_cp_state_bram0_we <= 0;
            v1_cp_state_bram1_we <= 0;
            v1_cp_state_bram0_addr <= 0; 
            v1_cp_state_bram1_addr <= 0;
            
            write_back_end <= 1'b1;
            
//
        end
        else begin
            v1_literal_bram0_we <= 0;  	//�źŸ�λ//ģ��1��BRAM0�ַ�дʹ��(verification)
            v1_literal_bram1_we <= 0;
            v1_cp_state_bram0_we <= 0;	//ģ��1��BRAM0Ŀ��״̬дʹ��(verification)
            v1_cp_state_bram1_we <= 0;
            v1_state_bram0_we <= 0;		//ģ��1��BRAM0״̬дʹ��(verification)
            v1_state_bram1_we <= 0;
            // У��ɹ�����ҪУ��ʱ��Ҫ��д����
            if((v_first == 1 && (v_success || v_continue)) || !write_back_end) begin	//�ǵ�һ��У�飬�ɹ�У�����Ҫ����У���ź�	//û����д�����
                // ��һ��У��ɹ������У��ʱ׼����д����
                write_back_end <= 1'b0;
                flag2 <= 1;
    
                if(write_back_addr[4] == 0) begin	// д�ص�ַ����Ϊbramѭ����Ե�ʣ�����ֻȡindex�ĺ�15λ
                    // ͬһ��д��
                    //׼����д��ַ������...
                    case(write_back_step)
                        0: begin
                            //��λ��
							//�ַ����ݿ黺��(��У��ɹ����д)<=//����verification���ַ�����(���)<<****//�ַ����ݿ黺��(��У��ɹ����д)
							//�ַ�״̬�黺��(��У��ɹ����д)
                            t_literals_block <= literals_from_v << (write_back_addr[3:0] * LITERAL_WIDTH) | tmp_literals_block;    //write_back_addrֻ��Ҫȡ����λ��һ��BRAM�еľ��룬��Ϊָ����ʼBRAM������ǰ��
                            t_states_block <= states_from_v << (write_back_addr[3:0] * STATE_WIDTH) | tmp_states_block;
                            write_back_step <= 1;
                        end
                        1: begin
                            v_states_to_bram0 <= t_states_block[DATA_WIDTH * STATE_WIDTH - 1:0];	// д��BRAM0��״̬����(verification)
                            v_states_to_bram1 <= t_states_block[2*DATA_WIDTH*STATE_WIDTH-1 : DATA_WIDTH*STATE_WIDTH];
                            v_literals_to_bram0 <= t_literals_block[DATA_WIDTH * LITERAL_WIDTH - 1:0];
                            v_literals_to_bram1 <= t_literals_block[2*DATA_WIDTH*LITERAL_WIDTH-1 : DATA_WIDTH*LITERAL_WIDTH];        
                            v_cp_states_to_bram0 <= t_states_block[DATA_WIDTH * STATE_WIDTH - 1:0];	// д��BRAM0Ŀ��״̬��״̬����(verification)
                            v_cp_states_to_bram1 <= t_states_block[2*DATA_WIDTH*STATE_WIDTH-1 : DATA_WIDTH*STATE_WIDTH];
                            
                            v1_literal_bram0_addr <= write_back_addr[14:5];	//ģ��1
                            v1_state_bram0_addr   <= write_back_addr[14:5];
                            v1_literal_bram1_addr <= write_back_addr[14:5];
                            v1_state_bram1_addr   <= write_back_addr[14:5];
                            v1_cp_state_bram0_addr <= write_back_addr[14:5];
                            v1_cp_state_bram1_addr <= write_back_addr[14:5];
    
                            
                            v1_literal_enable_bram0 <= 1;   //bram0һ��Ҫд��
                            v1_literal_bram0_we <= 1;
                            v1_state_enable_bram0 <= 1;
                            v1_state_bram0_we <= 1;
                            v1_cp_state_enable_bram0 <= 1;
                            v1_cp_state_bram0_we <= 1;

                            if((write_back_addr[3:0] + ptr_length) > 8'd16)begin  //�ж�ָ���Ƿ��Խ��bram1����û�У�����Ҫд��
                                v1_literal_enable_bram1 <= 1;
                                v1_literal_bram1_we <= 1;
                                v1_state_enable_bram1 <= 1;
                                v1_state_bram1_we <= 1;
                                v1_cp_state_enable_bram1 <= 1;
                                v1_cp_state_bram1_we <= 1;
                            end
                                
                            write_back_step <= 0;
                            write_back_end <= 1'b1;	//�Ƿ���д�����
                        end
                        default: write_back_step <= 0;
                    endcase
                end
                else begin
                    // ��ͬ��д��
                    //׼����д��ַ������...
                    case(write_back_step)
                        0: begin
                            //��λ��
                            t_literals_block <= literals_from_v << (write_back_addr[3:0] * LITERAL_WIDTH) | tmp_literals_block;	// �ַ����ݿ黺��(��У��ɹ����д)
                            t_states_block <= states_from_v << (write_back_addr[3:0] * STATE_WIDTH) | tmp_states_block;
                            write_back_step <= 1;
                        end
                        1: begin
                            v1_literal_bram1_addr <= write_back_addr[14:5];
                            v1_state_bram1_addr   <= write_back_addr[14:5];
                            v1_literal_bram0_addr <= write_back_addr[14:5] + 1;	//bram0 + 1
                            v1_state_bram0_addr   <= write_back_addr[14:5] + 1;
                            v1_cp_state_bram0_addr <= write_back_addr[14:5] + 1;
                            v1_cp_state_bram1_addr <= write_back_addr[14:5];
                            
                            v_states_to_bram1 <= t_states_block[DATA_WIDTH * STATE_WIDTH - 1:0];
                            v_states_to_bram0 <= t_states_block[2*DATA_WIDTH*STATE_WIDTH-1 : DATA_WIDTH*STATE_WIDTH];
                            v_literals_to_bram1 <= t_literals_block[DATA_WIDTH * LITERAL_WIDTH - 1:0];
                            v_literals_to_bram0 <= t_literals_block[2*DATA_WIDTH*LITERAL_WIDTH-1 : DATA_WIDTH*LITERAL_WIDTH];
                            v_cp_states_to_bram1 <= t_states_block[DATA_WIDTH * STATE_WIDTH - 1:0];
                            v_cp_states_to_bram0 <= t_states_block[2*DATA_WIDTH*STATE_WIDTH-1 : DATA_WIDTH*STATE_WIDTH];
                            
                            v1_literal_enable_bram1 <= 1;   //bram1һ��Ҫд��
                            v1_literal_bram1_we <= 1;
                            v1_state_enable_bram1 <= 1;
                            v1_state_bram1_we <= 1;
                            v1_cp_state_enable_bram1 <= 1;
                            v1_cp_state_bram1_we <= 1;
                            
                            if((write_back_addr[3:0] + ptr_length) > 8'd16)begin   //�ж�ָ���Ƿ��Խ����һ��bram0����û�У�����Ҫд��
                                v1_literal_enable_bram0 <= 1;
                                v1_literal_bram0_we <= 1;
                                v1_state_enable_bram0 <= 1;
                                v1_state_bram0_we <= 1;
                                v1_cp_state_enable_bram0 <= 1;
                                v1_cp_state_bram0_we <= 1;
                            end
                                
                            write_back_step <= 0;
                            write_back_end <= 1'b1;
                        end
                        default: write_back_step <= 0;
                    endcase
                end
            end
            
            else if((v_first == 0 && (v_success || v_continue)) || !write_back_end) begin
                // �ǵ�һ��У��ʱֱ�ӻ�д����
                write_back_end <= 1'b0;
                flag2 <= 1;
    
                if(write_back_addr[4] == 0) begin
                    // ͬһ��д��
                    //׼����д��ַ������...
                    case(write_back_step)
                        0: begin
                            //ֱ�Ӹ�ֵ
                            t_literals_block <= literals_from_v;	//����verification���ַ�����(���)
                            t_states_block <= states_from_v;
                            write_back_step <= 1;
                        end
                        1: begin
                            v_states_to_bram0 <= t_states_block[DATA_WIDTH * STATE_WIDTH - 1:0];
                            v_states_to_bram1 <= t_states_block[2*DATA_WIDTH*STATE_WIDTH-1 : DATA_WIDTH*STATE_WIDTH];
                            v_literals_to_bram0 <= t_literals_block[DATA_WIDTH * LITERAL_WIDTH - 1:0];
                            v_literals_to_bram1 <= t_literals_block[2*DATA_WIDTH*LITERAL_WIDTH-1 : DATA_WIDTH*LITERAL_WIDTH];        
                            v_cp_states_to_bram0 <= t_states_block[DATA_WIDTH * STATE_WIDTH - 1:0];
                            v_cp_states_to_bram1 <= t_states_block[2*DATA_WIDTH*STATE_WIDTH-1 : DATA_WIDTH*STATE_WIDTH];
                            
                            v1_literal_bram0_addr <= write_back_addr[14:5];
                            v1_state_bram0_addr   <= write_back_addr[14:5]; 
                            v1_literal_bram1_addr <= write_back_addr[14:5];
                            v1_state_bram1_addr   <= write_back_addr[14:5];
                            v1_cp_state_bram0_addr <= write_back_addr[14:5];
                            v1_cp_state_bram1_addr <= write_back_addr[14:5];
    
                            v1_literal_enable_bram0 <= 1;  
                            v1_literal_bram0_we <= 1;
                            v1_state_enable_bram0 <= 1;
                            v1_state_bram0_we <= 1;
                            v1_cp_state_enable_bram0 <= 1;
                            v1_cp_state_bram0_we <= 1;

                            v1_literal_enable_bram1 <= 1;
                            v1_literal_bram1_we <= 1;
                            v1_state_enable_bram1 <= 1;
                            v1_state_bram1_we <= 1;
                            v1_cp_state_enable_bram1 <= 1;
                            v1_cp_state_bram1_we <= 1;
                                
                            write_back_step <= 0;
                            write_back_end <= 1'b1;
                        end
                        default: write_back_step <= 0;
                    endcase
                end
                else begin
                    // ��ͬ��д��
                    //׼����д��ַ������...
                    case(write_back_step)
                        0: begin
                            //��λ��
                            t_literals_block <= literals_from_v;
                            t_states_block <= states_from_v;
                            write_back_step <= 1;
                        end
                        1: begin
                            v1_literal_bram1_addr <= write_back_addr[14:5];
                            v1_state_bram1_addr   <= write_back_addr[14:5];
                            v1_literal_bram0_addr <= write_back_addr[14:5] + 1;	//bram0 + 1
                            v1_state_bram0_addr   <= write_back_addr[14:5] + 1;
                            v1_cp_state_bram0_addr <= write_back_addr[14:5] + 1;
                            v1_cp_state_bram1_addr <= write_back_addr[14:5];
                            
                            v_states_to_bram1 <= t_states_block[DATA_WIDTH * STATE_WIDTH - 1:0];
                            v_states_to_bram0 <= t_states_block[2*DATA_WIDTH*STATE_WIDTH-1 : DATA_WIDTH*STATE_WIDTH];
                            v_literals_to_bram1 <= t_literals_block[DATA_WIDTH * LITERAL_WIDTH - 1:0];
                            v_literals_to_bram0 <= t_literals_block[2*DATA_WIDTH*LITERAL_WIDTH-1 : DATA_WIDTH*LITERAL_WIDTH];
                            v_cp_states_to_bram1 <= t_states_block[DATA_WIDTH * STATE_WIDTH - 1:0];
                            v_cp_states_to_bram0 <= t_states_block[2*DATA_WIDTH*STATE_WIDTH-1 : DATA_WIDTH*STATE_WIDTH];
                            
                            v1_literal_enable_bram1 <= 1;   //bram1һ��Ҫд��
                            v1_literal_bram1_we <= 1;
                            v1_state_enable_bram1 <= 1;
                            v1_state_bram1_we <= 1;
                            v1_cp_state_enable_bram1 <= 1;
                            v1_cp_state_bram1_we <= 1;
                            
                            v1_literal_enable_bram0 <= 1;
                            v1_literal_bram0_we <= 1;
                            v1_state_enable_bram0 <= 1;
                            v1_state_bram0_we <= 1;
                            v1_cp_state_enable_bram0 <= 1;
                            v1_cp_state_bram0_we <= 1;
                                
                            write_back_step <= 0;
                            write_back_end <= 1'b1;
                        end
                        default: write_back_step <= 0;
                    endcase
                end
            end
            
            else begin
                // ��������رտ����ź�
                flag2 <= 0;
            end 
        end
    end

     // =============================================
    // ״̬��
    // =============================================
    /**
     * ״̬�������߼���
     * 1. ��������ȥv
     * 2. Ԥȡд�ز�������
     */
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // ��λ״̬��
            current_state <= IDLE;
            copy_addr <= 0;
            write_back_addr <= 0;
            v_literals_cache <= 0;
            v_states_cache <= 0;
            literals_block <= 0;
            states_block <= 0;
            tmp_literals_block <= 0;
            tmp_states_block <= 0;

            v2_literal_enable_bram0 <= 1;
            v2_literal_enable_bram1 <= 1;
            v2_literal_bram0_we <= 0;
            v2_literal_bram1_we <= 0;
            v2_literal_bram0_addr <= 0;
            v2_literal_bram1_addr <= 0;

            v2_state_enable_bram0 <= 1;
            v2_state_enable_bram1 <= 1;
            v2_state_bram0_we <= 0;
            v2_state_bram1_we <= 0;
            v2_state_bram0_addr <= 0;
            v2_state_bram1_addr <= 0;
            v_enable <= 0;
            
            write_back_len <= 0;
            l_index       <= 0;
            ptr_length    <= 0;
            ptr_distance  <= 0;
            
            test <= 0;
        end
        else begin
            // ״̬ת��
            current_state <= next_state;	// ״̬���ĵ�ǰ״̬����һ״̬
            
            case (current_state)
                IDLE: begin
                    v_enable <= 0;   		//������Ч�źŹ���//�����verificationУ��������Ч�ź�
                end

                V_CALCUATE_ADDRESS: begin	//����Դ��ַ
                    // ����Դ��ַ��Ŀ���ַ
                    copy_addr <= ptr_from_v[38: 24] - ptr_from_v[15:0];	// ��ǰ������Դ��ַ//����verificationָ����Ϣ(l_index + pointer)//��Ϊbramѭ����Ե�ʣ�����ֻȡindex�ĺ�15λ
                    write_back_addr <= ptr_from_v[38: 24];           	//��Ϊbramѭ����Ե�ʣ�����ֻȡindex�ĺ�15λ
                    write_back_len <= ptr_from_v[23:16];
                    l_index       <= ptr_from_v[INDEX_WIDTH + 24 - 1 : 24];	// ����λ��
                    ptr_length    <= ptr_from_v[23:16];
                    ptr_distance  <= ptr_from_v[15:0]; 
                    before_ptr_state_index <= ptr_from_v[38: 24] - 1'd1;	//ָ��ǰһ���ַ���λ��
                    v_literals_cache <= 0;    //cache���
                    v_states_cache <= 0;
                end
                
                WAIT_FULL_BRAM: begin	// �ȴ�BRAM��ȫд��
                    // �ȴ�BRAM��ȫд��

                end
                
                FULL_BRAM: begin		// BRAM����ȫд��׼����ȡ
                    // ׼����BRAM��ȡ����
                    if(lit_and_st_data_write_cnt * 16 >= l_index + 5'd16)begin	//��¼д���˶��ٴ�DATA_WIDTH�����ݣ��������У��ǰ�����Ƿ�д����ж�
                        v2_literal_enable_bram0 <= 1;
                        v2_state_enable_bram0 <= 1;
                        v2_literal_enable_bram1 <= 1;
                        v2_state_enable_bram1 <= 1;
    
                        if(copy_addr[4] == 0) begin
                            // ͬһ���ȡ
                            v2_literal_bram0_addr <= copy_addr[14:5];
                            v2_state_bram0_addr   <= copy_addr[14:5];
                            v2_literal_bram1_addr <= copy_addr[14:5];
                            v2_state_bram1_addr   <= copy_addr[14:5];
                        end
                        else begin
                            // ��ͬ���ȡ
                            v2_literal_bram0_addr <= copy_addr[14:5] + 1;	//bram0+1
                            v2_state_bram0_addr   <= copy_addr[14:5] + 1;                     
                            v2_literal_bram1_addr <= copy_addr[14:5];
                            v2_state_bram1_addr   <= copy_addr[14:5];
                        end
                    end
                end
                
                WAIT: begin	// �ȴ�״̬(����)
                    //BRAM��ʹ�ܳ������ߣ��޸ĵ�ַΪд�����ݵĵ�ַ
                    if(before_ptr_state_index[4] == 0) begin	//ָ��ǰһ���ַ���λ��
                        // ͬһ���ȡ
                        v2_literal_bram0_addr <= before_ptr_state_index[14:5];
                        v2_state_bram0_addr   <= before_ptr_state_index[14:5];
                        v2_literal_bram1_addr <= before_ptr_state_index[14:5];
                        v2_state_bram1_addr   <= before_ptr_state_index[14:5];
                    end
                    else begin
                        // ��ͬ���ȡ
                        v2_literal_bram0_addr <= before_ptr_state_index[14:5] + 1;
                        v2_state_bram0_addr   <= before_ptr_state_index[14:5] + 1;                                
                        v2_literal_bram1_addr <= before_ptr_state_index[14:5];
                        v2_state_bram1_addr   <= before_ptr_state_index[14:5];
                    end
                    
                end
                
                RECIEVE_DATA: begin      //��ʱ�ǻ�ȡ�ο���������// ��RAM��������
                    // ���մ�RAM��ȡ������
                    if(copy_addr[4] == 0)begin 	// ��ǰ������Դ��ַ
                        literals_block <= {literals_from_bram1, literals_from_bram0};	//��RAM��ȡ���ַ����ݿ�(�������v_cache)
                        states_block <= {states_from_bram1, states_from_bram0};
                    end
                    else begin    //����λ����ʼλ����bram1��
                        literals_block <= {literals_from_bram0, literals_from_bram1};
                        states_block <= {states_from_bram0, states_from_bram1};
                        copy_addr <= copy_addr - DATA_WIDTH; 
                    end
                    
                    v2_literal_enable_bram0 <= 0;   //��ʹ������//ģ��2
                    v2_literal_enable_bram1 <= 0;
                    v2_state_enable_bram0   <= 0; 
                    v2_state_enable_bram1   <= 0;                    
                    
                end
                
                COPY_DATA: begin
                    // �����ݸ��Ƶ�У��ģ��
                    case(ptr_length)
                        8'd1: begin
                            v_literals_cache[LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: LITERAL_WIDTH];	//�����verificationУ���õ��ַ�����
                            v_states_cache[STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: STATE_WIDTH];
                        end
                        8'd2: begin
                            v_literals_cache[2*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 2*LITERAL_WIDTH];
                            v_states_cache[2*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 2*STATE_WIDTH];
                        end
                        8'd3: begin
                            v_literals_cache[3*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 3*LITERAL_WIDTH];
                            v_states_cache[3*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 3*STATE_WIDTH];
                        end
                        8'd4: begin
                            v_literals_cache[4*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 4*LITERAL_WIDTH];
                            v_states_cache[4*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 4*STATE_WIDTH];
                        end
                        8'd5: begin
                            v_literals_cache[5*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 5*LITERAL_WIDTH];
                            v_states_cache[5*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 5*STATE_WIDTH];
                        end
                        8'd6: begin
                            v_literals_cache[6*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 6*LITERAL_WIDTH];
                            v_states_cache[6*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 6*STATE_WIDTH];
                        end
                        8'd7: begin
                            v_literals_cache[7*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 7*LITERAL_WIDTH];
                            v_states_cache[7*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 7*STATE_WIDTH];
                        end
                        8'd8: begin
                            v_literals_cache[8*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 8*LITERAL_WIDTH];
                            v_states_cache[8*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 8*STATE_WIDTH];
                        end
                        8'd9: begin
                            v_literals_cache[9*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 9*LITERAL_WIDTH];
                            v_states_cache[9*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 9*STATE_WIDTH];
                        end
                        8'd10: begin
                            v_literals_cache[10*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 10*LITERAL_WIDTH];
                            v_states_cache[10*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 10*STATE_WIDTH];
                        end
                        8'd11: begin
                            v_literals_cache[11*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 11*LITERAL_WIDTH];
                            v_states_cache[11*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 11*STATE_WIDTH];
                        end
                        8'd12: begin
                            v_literals_cache[12*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 12*LITERAL_WIDTH];
                            v_states_cache[12*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 12*STATE_WIDTH];
                        end
                        8'd13: begin
                            v_literals_cache[13*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 13*LITERAL_WIDTH];
                            v_states_cache[13*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 13*STATE_WIDTH]; 
                        end
                        8'd14: begin
                            v_literals_cache[14*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 14*LITERAL_WIDTH];
                            v_states_cache[14*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 14*STATE_WIDTH]; 
                        end
                        8'd15: begin
                            v_literals_cache[15*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 15*LITERAL_WIDTH];
                            v_states_cache[15*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 15*STATE_WIDTH];
                        end
                        8'd16: begin
                            v_literals_cache[16*LITERAL_WIDTH - 1 : 0] <=  literals_block[(copy_addr % (2*DATA_WIDTH))*LITERAL_WIDTH +: 16*LITERAL_WIDTH];
                            v_states_cache[16*STATE_WIDTH - 1 : 0] <= states_block[(copy_addr % (2*DATA_WIDTH))*STATE_WIDTH +: 16*STATE_WIDTH];
                        end
                        default:;
                    endcase
                    
                    //��ȡд��block�����ݣ��͸���write_back_addr���ɣ���ָ�벻ǡ���ڿ�ͷ����write_back_addr��before_ptr_state_indexЧ��һ�£�����ָ�뼴��ﵽ���16������д��Ҳ�����ָ�룬��Ϊָ�����ֻ��16��
                    if(write_back_addr[4] == 0) begin      
                        tmp_states_block <= {states_from_bram1, states_from_bram0};	//1,0
                        tmp_literals_block <= {literals_from_bram1, literals_from_bram0};	// �ַ����ݿ黺��(��У��ɹ����д)
                    end
                    else begin
                        tmp_states_block <= {states_from_bram0, states_from_bram1};	//0,1
                        tmp_literals_block <= {literals_from_bram0, literals_from_bram1};
                    end
                    
                    if(before_ptr_state_index[4] == 0)     //ָ��ǰһ���ַ���Ӧ״̬��ȡ
                        before_ptr_state_to_v   <= states_from_bram0[(before_ptr_state_index % DATA_WIDTH)*STATE_WIDTH +: STATE_WIDTH];	//�����verification
                    else                          
                        before_ptr_state_to_v   <= states_from_bram1[(before_ptr_state_index % DATA_WIDTH)*STATE_WIDTH +: STATE_WIDTH];
                    
                    v_enable <= 1; // ʹ��У��
                    test <= before_ptr_state_index % DATA_WIDTH;
                end
                
                C_CALCUATE_ADDRESS: begin	// ����У��Ŀ���ַ
                    // ����У��Ŀ���ַ
                    write_back_addr <= ptr_from_v[38: 24];
                    l_index       <= ptr_from_v[INDEX_WIDTH + 24 - 1 : 24];
                    v_literals_cache <= 0;    //���ݹ���
                    v_states_cache <= 0;
                end
                
                C_WAIT_FULL_BRAM: begin
                    // �ȴ�BRAM��ȫд��(����У��)
                    
                end
                
                C_FULL_BRAM: begin
                    // ׼����RAM��ȡ����(����У��)
                    v2_literal_enable_bram0 <= 1;
                    v2_literal_enable_bram1 <= 1;
                    v2_state_enable_bram0 <= 1;
                    v2_state_enable_bram1 <= 1;
                    
                    if(write_back_addr[4] == 0) begin
                        // ͬһ���ȡ
                        v2_literal_bram0_addr <= write_back_addr[14:5];
                        v2_state_bram0_addr   <= write_back_addr[14:5];
                        v2_literal_bram1_addr <= write_back_addr[14:5];
                        v2_state_bram1_addr   <= write_back_addr[14:5];
                    end
                    else begin
                        // ��ͬ���ȡ
                        v2_literal_bram0_addr <= write_back_addr[14:5] + 1;
                        v2_state_bram0_addr   <= write_back_addr[14:5] + 1;                        
                        v2_literal_bram1_addr <= write_back_addr[14:5];
                        v2_state_bram1_addr   <= write_back_addr[14:5];

                    end 
                end
                
                C_WAIT: begin
                    // �ȴ�״̬(����У��)
                    v2_literal_enable_bram0 <= 0;
                    v2_literal_enable_bram1 <= 0;
                    v2_state_enable_bram0 <= 0;
                    v2_state_enable_bram1 <= 0;
                end
                
                C_RECIEVE_DATA: begin
                    // ���մ�RAM��ȡ������(����У��)
                    if(write_back_addr[4] == 0)begin
                        v_literals_cache <= {literals_from_bram1, literals_from_bram0};
                        v_states_cache <= {states_from_bram1, states_from_bram0};
                        tmp_literals_block <= {literals_from_bram1, literals_from_bram0};
                        tmp_states_block <= {states_from_bram1, states_from_bram0};
                    end
                    else begin
                        v_literals_cache <= {literals_from_bram0, literals_from_bram1};
                        v_states_cache <= {states_from_bram0, states_from_bram1};
                        tmp_literals_block <= {literals_from_bram0, literals_from_bram1};
                        tmp_states_block <= {states_from_bram0, states_from_bram1};
                    end
                    v_enable <= 1;
                end

                default: current_state <= IDLE;
            endcase
        end
    end

    // =============================================
    // ״̬��ת���߼�
    // =============================================
    /**
     * ״̬��ת���߼���
     * ���ݵ�ǰ״̬�������źž�����һ״̬
     */
    always @(*) begin
        // Ĭ�ϱ��ֵ�ǰ״̬
        next_state = current_state;
        
        // ״̬ת���߼�
        case (current_state)
            IDLE: begin
                if(v_ptr_valid && v_continue) begin
                    next_state = C_CALCUATE_ADDRESS;	// ����У��Ŀ���ַ
                end
                else if(v_ptr_valid) begin
                    next_state = V_CALCUATE_ADDRESS;	//����Դ��ַ
                end
            end

            
            V_CALCUATE_ADDRESS: begin
                if(((ptr_from_v[INDEX_WIDTH + 24 - 1 : 24] - ptr_from_v[15:0] + ptr_from_v[23:16]) / DATA_WIDTH) < lit_and_st_data_write_cnt) begin    //�ж�ָ����Ҫ�������Ƿ��Ѿ�д��BRAM��
                    next_state = FULL_BRAM;        
                end
                else begin
                    next_state = WAIT_FULL_BRAM;
                end
            end
            
            WAIT_FULL_BRAM: begin
                if(((ptr_from_v[INDEX_WIDTH + 24 - 1 : 24] - ptr_from_v[15:0] + ptr_from_v[23:16]) / DATA_WIDTH) < lit_and_st_data_write_cnt) begin
                    next_state = FULL_BRAM;
                end
            end
            
            FULL_BRAM: begin
                if(lit_and_st_data_write_cnt * 16 >= l_index + 5'd16)    //��ʾ���ݶ�ȡ�ɹ�
                    next_state = WAIT;
            end
            
            WAIT: begin
                next_state = RECIEVE_DATA;
            end
            
            RECIEVE_DATA: begin
                next_state = COPY_DATA;
            end
            
            COPY_DATA: begin
                next_state = IDLE;
            end
            
            C_CALCUATE_ADDRESS: begin
                if((ptr_from_v[INDEX_WIDTH + 24 - 1 : 24] / DATA_WIDTH) < lit_and_st_data_write_cnt + 1) begin     //У���������ڵ�������������д��
                    next_state = C_FULL_BRAM;
                end
                else begin
                    next_state = C_WAIT_FULL_BRAM;
                end
            end
            
            C_WAIT_FULL_BRAM: begin   //У���������ڵ�����������δд�룬�ȴ�д��
                if((ptr_from_v[INDEX_WIDTH + 24 - 1 : 24] / DATA_WIDTH) < lit_and_st_data_write_cnt + 1) begin
                    next_state = C_FULL_BRAM;
                end
            end
            
            C_FULL_BRAM: begin
                next_state = C_WAIT;
            end
            
            C_WAIT: begin
                next_state = C_RECIEVE_DATA;
            end
            
            C_RECIEVE_DATA: begin
                next_state = IDLE;
            end
            
            default: next_state = IDLE;
        endcase

end


    // ���ȼ��ٲ��߼�
    always @(*) begin
        // Ĭ��ֵ
        if (!rst_n) begin
            v_literal_enable_bram0 = 0;
            v_literal_enable_bram1 = 0;
            v_literal_bram0_we     = 0;
            v_literal_bram1_we     = 0;
            v_literal_bram0_addr   = 0; 
            v_literal_bram1_addr   = 0;
    
            v_state_enable_bram0 = 0;
            v_state_enable_bram1 = 0;
            v_state_bram0_we     = 0;
            v_state_bram1_we     = 0;
            v_state_bram0_addr   = 0; 
            v_state_bram1_addr   = 0;
    
            v_cp_state_enable_bram0 = 0;
            v_cp_state_enable_bram1 = 0;
            v_cp_state_bram0_we     = 0;
            v_cp_state_bram1_we     = 0;
            v_cp_state_bram0_addr   = 0; 
            v_cp_state_bram1_addr   = 0;
        end
        
        // ���ȼ��ٲ�
        if (flag2) begin
            // ����ģ��1�Ŀ����ź�
            v_literal_enable_bram0 = v1_literal_enable_bram0;
            v_literal_enable_bram1 = v1_literal_enable_bram1;
            v_literal_bram0_we     = v1_literal_bram0_we;
            v_literal_bram1_we     = v1_literal_bram1_we;
            v_literal_bram0_addr   = v1_literal_bram0_addr; 
            v_literal_bram1_addr   = v1_literal_bram1_addr;

            v_state_enable_bram0 = v1_state_enable_bram0;
            v_state_enable_bram1 = v1_state_enable_bram1;
            v_state_bram0_we     = v1_state_bram0_we;
            v_state_bram1_we     = v1_state_bram1_we;
            v_state_bram0_addr   = v1_state_bram0_addr; 
            v_state_bram1_addr   = v1_state_bram1_addr;

            v_cp_state_enable_bram0 = v1_cp_state_enable_bram0;
            v_cp_state_enable_bram1 = v1_cp_state_enable_bram1;
            v_cp_state_bram0_we     = v1_cp_state_bram0_we;
            v_cp_state_bram1_we     = v1_cp_state_bram1_we;
            v_cp_state_bram0_addr   = v1_cp_state_bram0_addr; 
            v_cp_state_bram1_addr   = v1_cp_state_bram1_addr; 
        end
        else begin
            // ����ģ��2�Ŀ����ź�
            v_literal_enable_bram0 = v2_literal_enable_bram0;
            v_literal_enable_bram1 = v2_literal_enable_bram1;
            v_literal_bram0_we     = v2_literal_bram0_we;
            v_literal_bram1_we     = v2_literal_bram1_we;
            v_literal_bram0_addr   = v2_literal_bram0_addr; 
            v_literal_bram1_addr   = v2_literal_bram1_addr;

            v_state_enable_bram0 = v2_state_enable_bram0;
            v_state_enable_bram1 = v2_state_enable_bram1;
            v_state_bram0_we     = v2_state_bram0_we;
            v_state_bram1_we     = v2_state_bram1_we;
            v_state_bram0_addr   = v2_state_bram0_addr; 
            v_state_bram1_addr   = v2_state_bram1_addr;

            v_cp_state_enable_bram0 = v2_cp_state_enable_bram0;
            v_cp_state_enable_bram1 = v2_cp_state_enable_bram1;
            v_cp_state_bram0_we     = v2_cp_state_bram0_we;
            v_cp_state_bram1_we     = v2_cp_state_bram1_we;
            v_cp_state_bram0_addr   = v2_cp_state_bram0_addr; 
            v_cp_state_bram1_addr   = v2_cp_state_bram1_addr;
        end
    end



    // =============================================
    // BRAMʵ����
    // =============================================
    /* �ַ�BRAM0ʵ���� */
    literals_bram lb0 (
      .clka(clk),    // �˿�Aʱ��
      .ena(s_literal_enable_bram0),      // �˿�Aʹ��
      .wea(s_literal_bram0_we),      // �˿�Aдʹ��
      .addra(s_literal_bram0_addr),  // �˿�A��ַ
      .dina(s_literals_to_bram0),    // �˿�Aд������
      .douta(s_literals_from_bram0),  // �˿�A��������(��ʹ��)
      .clkb(clk),    // �˿�Bʱ��
      .enb(v_literal_enable_bram0),      // �˿�Bʹ��
      .web(v_literal_bram0_we),      // �˿�Bдʹ��
      .addrb(v_literal_bram0_addr),  // �˿�B��ַ
      .dinb(v_literals_to_bram0),    // �˿�Bд������
      .doutb(literals_from_bram0)    // �˿�B��������
    );

    /* �ַ�BRAM1ʵ���� */
    literals_bram lb1 (
      .clka(clk),
      .ena(s_literal_enable_bram1),
      .wea(s_literal_bram1_we),
      .addra(s_literal_bram1_addr),
      .dina(s_literals_to_bram1),
      .douta(s_literals_from_bram1),
      .clkb(clk),
      .enb(v_literal_enable_bram1),
      .web(v_literal_bram1_we),
      .addrb(v_literal_bram1_addr),
      .dinb(v_literals_to_bram1),
      .doutb(literals_from_bram1)
    );

    /* ״̬BRAM0ʵ���� */
    states_bram sb0 (
      .clka(clk),
      .ena(s_state_enable_bram0),
      .wea(s_state_bram0_we),
      .addra(s_state_bram0_addr),
      .dina(s_states_to_bram0),
      .douta(s_states_from_bram0),
      .clkb(clk),
      .enb(v_state_enable_bram0),
      .web(v_state_bram0_we),
      .addrb(v_state_bram0_addr),
      .dinb(v_states_to_bram0),
      .doutb(states_from_bram0)
    );

    /* ״̬BRAM1ʵ���� */
    states_bram sb1 (
      .clka(clk),
      .ena(s_state_enable_bram1),
      .wea(s_state_bram1_we),
      .addra(s_state_bram1_addr),
      .dina(s_states_to_bram1),
      .douta(s_states_from_bram1),
      .clkb(clk),
      .enb(v_state_enable_bram1),
      .web(v_state_bram1_we),
      .addrb(v_state_bram1_addr),
      .dinb(v_states_to_bram1),
      .doutb(states_from_bram1)
    );

    /* ����״̬BRAM0ʵ���� */
    (* DONT_TOUCH = "TRUE" *)
    cp_state_bram sb_cp0 (
      .clka(clk),
      .ena(s_cp_state_enable_bram0),
      .wea(s_cp_state_bram0_we),
      .addra(s_cp_state_bram0_addr),
      .dina(s_cp_states_to_bram0),
      .douta(s_cp_states_from_bram0),
      .clkb(clk),
      .enb(v_cp_state_enable_bram0),
      .web(v_cp_state_bram0_we),
      .addrb(v_cp_state_bram0_addr),
      .dinb(v_cp_states_to_bram0),
      .doutb(cp_states_from_bram0)
    );

    /* ����״̬BRAM1ʵ���� */
    (* DONT_TOUCH = "TRUE" *)
    cp_state_bram sb_cp1 (
      .clka(clk),
      .ena(s_cp_state_enable_bram1),
      .wea(s_cp_state_bram1_we),
      .addra(s_cp_state_bram1_addr),
      .dina(s_cp_states_to_bram1),
      .douta(s_cp_states_from_bram1),
      .clkb(clk),
      .enb(v_cp_state_enable_bram1),
      .web(v_cp_state_bram1_we),
      .addrb(v_cp_state_bram1_addr),
      .dinb(v_cp_states_to_bram1),
      .doutb(cp_states_from_bram1)
    );

endmodule