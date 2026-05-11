module DAC8830_2_CH
(
    input   wire          		 SYS_CLK    , 
    input   wire          		 SYS_RST    ,
	
	input   wire		  		 start_in   ,  // 使能电平：高电平有效，低电平禁止所有通道传输
	input	wire		  		 data_start ,  // 触发脉冲：高脉冲到来时启动一次双通道轮询传输
	
	input   wire  		 [15:0]  pid_data   , // 通道1 PID数字量输入
	input   wire signed  [15:0]  FES_ERR    , // 通道2 PID数字量输入
	
    input   wire          		 DC_AC_SEL  , // 0=直流(PID数据)，1=交流(预留，当前仅用PID数据)

    output  wire          		 SPI_SCLK   ,
    output  wire          		 SPI_CS1    , // 通道1片选信号
    output  wire          		 SPI_CS2    , // 通道2片选信号
    output  wire          		 SPI_MOSI
);

// 数字量和输出电压的转换关系：
// (DATA - 32768) * (20 / 65535) , 10V 挡位
// (DATA - 32768) * (10 / 65535) , 5 V 挡位
// 挡位的切换通过跳线帽调节

localparam  cycle_count = (16 * 2) - 1;  // 16位数据传输所需时钟翻转次数
localparam  CH_NUM      = 2'd2;          // 双通道数量

reg         SCLK       ;
reg         CS         ;                // 内部片选寄存器（通道共用）
reg         MOSI       ;
reg [23:0]  delay_cnt  ;
reg [4 :0]  cycle_cnt  ;
reg [1 :0]  ch_sel     ;                // 通道选择寄存器：0=通道1，1=通道2
 
reg [15:0]  SPI_DATA   ;
reg [15:0]  SEND_DATA  ;
reg [1 :0]  STATE      ;
reg [1 :0]  TRANS_STATE;                // 传输状态：0=等待触发，1=通道1传输，2=通道2传输，3=完成

reg         cs_first   ;
reg         cs_second  ;
wire        cs_nege1   ;
wire        cs_nege2   ;

wire        update_data;

reg [15:0]  dac_data1_reg;              // 通道1数据寄存器
reg [15:0]  dac_data2_reg;              // 通道2数据寄存器
reg         trigger_flag;               // 单次传输触发标志，避免脉冲宽度覆盖多次采样

// 1. 双通道数据寄存器：锁存输入数据（实时更新）
always @(posedge SYS_CLK or negedge SYS_RST) begin
    if (!SYS_RST) begin
        dac_data1_reg <= 16'd0;
        dac_data2_reg <= 16'd0;
    end else begin
        dac_data1_reg <= pid_data;
        dac_data2_reg <= FES_ERR;
    end
end

// 2. 触发标志位管理（确保一次脉冲仅触发一次双通道轮询传输）
always @(posedge SYS_CLK or negedge SYS_RST) begin
    if (!SYS_RST) begin
        trigger_flag <= 1'b0;
    end else if (start_in && data_start) begin
        trigger_flag <= 1'b1;           // 检测到触发脉冲，置位标志
    end else if (TRANS_STATE == 2'd3) begin
        trigger_flag <= 1'b0;           // 双通道传输完成，清零标志
    end  
end

// 3. 主状态机：双通道轮询传输（触发一次完成两个通道的依次传输）
always@(posedge SYS_CLK or negedge SYS_RST)
begin
    if(!SYS_RST)begin
        SCLK        <= 1'b0;
        CS          <= 1'b1;
        delay_cnt   <= 24'd0;
        SEND_DATA   <= 16'd0;
        cycle_cnt   <= 5'd0 ;
        STATE       <= 2'd0;
        ch_sel      <= 2'd0;
        TRANS_STATE <= 2'd0;
    end
    else begin
        // 优先判断使能：低电平时强制复位所有状态，禁止传输
        if(!start_in) begin
            STATE       <= 2'd0;
            TRANS_STATE <= 2'd0;
            SCLK        <= 1'b0;
            CS          <= 1'b1;
            delay_cnt   <= 24'd0;
            cycle_cnt   <= 5'd0;
            ch_sel      <= 2'd0;
        end
        else begin
            case(TRANS_STATE)
                2'd0: begin // 等待触发状态：仅触发标志置位时启动双通道传输
                    if(trigger_flag) begin
                        TRANS_STATE <= 2'd1;  // 启动通道1传输
                        ch_sel      <= 2'd0;  // 选中通道1
                    end else begin
                        TRANS_STATE <= 2'd0;
                    end
                end
                2'd1: begin // 通道1传输状态（复用原单通道状态机逻辑）
                    case(STATE)
                        2'd0:begin // 通道1-初始状态
                            SCLK      <= 1'b0;
                            CS        <= 1'b1;
                            SEND_DATA <= 16'd0;
                            cycle_cnt <= 5'd0;
                            delay_cnt <= 24'd0;
                            STATE     <= 2'd1; // 直接进入CS高电平维持状态
                        end
                        2'd1:begin // 通道1-CS高电平维持（≥30ns）
                            SCLK  <= 1'b0;
                            CS    <= 1'b1;           
                            cycle_cnt <= 5'd0;
                            if(delay_cnt >= 24'd2)begin
                                delay_cnt <= 24'd0;
                                STATE <= 2'd2; 
                            end
                            else begin
                                delay_cnt <= delay_cnt + 1'b1;
                                STATE <= 2'd1; 
                            end
                        end
                        2'd2:begin // 通道1-拉低CS，加载数据
                            CS      <= 1'b0;    
                            SCLK    <= 1'b0;
                            if(DC_AC_SEL == 1'b0)begin 
                                SEND_DATA <= dac_data1_reg; // 加载通道1 PID数据
                            end
                            if(delay_cnt >= 24'd2)begin
                                delay_cnt <= 24'd0;
                                STATE <= 2'd3;
                            end
                            else begin
                                delay_cnt <= delay_cnt + 1'b1;
                                STATE   <= 2'd2;
                            end
                        end
                        2'd3:begin // 通道1-产生SCLK传输数据
                            if(cycle_cnt >= cycle_count)begin
                                cycle_cnt <= 5'd0;
                                SCLK <= ~SCLK;
                                STATE     <= 2'd0;          // 通道1传输完成
                                TRANS_STATE <= 2'd2;        // 切换到通道2传输
                                ch_sel      <= 2'd1;        // 选中通道2
                            end
                            else begin
                                cycle_cnt <= cycle_cnt + 1'b1;
                                SCLK <= ~SCLK;
                                STATE   <= 2'd3;
                            end
                        end
                        default: STATE <= 2'd0;
                    endcase
                end
                2'd2: begin // 通道2传输状态（复用原单通道状态机逻辑）
                    case(STATE)
                        2'd0:begin // 通道2-初始状态
                            SCLK      <= 1'b0;
                            CS        <= 1'b1;
                            SEND_DATA <= 16'd0;
                            cycle_cnt <= 5'd0;
                            delay_cnt <= 24'd0;
                            STATE     <= 2'd1; // 直接进入CS高电平维持状态
                        end
                        2'd1:begin // 通道2-CS高电平维持（≥30ns）
                            SCLK  <= 1'b0;
                            CS    <= 1'b1;           
                            cycle_cnt <= 5'd0;
                            if(delay_cnt >= 24'd2)begin
                                delay_cnt <= 24'd0;
                                STATE <= 2'd2; 
                            end
                            else begin
                                delay_cnt <= delay_cnt + 1'b1;
                                STATE <= 2'd1; 
                            end
                        end
                        2'd2:begin // 通道2-拉低CS，加载数据
                            CS      <= 1'b0;    
                            SCLK    <= 1'b0;
                            if(DC_AC_SEL == 1'b0)begin 
                                SEND_DATA <= dac_data2_reg; // 加载通道2 PID数据
                            end
                            if(delay_cnt >= 24'd2)begin
                                delay_cnt <= 24'd0;
                                STATE <= 2'd3;
                            end
                            else begin
                                delay_cnt <= delay_cnt + 1'b1;
                                STATE   <= 2'd2;
                            end
                        end
                        2'd3:begin // 通道2-产生SCLK传输数据
                            if(cycle_cnt >= cycle_count)begin
                                cycle_cnt <= 5'd0;
                                SCLK <= ~SCLK;
                                STATE     <= 2'd0;          // 通道2传输完成
                                TRANS_STATE <= 2'd3;        // 双通道传输完成
                            end
                            else begin
                                cycle_cnt <= cycle_cnt + 1'b1;
                                SCLK <= ~SCLK;
                                STATE   <= 2'd3;
                            end
                        end
                        default: STATE <= 2'd0;
                    endcase
                end
                2'd3: begin // 双通道传输完成状态：返回等待触发状态
                    TRANS_STATE <= 2'd0;
                end
                default: TRANS_STATE <= 2'd0;
            endcase
        end
    end
end

// 4. CS信号打拍处理（亚稳态消除+边沿检测）
always@(posedge SYS_CLK or negedge SYS_RST)
begin
    if(!SYS_RST)begin
      cs_first   <= 1'b0;
      cs_second  <= 1'b0;
    end
    else begin
      cs_first  <= CS;
      cs_second <= cs_first;
    end
end

assign cs_nege1 = (!CS) & cs_first ;    // CS下降沿（拉低瞬间）
assign cs_nege2 = (!cs_first) & cs_second; // CS上升沿（拉高瞬间）
assign update_data = SCLK | cs_nege2;

// 5. SPI数据移位输出（双通道共用移位逻辑，仅片选区分通道）
always@(negedge update_data or negedge SYS_RST or posedge cs_nege1)
begin
    if(!SYS_RST)begin
        MOSI <= 1'b0;
        SPI_DATA <= 16'd0;
    end
    else if(cs_nege1)begin
        MOSI <= 1'b0;
        SPI_DATA <= SEND_DATA; // 加载当前通道的待传输数据
    end
    else begin
        MOSI <= SPI_DATA[15];  // 高位先行输出
        SPI_DATA <= {SPI_DATA[14:0],1'b0}; // 左移一位
    end
end

// 6. 双通道片选信号分配（根据通道选择寄存器切换）
assign SPI_SCLK = SCLK ;
assign SPI_CS1  = (ch_sel == 2'd0) ? CS : 1'b1; // 通道1片选：仅选中时输出CS，否则高电平
assign SPI_CS2  = (ch_sel == 2'd1) ? CS : 1'b1; // 通道2片选：仅选中时输出CS，否则高电平
assign SPI_MOSI = MOSI ;

endmodule