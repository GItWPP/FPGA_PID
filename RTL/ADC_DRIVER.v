module ADC_DRIVER
(
	//SYSTEM
	input	wire			sys_clk			,  //系统时钟
	input	wire			sys_rst_n		,  //系统复位
	
	//from cmd_ctrl
	input	wire			begin_in		,  //开始信号，用于启动ADC采集过程
	input	wire	[31:0]	speed_set		,  //采集速度设置
	
	//from adc
	input	wire			busy			,  //ADC输出的转换状态信号（高电平表示ADC正在转换）
	input	wire	[15:0]	adc_data		,  //ADC输出的16位转换数据
	
	//to fes
	output	reg				conv      	    ,  //转换控制信号
	output	reg				convst_done_o	,  //转换完成信号，当一次完整的8通道转换完成后拉高
	
	output	reg		[7:0]	data_flag		,  //8位数据标志，每位分别对应一个通道的数据就绪
	output  reg     [15:0]  data_mult_ch	,  //多通道复用的数据输出（在读取每个通道时，将adc_data的值存入）
	output  reg     [15:0]  data_ch1		,  //通道1数据
	output  reg     [15:0]  data_ch2		,  //通道2数据
	output  reg     [15:0]  data_ch3		,  //通道3数据
	output  reg     [15:0]  data_ch4		,  //通道4数据
	output  reg     [15:0]  data_ch5		,  //通道5数据
	output  reg     [15:0]  data_ch6		,  //通道6数据
	output  reg     [15:0]  data_ch7		,  //通道7数据
	output  reg     [15:0]  data_ch8		,  //通道8数据
	
	//to adc
	output	wire	[2:0]	os_o			,  //过采样设置，固定为0（不过采样）
	output	wire			cs_o			,  //片选信号，与rd_o相连（并行模式）
	output	reg				rd_o			,  //读取控制信号（低电平有效，用于读取ADC数据）
	output	reg				reset_o			,  //复位ADC的信号
	output	reg				convst_o		   //转换启动信号（低电平启动转换）
);

//使用一个7位寄存器（0~54）的状态机来控制整个ADC数据采集流程
reg    [6:0]    state;
reg    [1:0]	busy_reg;


reg    [32:0]	cnt;

assign    os_o = 3'b0;	//不过采样
assign    cs_o = rd_o;  //cs与rd相连的并行模 ?

//使用两级寄存器同步busy信号，避免亚稳 ? 问 ?
always@(posedge sys_clk)begin
	busy_reg <= {busy_reg[0],busy};
end

always@(posedge sys_clk or negedge sys_rst_n)
	if(sys_rst_n == 1'b0)
		data_flag <= 8'b0;
	else begin
		data_flag[0] <= state == 15;
		data_flag[1] <= state == 20;
		data_flag[2] <= state == 25;
		data_flag[3] <= state == 30;
		data_flag[4] <= state == 35;
		data_flag[5] <= state == 40;
		data_flag[6] <= state == 45;
		data_flag[7] <= state == 50;	
	end

always@(posedge sys_clk or negedge sys_rst_n)begin
	if(sys_rst_n == 1'b0)
		data_mult_ch <= 0;
	else begin
		data_mult_ch <= 
				(	(state == 15)
				||	(state == 20)
				||	(state == 25)
				||	(state == 30)
				||	(state == 35)
				||	(state == 40)
				||	(state == 45)
				||	(state == 50)
				) ? adc_data : data_mult_ch;	
	end
end

//计数器从0计数到speed_set，然后归零并产生一个trig脉冲（高电平）。这个trig用于触发一次新的采集。
always@(posedge sys_clk or negedge sys_rst_n)
	if(sys_rst_n == 1'b0)
		cnt <= 0;
	else if(cnt == speed_set)
		cnt <= 0;
	else
		cnt <= cnt + 1'b1;

wire trig = (cnt == speed_set) ? 1'b1 : 1'b0; //cnt == speed_set trig拉高

always@(posedge sys_clk or negedge sys_rst_n)
	if(sys_rst_n == 1'b0)begin
		state 			<= 	7'b0;
		convst_o 		<= 	1'b1;
		conv			<=  1'b0;
		convst_done_o 	<= 	1'b0;
		data_ch1 		<= 	16'b0;
		data_ch2 		<= 	16'b0;
		data_ch3 		<= 	16'b0;
		data_ch4 		<= 	16'b0;
		data_ch5 		<= 	16'b0;
		data_ch6 		<= 	16'b0;
		data_ch7 		<= 	16'b0;
		data_ch8 		<= 	16'b0;
		rd_o	 		<= 	1'b1;
		reset_o  		<= 	1'b0;
	end
	else begin
		case(state)
			0:
				if(begin_in && trig)begin	//在复位无效时，如果收到开始信号（beign）并且定时计数达到设定值（trig=1），则进入状态5，同时拉低convst_o（启动转换）并保持rd_o为高（不读取）
					state <= 5;
					convst_o <= 0;
					rd_o <= 1;
					convst_done_o <= 0;
					reset_o <= 0;
				end
				else begin
					state <= 0;
					convst_o <= 1;
					rd_o <= 1;
					reset_o <= 0;
					conv <= 1'b1;
				end
					
			1: state <= state + 1'b1;
			2: state <= state + 1'b1;
			3: state <= state + 1'b1;
			4: state <= state + 1'b1;
			5: state <= state + 1'b1;
			6:  begin 
					state <= state + 1'b1;
					convst_o <= 1;
			    end
			7: state <= state + 1'b1;
			8: state <= state + 1'b1;
			9: state <= state + 1'b1;
			10: 
			    if(busy_reg[1])
			        state <= state;
			    else begin 
				    state <= state + 3'd4;
				    rd_o <= 0;
					conv <= 1'b0;
			    end
			11: state <= state + 1'b1;
			12: state <= state + 1'b1;
			13: begin 
					rd_o <= 0; 
					state <= state + 1'b1;
				end
			14: begin 
					state <= state + 1'b1;
				end
			15: begin 
					rd_o <= 1; 
					data_ch1 <= adc_data;
					state <= state + 1'b1;
				end
			16: state <= state + 1'b1;
			17: state <= state + 1'b1;
			18: begin 
					rd_o <= 0; 
					state <= state + 1'b1;
				end
			19: begin 
					state <= state + 1'b1;
				end
			20: begin 
					rd_o <= 1; 
					data_ch2 <= adc_data; 
					state <= state + 1'b1;
				end
			21: state <= state + 1'b1;
			22: state <= state + 1'b1;
			23: begin 
					rd_o <= 0; 
					state <= state + 1'b1;
				end
			24: begin 
					state <= state + 1'b1;
				end
			25: begin 
					rd_o <= 1; 
					data_ch3 <= adc_data; 
					state <= state + 1'b1;
				end		
			26: state <= state + 1'b1;
			27: state <= state + 1'b1;
			28: begin 
					rd_o <= 0; 
					state <= state + 1'b1;
				end
			29: begin 
					state <= state + 1'b1;
				end
			30: begin 
					rd_o <= 1; 
					data_ch4 <= adc_data; 
					state <= state + 1'b1;
				end			
			31: state <= state + 1'b1;
			32: state <= state + 1'b1;
			33: begin 
					rd_o <= 0; 
					state <= state + 1'b1;
				end
			34: begin 
					state <= state + 1'b1;
				end
			35: begin 
					rd_o <= 1; 
					data_ch5 <=  adc_data; 
					state <= state + 1'b1;
				end
			36: state <= state + 1'b1;
			37: state <= state + 1'b1;
			38: begin 
					rd_o <= 0; 
					state <= state + 1'b1;
				end
			39: begin 
					state <= state + 1'b1;
				end
			40: begin 
					rd_o <= 1; 
					data_ch6 <= adc_data; 
					state <= state + 1'b1;
				end
			41: state <= state + 1'b1;
			42: state <= state + 1'b1;
			43: begin 
					rd_o <= 0; 
					state <= state + 1'b1;
				end
			44: begin 
					state <= state + 1'b1;
				end
			45: begin 
					rd_o <= 1; 
					data_ch7 <= adc_data; 
					state <= state + 1'b1;
				end
			46: state <= state + 1'b1;
			47: state <= state + 1'b1;
			48: begin 
					rd_o <= 0; 
					state <= state + 1'b1;
				end
			49: begin 
					state <= state + 1'b1;
				end
			50: begin 
					rd_o <= 1; 
					data_ch8 <= adc_data; 
					state <= state + 1'b1;
				end
			51: begin 
					state <= state + 1'b1; 
					reset_o <= 1;
				end
			52: begin 
					state <= state + 1'b1; 
				end
			53: begin 
					state <= state + 1'b1; 
					convst_done_o <= 1;
				end
			54: begin 
					state <= 0;
					reset_o <= 0; 
					convst_done_o <= 0; 
				end
			default:
				begin
					state <= 0;
					convst_o <= 1;
					convst_done_o <= 0;
					data_ch1 <= 0;
					data_ch2 <= 0;
					data_ch3 <= 0;
					data_ch4 <= 0;
					data_ch5 <= 0;
					data_ch6 <= 0;
					data_ch7 <= 0;
					data_ch8 <= 0;
					rd_o <= 1;
					reset_o <= 0;
				end
		endcase
	end




endmodule
