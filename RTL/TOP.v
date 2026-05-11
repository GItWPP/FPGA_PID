module TOP
(
    input wire           		sys_clk  	,  //系统时钟
    input wire           		sys_rst_n	,  //系统复位
	
	//from pc
    input wire           		key_val     ,  //数据接收
	
	//from adc
	input	wire				busy		,  //ADC输出的转换状态信号（高电平表示ADC正在转换 ?
	input	wire		[15:0]	adc_data	,  //ADC输出 ?16位转换数 ?
	
	//to adc
	output	wire		[2:0]	os_o		,  //过采样设置，固定 ?0（不过采样）
	output	wire				cs_o		,  //片 ? 信号，与rd_o相连（并行模式）
	output	wire				rd_o		,  //读取控制信号（低电平有效，用于读取ADC数据 ?
	output	wire				reset_o		,  //复位ADC的信 ?
	output	wire				convst_o	,  //转换启动信号（低电平启动转换 ?

    output  wire                uart_tx     ,
    output  wire                SPI_SCLK    ,
    output  wire                SPI_CS1     ,
	output  wire                SPI_CS2     ,
    output  wire                SPI_MOSI 	
);
  

//from cmd_ctrl to adc_driver
wire			 begin_			;
wire	 [31:0]	 speed_setup	;

//from adc_driver to fes_pid
wire			 conv      	    ;  //转换控制信号
wire			 convst_done_o	;  //转换完成信号，当 ?次完整的8通道转换完成后拉 ?

wire	 [7:0]	 data_flag		;  //8位数据标志，每位分别对应 ?个 ? 道的数据就 ?
wire     [15:0]  data_mult_ch	;  //多 ? 道复用的数据输出（在读取每个 ? 道时，将adc_data的 ? 存入）
wire     [15:0]  data_ch1		;  //通道1数据
wire     [15:0]  data_ch2		;  //通道2数据
wire     [15:0]  data_ch3		;  //通道3数据
wire     [15:0]  data_ch4		;  //通道4数据
wire     [15:0]  data_ch5		;  //通道5数据
wire     [15:0]  data_ch6		;  //通道6数据
wire     [15:0]  data_ch7		;  //通道7数据
wire     [15:0]  data_ch8		;  //通道8数据

wire  signed [15:0]	ERR_			;
wire         [15:0]	pid_o           ;
wire				ERR_FLAG		;
wire				star_servo		;

wire  signed [15:0]	P				;
wire  signed [15:0]	I				;
wire  signed [15:0]	D				;

wire				spi_send_data_val;
wire				spi_start_in;

reg		 	 [15:0] fes_err_reg;

//
always@(posedge sys_clk or negedge sys_rst_n)begin
	if(!sys_rst_n)
		fes_err_reg <= 16'd0;
	else
		fes_err_reg <= ERR_ + 16'd32768;
end


ADC_CTRL    ADC_CTRL_INST
(
    .sys_clk     (sys_clk  )	,  //系统时钟
    .sys_rst_n   (sys_rst_n)	,  //系统复位
    
    .key_in      (key_val)      ,  //标志信号
    
	//to adc_driver
	.adc_begin	 (begin_)       ,
	.speed_set	 (speed_setup)   //速度控制输出
);


ADC_DRIVER    ADC_DRIVER_INST
(
	//SYSTEM
	.sys_clk				(sys_clk  )	 	,  //系统时钟
	.sys_rst_n				(sys_rst_n)  	,  //系统复位
	
	.begin_in				(begin_)	 	,  // ?始信号，用于启动ADC采集过程
	
	//from cmd_ctrl
	.speed_set				(speed_setup)	,  //采集速度设置
	
	//from adc
	.busy					(busy	)	   	,  //ADC输出的转换状态信号（高电平表示ADC正在转换 ?
	.adc_data				(adc_data)	   	,  //ADC输出 ?16位转换数 ?
	
	//to fes_pid
	.conv      	    		(conv      	  )	,  //转换控制信号
	.convst_done_o			(convst_done_o)	,  //转换完成信号，当 ?次完整的8通道转换完成后拉 ?

	.data_flag				(data_flag	)	,  //8位数据标志，每位分别对应 ?个 ? 道的数据就 ?
	.data_mult_ch			(data_mult_ch)	, //多 ? 道复用的数据输出（在读取每个 ? 道时，将adc_data的 ? 存入）
	.data_ch1				(data_ch1	)	,  //通道1数据
	.data_ch2				(data_ch2	)	,  //通道2数据
	.data_ch3				(data_ch3	)	,  //通道3数据
	.data_ch4				(data_ch4	)	,  //通道4数据
	.data_ch5				(data_ch5	)	,  //通道5数据
	.data_ch6				(data_ch6	)	,  //通道6数据
	.data_ch7				(data_ch7	)	,  //通道7数据
	.data_ch8				(data_ch8	)	,  //通道8数据
	
	//to adc
	.os_o					(os_o	)		,  //过采样设置，固定 ?0（不过采样）
	.cs_o					(cs_o	)		,  //片 ? 信号，与rd_o相连（并行模式）
	.rd_o					(rd_o	)		,  //读取控制信号（低电平有效，用于读取ADC数据 ?
	.reset_o				(reset_o)		,  //复位ADC的信 ?
	.convst_o				(convst_o)   	   //转换启动信号（低电平启动转换 ?
);

vio vio_debug
(
  .clk(sys_clk),   // input wire clk
  .probe_out0(P),  // output wire [15 : 0] probe_out0
  .probe_out1(I),  // output wire [15 : 0] probe_out1
  .probe_out2(D)   // output wire [15 : 0] probe_out2
);


PID_CTRL    PID_CTRL_INST
(
	.sys_clk			(sys_clk)	,
	.sys_rst_n			(sys_rst_n)	,

	//PID
	.K_P				(P),
	.K_I				(I),
	.K_D				(D),

	//from FES_ERROR
	.ERR_DATA_VAL_IN	(ERR_FLAG),
	.ERROR_IN			(ERR_),
	.SERVO_START		(star_servo),
	
	.PID_DATA_VAL		(spi_send_data_val),
	.PID_OUT		    (pid_o)
);

DAC8830_2_CH	DAC8830_2_CH_INST
(
    .SYS_CLK   (sys_clk   ),
    .SYS_RST   (sys_rst_n ),
	
	.start_in  (spi_start_in),
	.data_start(spi_send_data_val),
	
	.pid_data  (pid_o), // pid数字量输 ?
	.FES_ERR   (fes_err_reg), // 通道2输入
	
    .DC_AC_SEL (1'b0      ), // 0为直流输出，1为交流输 ?
    .SPI_SCLK  (SPI_SCLK  ),
	.SPI_CS1   (SPI_CS1   ),
    .SPI_CS2   (SPI_CS2   ),

    .SPI_MOSI  (SPI_MOSI  )
);

FES_ERROR	
#(
    .IIR_SHIFT(7)    // 1/16 低通滤波系数
)
FES_ERROR_INST
(
	.sys_clk		(sys_clk)		,
	.sys_rst_n	    (sys_rst_n)		,
    
	.conv_in	 	(conv)			,
	.conv_done_in	(convst_done_o)	,
    
    .A				(data_ch1)		,
    .B				(data_ch2)		,
    .C				(data_ch3)		,
    .D				(data_ch4)		,
	.TARGRT			(-16'sd15073)   ,             //-16'sd10485
	
	//to pid
	.servo_start_out(star_servo)	,
	.SPI_START		(spi_start_in)	,
	.ERR_DATA_VAL	(ERR_FLAG)		,
	.ERROR			(ERR_)
); 


ERROR_UART_TX #
(
    .CLK_FREQ (50_000_000),
    .BAUD_RATE(921600)  //921600
)
u_error_uart_tx
(
    .sys_clk     (sys_clk),
    .sys_rst_n   (sys_rst_n),
    .ERR_DATA_VAL(ERR_FLAG),
    .ERROR       (ERR_),
    .uart_txd    (uart_tx),
    .tx_busy     ()
);

endmodule
