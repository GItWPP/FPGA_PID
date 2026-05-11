`timescale 1ns / 1ps

module TB_TOP
(
	input		wire			sys_clk		,
	input		wire			sys_rst_n	,

	//from adc_driver
	input						conv_i		,
	input						conv_done_i ,
	
    input 		signed 	[15:0]  CH1			,
    input 		signed 	[15:0]  CH2			,
    input 		signed 	[15:0]  CH3			,
    input 		signed 	[15:0]  CH4			,
	input		signed  [15:0]	target_in	,
	
    output  wire                SPI_SCLK    ,
    output  wire                SPI_CS1     ,
    output  wire                SPI_CS2     ,
    output  wire                SPI_MOSI    	
);

//from fes to pid_ctrl
wire				ERR_FLAG;
wire signed [15:0] 	ERR_;

//from pid to err_stable
wire				star_servo;
wire 		[15:0]	pid_o;	

wire				spi_send_data_val;
wire				spi_start_in;

reg		 	 [15:0] fes_err_reg;	

always@(posedge sys_clk or negedge sys_rst_n)begin
	if(!sys_rst_n)
		fes_err_reg <= 16'd0;
	else
		fes_err_reg <= ERR_ + 16'd32768;
end

FES_ERROR	FES_ERROR_INST
(
	.sys_clk		(sys_clk)		,
	.sys_rst_n	    (sys_rst_n)		,
    
	.conv_in	 	(conv_i)		,
	.conv_done_in	(conv_done_i)	,
    
    .A				(CH1)			,
    .B				(CH2)			,
    .C				(CH3)			,
    .D				(CH4)			,
	.TARGRT			(target_in)		,
	
	.servo_start_out(star_servo)	,
	.SPI_START		(spi_start_in)	,
	
	.ERR_DATA_VAL	(ERR_FLAG)		,
	.ERROR			(ERR_)
);

PID_CTRL    PID_CTRL_INST
(
	.sys_clk			(sys_clk)	,
	.sys_rst_n			(sys_rst_n)	,

	//from FES_ERROR
	.ERR_DATA_VAL_IN	(ERR_FLAG)	,
	.ERROR_IN			(ERR_)		,
	.SERVO_START		(star_servo),
	
	//PID
	.K_P				(128),
	.K_I				(360),
	.K_D				(0),
	
	.PID_DATA_VAL		(spi_send_data_val),
	.PID_OUT		    (pid_o)
	
);

DAC8830_2_CH	DAC8830_2_CH_INST
(
    .SYS_CLK   (sys_clk   ),
    .SYS_RST   (sys_rst_n ),
	
	.start_in  (spi_start_in),
	.data_start(spi_send_data_val),
	
	.pid_data  (pid_o), // pid数字量输�?
	.FES_ERR   (fes_err_reg), // 通道2输入
	
    .DC_AC_SEL (1'b0      ), // 0为直流输出，1为交流输�?
    .SPI_SCLK  (SPI_SCLK  ),
	.SPI_CS1   (SPI_CS1   ),
    .SPI_CS2   (SPI_CS2   ),

    .SPI_MOSI  (SPI_MOSI  )
);

endmodule




