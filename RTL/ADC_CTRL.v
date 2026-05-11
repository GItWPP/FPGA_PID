module ADC_CTRL
(
    input wire           sys_clk     	,  //系统时钟
    input wire           sys_rst_n   	,  //系统复位
    
    input wire           key_in         ,  //标志信号
	
	//to adc_driver
	output reg			 adc_begin		,
	output reg	 [31:0]	 speed_set		   //速度控制输出
);

localparam 		CNT_MAX = 20'd999_999;

reg     [19:0]  cnt_20ms;  
reg 			key_flag;

//cnt_20ms:如果时钟的上升沿检测到外部按键输入的值为低电平时，计数器开始计数 
always@(posedge sys_clk or negedge sys_rst_n)begin 
    if(sys_rst_n == 1'b0) 
        cnt_20ms <= 20'b0; 
    else if(key_in == 1'b1) 
        cnt_20ms <= 20'b0; 
    else if(cnt_20ms == CNT_MAX && key_in == 1'b0) 
        cnt_20ms <= cnt_20ms; 
    else 
        cnt_20ms <= cnt_20ms + 1'b1; 

end
//key_flag:当计数满20ms后产生按键有效标志位 
//且key_flag在999_999时拉高,维持一个时钟的高电平 
always@(posedge sys_clk or negedge sys_rst_n)begin  
    if(sys_rst_n == 1'b0) 
        key_flag <= 1'b0; 
    else if(cnt_20ms == CNT_MAX - 1'b1) 
        key_flag <= 1'b1; 
    else 
        key_flag <= key_flag;
end

always@(posedge sys_clk or negedge sys_rst_n)
    if(sys_rst_n == 1'b0)begin
		adc_begin <= 1'b0;
        speed_set <= 32'd0;
    end else if(key_flag == 1'b1)begin
		adc_begin <= 1'b1;
		speed_set <= 32'd2499; 
    end 
endmodule
