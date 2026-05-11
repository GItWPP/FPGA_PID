//2025.12.27
//////////增加IIR低通滤波器/////////

`timescale 1ns / 1ps

module FES_ERROR 
#(
    parameter IIR_SHIFT = 4    // 1/16 低通滤波系数
)
(
    input                       sys_clk,
    input                       sys_rst_n,

    // from adc_driver
    input                       conv_in,
    input                       conv_done_in,

    input  signed [15:0]        A,
    input  signed [15:0]        B,
    input  signed [15:0]        C,
    input  signed [15:0]        D,

    input  signed [15:0]        TARGRT,
	
	//to pid
	output reg 					servo_start_out,
	output wire					SPI_START,
	output reg					ERR_DATA_VAL,
    output reg signed [15:0]    ERROR
);

    // 中间信号
    reg signed [17:0] FES_RAW;     // 原始 FES
    reg signed [17:0] FES_FILT;    // 滤波后的 FES

    reg signed [17:0] diff;        // x - y
	
	reg 			  adc_data_val;
	reg 			  adc_data_val_reg;
	reg 			  adc_data_val_reg1;
	reg 			  adc_data_val_reg2;

    // adc数据有效信号
	always @(posedge sys_clk or negedge sys_rst_n) begin
		if(!sys_rst_n)begin
			adc_data_val  <= 1'b0;
		end else if((conv_in == 1'b0) && (conv_done_in == 1'b1))begin
			adc_data_val  <= 1'b1;
		end else begin
			adc_data_val  <= 1'b0;
		end
    end
	
	always @(posedge sys_clk or negedge sys_rst_n) begin
		if(!sys_rst_n)begin
			adc_data_val_reg  <= 1'b0;
		end else if(adc_data_val == 1'b1)begin
			adc_data_val_reg  <= 1'b1;
		end else begin
			adc_data_val_reg  <= 1'b0;
		end
    end
	
	always @(posedge sys_clk or negedge sys_rst_n) begin
		if(!sys_rst_n)begin
			adc_data_val_reg1  <= 1'b0;
		end else if(adc_data_val_reg == 1'b1)begin
			adc_data_val_reg1  <= 1'b1;
		end else begin
			adc_data_val_reg1  <= 1'b0;
		end
    end
	
	always @(posedge sys_clk or negedge sys_rst_n) begin
		if(!sys_rst_n)begin
			adc_data_val_reg2  <= 1'b0;
		end else if(adc_data_val_reg1 == 1'b1)begin
			adc_data_val_reg2  <= 1'b1;
		end else begin
			adc_data_val_reg2  <= 1'b0;
		end
    end

    //原始 FES 计算
	always @(posedge sys_clk or negedge sys_rst_n) begin
		if(!sys_rst_n)begin
			FES_RAW  <= 18'sd0;
		end else if(adc_data_val == 1'b1)begin
			FES_RAW <= (A + C) - (B + D);
		end
    end

    // 时序逻辑：一阶IIR低通滤波器
    // y[n] = y[n-1] + (x[n] - y[n-1]) >> IIR_SHIFT
	// α = 1 / 2^IIR_SHIFT
	// y[n] = (1 - α) · y[n-1] + α · x[n]
	always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
			diff <= 18'sd0;
        end else if (adc_data_val_reg == 1'b1)begin
            diff     <= FES_RAW - FES_FILT;
        end
    end
	
	always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
			FES_FILT <= 18'sd0;
        end else if (adc_data_val_reg1 == 1'b1)begin
            FES_FILT <= FES_FILT + (diff >>> IIR_SHIFT);
        end
    end
	
    // ERROR 计算
    always @(posedge sys_clk or negedge sys_rst_n) begin
		if(!sys_rst_n)begin
			ERROR  <= 16'sd0;
		end else if(adc_data_val_reg2 == 1'b1)begin
			ERROR <= TARGRT - FES_FILT[15:0];
		end 
    end
	
	always @(posedge sys_clk or negedge sys_rst_n) begin
		if(!sys_rst_n)begin
			ERR_DATA_VAL  <= 1'b0;
		end else if(adc_data_val_reg2 == 1'b1)begin
			ERR_DATA_VAL  <= 1'b1;
		end else begin
			ERR_DATA_VAL  <= 1'b0;
		end
    end
	
	//servo start & spi_start
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            servo_start_out <= 1'b0;
        else if (FES_RAW != 16'sd0)
            servo_start_out <= 1'b1;
        else
            servo_start_out <= servo_start_out;
    end

    assign SPI_START = servo_start_out;

endmodule



//module FES_ERROR 
//(
//    input                       sys_clk,
//    input                       sys_rst_n,

//    // from adc_driver
//    input                       conv_in,
//    input                       conv_done_in,

//    input  signed [15:0]        A,
//    input  signed [15:0]        B,
//    input  signed [15:0]        C,
//    input  signed [15:0]        D,

//    input  signed [15:0]        TARGRT,
	
//	//to pid
//	output reg					ERR_DATA_VAL,
//    output reg signed [15:0]    ERROR
//);

//    // 中间信号
//    reg signed [15:0] FES_RAW;     // 原始 FES
	
//	reg 			  adc_data_val;
//	reg 			  adc_data_val_reg;

//    // adc数据有效信号
//	always @(posedge sys_clk or negedge sys_rst_n) begin
//		if(!sys_rst_n)begin
//			adc_data_val  <= 1'b0;
//		end else if((conv_in == 1'b0) && (conv_done_in == 1'b1))begin
//			adc_data_val  <= 1'b1;
//		end else begin
//			adc_data_val  <= 1'b0;
//		end
//    end
	
//	always @(posedge sys_clk or negedge sys_rst_n) begin
//		if(!sys_rst_n)begin
//			adc_data_val_reg  <= 1'b0;
//		end else if(adc_data_val == 1'b1)begin
//			adc_data_val_reg  <= 1'b1;
//		end else begin
//			adc_data_val_reg  <= 1'b0;
//		end
//    end

//    //原始 FES 计算
//	always @(posedge sys_clk or negedge sys_rst_n) begin
//		if(!sys_rst_n)begin
//			FES_RAW  <= 16'sd0;
//		end else if(adc_data_val == 1'b1)begin
//			FES_RAW <= (A + C) - (B + D);
//		end
//    end
	
//    // ERROR 计算
//    always @(posedge sys_clk or negedge sys_rst_n) begin
//		if(!sys_rst_n)begin
//			ERROR  <= 16'sd0;
//		end else if(adc_data_val_reg == 1'b1)begin
//			ERROR <= TARGRT - FES_RAW;			
//		end 
//    end
	
//	always @(posedge sys_clk or negedge sys_rst_n) begin
//		if(!sys_rst_n)begin
//			ERR_DATA_VAL  <= 1'b0;
//		end else if(adc_data_val_reg == 1'b1)begin
//			ERR_DATA_VAL  <= 1'b1;
//		end else begin
//			ERR_DATA_VAL  <= 1'b0;
//		end
//    end

//endmodule



