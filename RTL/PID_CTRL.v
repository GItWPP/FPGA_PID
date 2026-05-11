//位置式PID
`timescale 1ns / 1ps

module PID_CTRL 
(
    input  wire                sys_clk,
    input  wire                sys_rst_n,

    // pid参数
    input  wire signed [15:0]  K_P,
    input  wire signed [15:0]  K_I,
    input  wire signed [15:0]  K_D,

    // from ADC
    input  wire                ERR_DATA_VAL_IN,
    input  wire signed [15:0]  ERROR_IN,
    input  wire                SERVO_START,

    output reg                 PID_DATA_VAL,
    output reg        [15:0]   PID_OUT
);

    localparam signed [31:0] PID_MAX   = 32'sd32767;
    localparam signed [31:0] PID_MIN   = -32'sd32768;

    localparam signed [31:0] I_ACC_MAX = 32'sd32767;
    localparam signed [31:0] I_ACC_MIN = -32'sd32768;

    reg signed [15:0] e_k;
    reg signed [31:0] i_acc;

    reg valid_s1;
    reg valid_s2;
    reg valid_s3;
    reg valid_s4;
    reg valid_s5;
    reg valid_s6;

    reg signed [15:0] kd_s1;
    reg signed [16:0] err_diff_s1;
    reg signed [63:0] p_term_s1;
    reg signed [63:0] i_step_s1;

    reg signed [31:0] i_acc_next_s2;
    reg signed [63:0] p_term_s2;
    reg signed [63:0] d_term_s2;

    reg signed [63:0] i_acc_next_ext_s3;
    reg signed [63:0] p_term_s3;
    reg signed [63:0] d_term_s3;

    reg signed [63:0] pid_raw_s4;
    reg signed [31:0] pid_u_s5;
    reg        [31:0] pid_out_bias_s6;

    function signed [31:0] pid_sat;
        input signed [63:0] value;
        begin
            if (value > PID_MAX)
                pid_sat = PID_MAX;
            else if (value < PID_MIN)
                pid_sat = PID_MIN;
            else
                pid_sat = value[31:0];
        end
    endfunction

    function signed [31:0] i_sat;
        input signed [63:0] value;
        begin
            if (value > I_ACC_MAX)
                i_sat = I_ACC_MAX;
            else if (value < I_ACC_MIN)
                i_sat = I_ACC_MIN;
            else
                i_sat = value[31:0];
        end
    endfunction

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            valid_s1 <= 1'b0;
        else if ((SERVO_START == 1'b1) && (ERR_DATA_VAL_IN == 1'b1))
            valid_s1 <= 1'b1;
        else
            valid_s1 <= 1'b0;
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            valid_s2 <= 1'b0;
        else if (valid_s1 == 1'b1)
            valid_s2 <= 1'b1;
        else
            valid_s2 <= 1'b0;
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            valid_s3 <= 1'b0;
        else if (valid_s2 == 1'b1)
            valid_s3 <= 1'b1;
        else
            valid_s3 <= 1'b0;
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            valid_s4 <= 1'b0;
        else if (valid_s3 == 1'b1)
            valid_s4 <= 1'b1;
        else
            valid_s4 <= 1'b0;
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            valid_s5 <= 1'b0;
        else if (valid_s4 == 1'b1)
            valid_s5 <= 1'b1;
        else
            valid_s5 <= 1'b0;
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            valid_s6 <= 1'b0;
        else if (valid_s5 == 1'b1)
            valid_s6 <= 1'b1;
        else
            valid_s6 <= 1'b0;
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            e_k <= 16'sd0;
        else if ((SERVO_START == 1'b1) && (ERR_DATA_VAL_IN == 1'b1))
            e_k <= ERROR_IN;
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            kd_s1 <= 16'sd0;
        else if ((SERVO_START == 1'b1) && (ERR_DATA_VAL_IN == 1'b1))
            kd_s1 <= K_D;
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            err_diff_s1 <= 17'sd0;
        else if ((SERVO_START == 1'b1) && (ERR_DATA_VAL_IN == 1'b1))
            err_diff_s1 <= $signed({ERROR_IN[15], ERROR_IN}) - $signed({e_k[15], e_k});
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            p_term_s1 <= 64'sd0;
        else if ((SERVO_START == 1'b1) && (ERR_DATA_VAL_IN == 1'b1))
            p_term_s1 <= ($signed(K_P) * $signed(ERROR_IN)) >>> 7;
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            i_step_s1 <= 64'sd0;
        else if ((SERVO_START == 1'b1) && (ERR_DATA_VAL_IN == 1'b1))
            i_step_s1 <= ($signed(K_I) * $signed(ERROR_IN)) >>> 12;
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            i_acc_next_s2 <= 32'sd0;
        else if (valid_s1 == 1'b1)
            i_acc_next_s2 <= i_sat($signed(i_acc) + $signed(i_step_s1));
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            i_acc <= 32'sd0;
        else if (valid_s1 == 1'b1)
            i_acc <= i_sat($signed(i_acc) + $signed(i_step_s1));
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            p_term_s2 <= 64'sd0;
        else if (valid_s1 == 1'b1)
            p_term_s2 <= p_term_s1;
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            d_term_s2 <= 64'sd0;
        else if (valid_s1 == 1'b1)
            d_term_s2 <= ($signed(kd_s1) * $signed(err_diff_s1)) >>> 7;
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            i_acc_next_ext_s3 <= 64'sd0;
        else if (valid_s2 == 1'b1)
            i_acc_next_ext_s3 <= {{32{i_acc_next_s2[31]}}, i_acc_next_s2};
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            p_term_s3 <= 64'sd0;
        else if (valid_s2 == 1'b1)
            p_term_s3 <= p_term_s2;
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            d_term_s3 <= 64'sd0;
        else if (valid_s2 == 1'b1)
            d_term_s3 <= d_term_s2;
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            pid_raw_s4 <= 64'sd0;
        else if (valid_s3 == 1'b1)
            pid_raw_s4 <= p_term_s3 + i_acc_next_ext_s3 + d_term_s3;
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            pid_u_s5 <= 32'sd0;
        else if (valid_s4 == 1'b1)
            pid_u_s5 <= pid_sat(pid_raw_s4);
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            pid_out_bias_s6 <= 32'd32768;
        else if (valid_s5 == 1'b1)
            pid_out_bias_s6 <= $signed(pid_u_s5) + 32'sd32768;
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            PID_DATA_VAL <= 1'b0;
        else if (valid_s6 == 1'b1)
            PID_DATA_VAL <= 1'b1;
        else
            PID_DATA_VAL <= 1'b0;
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            PID_OUT <= 16'd32768;
        else if (valid_s6 == 1'b1) begin
            if (pid_out_bias_s6 >= 32'd65000)
                PID_OUT <= 16'd65000;
            else if (pid_out_bias_s6 <= 32'd100)
                PID_OUT <= 16'd100;
            else
                PID_OUT <= pid_out_bias_s6[15:0];
        end
    end

endmodule

/*
增量式PID
`timescale 1ns / 1ps

module PID_CTRL 
(
    input  wire                sys_clk,
    input  wire                sys_rst_n,
	
	//pid参数
	input  wire signed [15:0]  K_P,
	input  wire signed [15:0]  K_I,
	input  wire signed [15:0]  K_D,
	
    // from ADC
    input  wire                ERR_DATA_VAL_IN,  // 误差信号
    input  wire signed [15:0]  ERROR_IN,         // 当前误差
	input  wire                SERVO_START,
	
	output reg				   PID_DATA_VAL,
    output reg  	   [15:0]  PID_OUT
);

    // ================= 参数定义 =================
    localparam signed [31:0] PID_MAX   = 32'sd32767;
    localparam signed [31:0] PID_MIN   = -32'sd32768;

    // ================= 内部寄存 =================
    reg signed [15:0] e_k;        // e(k)
    reg signed [15:0] e_k1;       // e(k-1)
	reg signed [15:0] e_k2;       // e(k-2)

    reg signed [31:0] delta_u;
	reg				  flag;
	
	
    // ================= PID =================
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            e_k          <= 16'sd0;
            e_k1         <= 16'sd0; 
			e_k2		 <= 16'sd0;  
        end else if ((SERVO_START == 1'b1) && (ERR_DATA_VAL_IN == 1'b1)) begin
			e_k2 <= e_k1; 
			e_k1 <= e_k;
			e_k  <= ERROR_IN;  
        end
    end 
	
	always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            delta_u      <= 32'sd0;   
        end else if ((SERVO_START == 1'b1) && (ERR_DATA_VAL_IN == 1'b1)) begin
			if (delta_u > PID_MAX)
				delta_u <= PID_MAX;
			else if (delta_u < PID_MIN)
				delta_u <= PID_MIN;
			else
				delta_u <= ((K_P * (e_k - e_k1)) >>> 7) + ((K_I * e_k) >>> 12) + (K_D * (e_k - 2*e_k1 + e_k2) >>> 7);        
        end
    end
	
    // ================= 输出 =================
	always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            flag <= 1'b0;
        else if(ERR_DATA_VAL_IN == 1'b1)
            flag <= 1'b1;
		else
			flag <= 1'b0;
    end
	
	//add    to DAC
	always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            PID_DATA_VAL <= 1'b0;
        else if(flag == 1'b1)
            PID_DATA_VAL <= 1'b1;
		else
			PID_DATA_VAL <= 1'b0;
    end
	
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            PID_OUT <= 16'd32768;
        else if(flag == 1'b1)
            PID_OUT <= PID_OUT + delta_u;
    end

endmodule 
*/
