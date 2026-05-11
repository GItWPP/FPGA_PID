% ==================== 参数设置 ====================
Fs = 20000;          % ★ 采样频率 (Hz)，请根据实际数据修改！
                    %   若只知道采样周期 dt，可用 Fs = 1/dt
% =================================================

% 读取 data.txt （16进制空格分隔）
hex_content = fileread('data.txt');
hex_clean = hex_content(~isspace(hex_content));

% 每2字符 → 1字节
bytes = hex2dec(reshape(hex_clean, 2, [])');

% 4字节一帧，舍去末尾不完整帧
num_frames = floor(length(bytes) / 4);
frames = reshape(bytes(1:num_frames*4), 4, num_frames)';

% 提取数据：第3、4字节，大端组合
high = frames(:,3);
low  = frames(:,4);
data_unsigned = uint16(high)*256 + uint16(low);

% ==================== 直接保存提取的原始数据（十六进制） ====================
% 保存 data_unsigned，每行一个4位十六进制数
fid = fopen('raw.txt', 'w');
fprintf(fid, '%04X\n', data_unsigned);
fclose(fid);
disp('原始数据已保存为：raw.txt（第3、4字节直接组合的十六进制）');
% =====================================================================

% 转换为有符号16位整数（-32768 ~ 32767）
data_signed = double(data_unsigned);
neg_idx = data_signed >= 32768;
data_signed(neg_idx) = data_signed(neg_idx) - 65536;

% 计算峰峰值
Vpp = max(data_signed) - min(data_signed);
disp(['信号峰峰值 (Vpp) = ' num2str(Vpp)]);

% ==================== 新增低通滤波模块 ====================
fc = 50;                        % 截止频率 50 Hz
Wn = fc / (Fs/2);               % 归一化截止频率（Nyquist频率为1）
order = 2;                      % 滤波器阶数
[b, a] = butter(order, Wn, 'low'); % 设计巴特沃斯低通滤波器

% 零相位滤波（消除相位延迟，结果与原信号时间对齐）
filtered_signal = filtfilt(b, a, data_signed);

N = length(filtered_signal);  % 信号长度
% 计算原始信号频谱
Y = fft(data_signed);
P2 = abs(Y / N);
P1 = P2(1:floor(N/2)+1);
P1(2:end-1) = 2 * P1(2:end-1);
f = Fs*(0:(N/2))/N;

% 计算滤波后峰峰值
Vpp_filt = max(filtered_signal) - min(filtered_signal);
disp(['滤波后信号峰峰值 (Vpp) = ' num2str(Vpp_filt)]);

% --- 时域对比图（原始信号 + 滤波后信号） ---
figure('Name','时域对比', 'Position', [100, 100, 800, 500]);
plot(data_signed, 'b-', 'LineWidth', 1); hold on;
plot(filtered_signal, 'r-', 'LineWidth', 1);
xlabel('帧序号'); ylabel('数值 (int16)');
title(['原始信号与滤波后信号对比 (fc = ' num2str(fc) ' Hz)']);
legend('原始信号', '滤波后信号', 'Location', 'best');
grid on;ylim([-10000 10000]);
set(gca, 'FontSize', 12);
hold off;
print(gcf, '时域对比.png', '-dpng', '-r300');

% --- 频谱对比图（原始频谱 + 滤波后频谱） ---
% 先计算滤波后频谱
Y_filt = fft(filtered_signal);
P2_filt = abs(Y_filt / N);
P1_filt = P2_filt(1:floor(N/2)+1);
P1_filt(2:end-1) = 2 * P1_filt(2:end-1);

figure('Name','频谱对比', 'Position', [100, 100, 800, 500]);
plot(f, P1, 'r-', 'LineWidth', 1.2); hold on;
plot(f, P1_filt, 'b-', 'LineWidth', 1.2);
xlabel('频率 (Hz)'); ylabel('幅度');
title(['原始信号与滤波后信号幅度谱对比 (fc = ' num2str(fc) ' Hz)']);
legend('原始信号', '滤波后信号', 'Location', 'best');
grid on;
set(gca, 'FontSize', 12);

% 显示范围沿用原始频谱的有效范围（避免因高频分量消失导致范围过窄）
P1_copy2 = P1; P1_copy2(1) = 0;
idx2 = find(P1_copy2 > max(P1_copy2)*0.01, 1, 'last');
if ~isempty(idx2)
    f_max_display2 = f(idx2) * 1.1;
    xlim([0 f_max_display2]);
end
hold off;
print(gcf, '频谱对比.png', '-dpng', '-r300');
% ==================== 滤波模块结束 ====================


% ==================== PID 闭环仿真模块 ====================
% 说明：
% 此处将原始信号（可选择 data_signed 或滤波后的 filtered_signal）视作
% 系统的“开环扰动” d(t) 。为构造闭环，假设被控对象为“单位增益 + 一拍延迟”，
% 即 y(k) = u(k-1) + d(k) （u为控制量，d为扰动）。
% 设定值 r = 0 ，误差 e(k) = r - y(k) = - u(k-1) - d(k) 。
% PID 控制器根据 e(k) 计算控制量 u(k) ，从而尝试将 e(k) 调节至 0。
% 用户可以修改系统模型以匹配真实对象。

% ---------- 选择用作扰动的信号 ----------
% 建议使用滤波后的信号，也可以改用 data_signed 观察噪声影响
% disturbance = filtered_signal;  % 扰动 d(k)
disturbance = data_signed;    % 若想用原始信号，可取消注释此行
N = length(disturbance);
Ts = 1 / Fs;           % 采样周期

% ---------- PID 参数（请在此处调节） ----------
Kp = 0.1;      % 比例增益   0.9 //20khz
Ki = 19000;    % 积分增益   4000
Kd = 0;    % 微分增益       0

% ---------- 可选：控制量限幅 ----------
u_max =  32767;       % 上限（16位有符号整数范围，据实际驱动能力修改）
u_min = -32768;       % 下限

% ---------- 初始化 ----------
u = zeros(N, 1);      % 控制量序列
e = zeros(N, 1);      % 闭环误差序列
integral = 0;         % 积分累加项
prev_error = 0;       % 上一时刻误差 e(k-1)

% ---------- 闭环仿真循环 ----------
for k = 1:N
    % 读取当前扰动
    dk = disturbance(k);


    % 上一时刻的控制量（k=1 时默认 u(0)=0）
    if k == 1
        u_prev = 0;
    else
        u_prev = u(k-1);
    end

    % 当前时刻的输出（单位延迟模型）
    yk = u_prev + dk;

    % 误差 = 设定值(0) - 输出
    e(k) = 0 - yk;   % = -u_prev - dk

    % PID 控制器计算
    % 比例项
    P = Kp * e(k);
    % 积分项（采用欧拉法累加，并进行了简单的抗积分饱和预处理）
    integral = integral + Ki * e(k) * Ts;
    % 微分项（后向差分）
    D = Kd * (e(k) - prev_error) / Ts;
    % 总控制量
    u_raw = P + integral + D;

    % 控制量限幅（同时进行积分抗饱和处理）
    if u_raw > u_max
        u(k) = u_max;
        % 若已饱和且积分方向会加重饱和，则冻结积分
        if Ki * e(k) > 0
            integral = integral - Ki * e(k) * Ts;
        end
    elseif u_raw < u_min
        u(k) = u_min;
        if Ki * e(k) < 0
            integral = integral - Ki * e(k) * Ts;
        end
    else
        u(k) = u_raw;
    end

    % 为下一拍准备误差历史
    prev_error = e(k);
end

% ---------- 绘制 PID 闭环响应曲线 ----------
time = (0:N-1) * Ts;   % 时间轴

% 图1：原始扰动与闭环误差对比
figure('Name','PID 控制效果 - 误差对比', 'Position', [150, 150, 900, 500]);
plot(time, disturbance, 'b-', 'LineWidth', 1); hold on;
plot(time, e, 'r-', 'LineWidth', 1.2);
xlabel('时间 (s)'); ylabel('幅值');
title(['PID 闭环误差 vs 原始扰动  (Kp=' num2str(Kp) ', Ki=' num2str(Ki) ', Kd=' num2str(Kd) ')']);
legend('原始扰动（开环误差）', '闭环误差 e(t)');
grid on;
set(gca, 'FontSize', 12);
hold off;
print(gcf, 'PID_误差对比.png', '-dpng', '-r300');

% 图2：控制量 u(t) 输出曲线
figure('Name','PID 控制量输出', 'Position', [150, 150, 900, 400]);
plot(time, u, 'g-', 'LineWidth', 1.2);
xlabel('时间 (s)'); ylabel('控制量');
title(['PID 控制量输出  (Kp=' num2str(Kp) ', Ki=' num2str(Ki) ', Kd=' num2str(Kd) ')']);
grid on;
set(gca, 'FontSize', 12);
print(gcf, 'PID_控制量.png', '-dpng', '-r300');

% 输出用于评估的指标
disp('-------------------- PID 仿真结果 --------------------');
disp(['Kp = ' num2str(Kp) ', Ki = ' num2str(Ki) ', Kd = ' num2str(Kd)]);
disp(['原始扰动峰峰值 = ' num2str(max(disturbance)-min(disturbance))]);
disp(['闭环误差峰峰值 = ' num2str(max(e)-min(e))]);
disp(['闭环误差均方根 (RMS) = ' num2str(sqrt(mean(e.^2)))]);
disp('----------------------------------------------------');
% ==================== PID 仿真模块结束 ====================