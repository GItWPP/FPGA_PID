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
fid = fopen('data_raw.txt', 'w');
fprintf(fid, '%04X\n', data_unsigned);
fclose(fid);
disp('原始数据已保存为：data_raw.txt（第3、4字节直接组合的十六进制）');
% =====================================================================

% 转换为有符号16位整数（-32768 ~ 32767）
data_signed = double(data_unsigned);
neg_idx = data_signed >= 32768;
data_signed(neg_idx) = data_signed(neg_idx) - 65536;

% 计算峰峰值
Vpp = max(data_signed) - min(data_signed);
disp(['信号峰峰值 (Vpp) = ' num2str(Vpp)]);

% ========== 时域波形 ==========
% --- 优化1：设置窗口大小和位置，避免元素拥挤 ---
figure('Name','时域波形', 'Position', [100, 100, 800, 500]); 
plot(data_signed, 'b-', 'LineWidth',1);
xlabel('帧序号'); ylabel('数值 (int16)');
title(['提取的信号   峰峰值 = ' num2str(Vpp)]);
grid on; ylim([-15000 15000]);
ax = gca; ax.YAxis.Exponent = 0; ytickformat('%.0f');
% 自动调整坐标轴字体大小
set(gca, 'FontSize', 12);

% --- 优化2：保存为高分辨率 PNG（300 DPI）---
%print(gcf, '时域波形.png', '-dpng', '-r300');   % 适合 Word/PPT
% 也可保存为矢量 PDF（无限放大不失真）
print(gcf, '时域波形.pdf', '-dpdf', '-bestfit');

% ========== FFT 幅度谱 ==========
N = length(data_signed);                % 信号长度
Y = fft(data_signed);                   % 快速傅里叶变换
P2 = abs(Y / N);                        % 双边谱（归一化幅度）
P1 = P2(1:floor(N/2)+1);                % 单边谱
P1(2:end-1) = 2 * P1(2:end-1);          % 幅度补偿（直流分量不乘2）

f = Fs * (0:(N/2)) / N;                 % 真实的频率轴 (Hz)

figure('Name','FFT 幅度谱', 'Position', [100, 100, 800, 500]);
plot(f, P1, 'r-', 'LineWidth',1.2);
xlabel('频率 (Hz)'); ylabel('幅度');
title(sprintf('幅度频谱 (采样率 = %d Hz)', Fs));
grid on;
set(gca, 'FontSize', 12);

% 自动确定显示范围
P1_copy = P1; P1_copy(1) = 0;               % 忽略直流
idx = find(P1_copy > max(P1_copy)*0.01, 1, 'last');
if ~isempty(idx)
    f_max_display = f(idx) * 1.1;           % 留10%余量
    xlim([0 f_max_display]);
end

% --- 保存频谱图 ---
print(gcf, 'FFT幅度谱.png', '-dpng', '-r300');   % 高分辨率 PNG
% print(gcf, 'FFT幅度谱.pdf', '-dpdf', '-bestfit'); % 矢量 PDF