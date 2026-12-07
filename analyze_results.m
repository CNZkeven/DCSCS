%% ========================================================================
%  analyze_results.m
%  双闭环直流调速系统 —— 性能指标计算与绘图脚本
%
%  需求依据: 课程设计任务书的性能指标与测试工况定义
%  输入:
%      results/sim_data.mat  —— run_sim.m 生成(run_sim.m)
%         变量 n_ts, Id_ts, Uct_ts, Ud0_ts, Uiref_ts, IdL_ts (timeseries)
%      results/params.mat    —— design_calc.m 生成(可选, 用于取 n_N/Idm/IN/t_load)
%  输出:
%      results/metrics.txt      指标汇总(计算值 + 限值 + PASS/FAIL)
%      results/fig_speed.png    转速响应全程
%      results/fig_current.png  电枢电流响应全程
%      results/fig_voltage.png  控制电压 Uct 与整流输出 Ud0
%      results/fig_startup.png  0~1.5 s 起动过程放大
%
%  说明:
%      1) 本脚本不运行仿真, 只对已有仿真数据做离线分析;
%      2) 若 results/sim_data.mat 不存在, 脚本会提示先运行 run_sim.m;
%      3) 图中标签一律使用英文, 避免中文字体在 MATLAB 图窗中显示为乱码。
% ========================================================================

%% ---------- 0. 路径解析与输入文件检查 ----------
scriptDir = fileparts(mfilename('fullpath'));
if isempty(scriptDir)
    scriptDir = pwd;                       % 兼容 eval / 非文件方式调用
end

% results 目录定位:
%   run_sim.m / design_calc.m 均使用相对路径 'results/', 即结果保存在
%   运行时的当前目录(通常为项目根目录)。这里优先查找 pwd/results,
%   若没有仿真数据再回退到脚本所在目录的 results, 两种调用方式都能工作。
candResults = {fullfile(pwd, 'results'), fullfile(scriptDir, 'results')};
resultsDir  = '';
for k = 1:numel(candResults)
    if exist(fullfile(candResults{k}, 'sim_data.mat'), 'file')
        resultsDir = candResults{k};
        break;
    end
end
if isempty(resultsDir)
    % 未找到数据时默认指向脚本目录, 以便报错信息指向正确位置
    resultsDir = fullfile(scriptDir, 'results');
end
simFile = fullfile(resultsDir, 'sim_data.mat');

if ~exist(simFile, 'file')
    error(['未找到仿真数据文件: %s\n' ...
           '请先运行 run_sim.m 完成仿真并生成 results/sim_data.mat。'], simFile);
end

% 参数文件优先取数据所在目录, 否则回退到脚本目录的 results
paramsFile = fullfile(resultsDir, 'params.mat');
if ~exist(paramsFile, 'file')
    altParams = fullfile(scriptDir, 'results', 'params.mat');
    if exist(altParams, 'file')
        paramsFile = altParams;
    end
end

%% ---------- 1. 加载仿真数据 ----------
S = load(simFile);                          % 以结构体形式加载, 避免污染工作区
needVars = {'n_ts','Id_ts','Uct_ts','Ud0_ts','Uiref_ts','IdL_ts'};
for k = 1:numel(needVars)
    if ~isfield(S, needVars{k})
        error('仿真数据缺少变量 "%s", 请检查 run_sim.m 的保存内容。', needVars{k});
    end
end

% 统一转成列向量(若原数据已是列向量则保持不变), 便于逐点比较与绘图
t     = S.n_ts.Time(:);                     % 时间 (s)
n     = S.n_ts.Data(:);                     % 转速 (r/min)
Id    = S.Id_ts.Data(:);                    % 电枢电流 (A)
Uct   = S.Uct_ts.Data(:);                   % ACR 输出 / 控制电压 (V)
Ud0   = S.Ud0_ts.Data(:);                   % 整流输出电压 (V)
Uiref = S.Uiref_ts.Data(:);                 % ASR 输出 / 电流给定 (V)
IdL   = S.IdL_ts.Data(:);                   % 负载电流 (A)

% 各通道采样点数必须一致, 否则无法按时间逐点比较
L = numel(t);
dataCell = {n, Id, Uct, Ud0, Uiref, IdL};
for k = 1:numel(dataCell)
    if numel(dataCell{k}) ~= L
        error('各 timeseries 的采样点数不一致, 无法进行指标计算。');
    end
end
if L < 2
    error('仿真数据点过少(仅 %d 点), 无法计算性能指标。', L);
end

%% ---------- 2. 系统参数(优先取 params.mat, 否则用 spec 常量) ----------
% spec 第 1 节: n_N=1400 r/min, I_N=2.5 A, I_dm=5 A, t_load=2 s
n_N    = 1400;                              % 额定转速 (r/min)
Idm    = 5;                                 % 最大电流/限流值 (A) = 2*I_N
IN     = 2.5;                               % 额定电流 (A)
t_load = 2;                                 % 负载阶跃时刻 (s)
t_stop = 3.5;                               % 仿真终止时间 (s)

if exist(paramsFile, 'file')
    P = load(paramsFile);                   % 只覆盖存在且同名的参数
    if isfield(P, 'n_N'),    n_N    = P.n_N;    end
    if isfield(P, 'Idm'),    Idm    = P.Idm;    end
    if isfield(P, 'IN'),     IN     = P.IN;     end
    if isfield(P, 't_load'), t_load = P.t_load; end
    if isfield(P, 't_stop'), t_stop = P.t_stop; end
end

% 基本合理性检查
if t_load <= t(1) || t_load >= t(end)
    error(['负载阶跃时刻 t_load = %.3f s 不在仿真时间范围 [%.3f, %.3f] s 内,' ...
           '无法计算动态速降与恢复时间。'], t_load, t(1), t(end));
end

%% ---------- 3. 性能指标计算(spec 第 7 节) ----------
% 3.1 起动阶段指标: spec 定义为"起动阶段"最大超调, 取 t < t_load 区段
startupMask = t < t_load;
if ~any(startupMask)
    error('仿真数据未覆盖起动阶段(t < t_load), 无法计算起动超调指标。');
end
t_start_seg = t(startupMask);
n_start_seg = n(startupMask);
Id_start_seg = Id(startupMask);

% 电流超调 sigma_i: 起动阶段 Id 最大值相对限流值 Idm 的百分比
%   spec 第 7 节: sigma_i = (max(Id) - Idm)/Idm * 100%
sigma_i = (max(Id_start_seg) - Idm) / Idm * 100;

% 转速超调 sigma_n: 起动阶段 n 最大值相对额定转速 n_N 的百分比
%   spec 第 7 节: sigma_n = (max(n) - n_N)/n_N * 100%
sigma_n = (max(n_start_seg) - n_N) / n_N * 100;

% 3.2 负载阶跃(t >= t_load)后的指标
idxLoad = t >= t_load;
if ~any(idxLoad)
    error('仿真数据未覆盖负载阶跃时刻 t_load = %.3f s。', t_load);
end
t_seg = t(idxLoad);
n_seg = n(idxLoad);

% 动态速降 Delta_n: 阶跃后最低转速相对额定转速的百分比
%   spec 第 7 节: Delta_n = (n_N - min(n[t >= t_load]))/n_N * 100%
Delta_n = (n_N - min(n_seg)) / n_N * 100;

% 恢复时间 t_s: 转速自 t_load 起恢复到 ±0.5% n_N 误差带内并保持的时间
%   说明: 本设计动态速降 Delta_n < 5%, 若按 ±5% 带则转速从未离开该带,
%          t_s 退化为 0, 无法体现恢复裕量; 故 t_s 采用更严的 ±0.5% 误差带
%          [0.995*n_N, 1.005*n_N] 刻画真实扰动恢复过程。
%   (t_start 判定与图中参考带仍为 ±5% n_N, 保持不变)
band_lo = 0.95 * n_N;                       % ±5% n_N (t_start 判定与图中参考带)
band_hi = 1.05 * n_N;
ts_band_lo = 0.995 * n_N;                   % ±0.5% n_N (t_s 扰动恢复误差带)
ts_band_hi = 1.005 * n_N;
inband  = (n_seg >= ts_band_lo) & (n_seg <= ts_band_hi);

% 从尾部反向找"最后一点在带外", 其后所有点均在带内;
% 最后一个带外点之后的首个采样时刻即为恢复时刻
ts_idx = find(~inband, 1, 'last');
if isempty(ts_idx)
    % 负载阶跃后从未离开恢复带: 恢复时间为 0
    ts_idx    = 0;
    t_settle  = t_seg(1);
    t_s       = 0;
    recovered = true;
elseif ts_idx >= numel(t_seg)
    % 直到仿真结束仍在带外: 未恢复, t_s 不可靠
    t_settle  = t_seg(end);
    t_s       = t_settle - t_load;
    recovered = false;
else
    t_settle  = t_seg(min(ts_idx + 1, numel(t_seg)));
    t_s       = t_settle - t_load;
    recovered = true;
end

% 起动时间 t_start: 转速首次进入 ±5% n_N 带的时间(报告用)
inband_all = (n >= band_lo) & (n <= band_hi);
k_start    = find(inband_all, 1, 'first');
if isempty(k_start)
    t_start = NaN;
else
    t_start = t(k_start);
end

% 3.3 稳态性能(报告用, 不属于四项考核指标)
%   取仿真末段 0.2 s 的平均转速, 计算静态转速误差
tailWin  = min(0.2, t(end) - t(1));
tailMask = t >= (t(end) - tailWin);
n_ss     = mean(n(tailMask));
e_ss     = (n_N - n_ss) / n_N * 100;        % 静态转速误差 (%)

%% ---------- 4. 指标限值与 PASS/FAIL 判定(spec 第 2 节) ----------
sigma_n_lim = 10;                           % 转速超调量限值 (%)
sigma_i_lim = 5;                            % 电流超调量限值 (%)
Delta_n_lim = 10;                           % 动态速降限值 (%)
t_s_lim     = 0.5;                          % 过渡过程时间限值 (s)

if sigma_n <= sigma_n_lim,  s_sigma_n = 'PASS'; else, s_sigma_n = 'FAIL'; end
if sigma_i <= sigma_i_lim,  s_sigma_i = 'PASS'; else, s_sigma_i = 'FAIL'; end
if Delta_n <= Delta_n_lim,  s_Delta_n = 'PASS'; else, s_Delta_n = 'FAIL'; end
% t_s 判定: 必须在仿真结束前恢复, 且恢复时间不超过 0.5 s
if recovered && (t_s <= t_s_lim), s_ts = 'PASS'; else, s_ts = 'FAIL'; end

%% ---------- 5. 打印指标表并写入 results/metrics.txt ----------
lines = {};
lines{end+1} = '双闭环直流调速系统 —— 仿真性能指标';
lines{end+1} = sprintf('生成时间: %s', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
lines{end+1} = sprintf('数据文件: %s', simFile);
lines{end+1} = '';
lines{end+1} = '----------------------------------------------------------------';
lines{end+1} = '指标                     计算值         限值         判定';
lines{end+1} = '----------------------------------------------------------------';
lines{end+1} = sprintf('转速超调量  sigma_n    %10.2f %%    <= %4.1f %%    %s', sigma_n, sigma_n_lim, s_sigma_n);
lines{end+1} = sprintf('电流超调量  sigma_i    %10.2f %%    <= %4.1f %%    %s', sigma_i, sigma_i_lim, s_sigma_i);
lines{end+1} = sprintf('动态速降    Delta_n    %10.2f %%    <= %4.1f %%    %s', Delta_n, Delta_n_lim, s_Delta_n);
lines{end+1} = sprintf('过渡过程时间 t_s (扰动恢复, ±0.5%%误差带)  %8.3f s    <= %4.1f s    %s', t_s, t_s_lim, s_ts);
lines{end+1} = '----------------------------------------------------------------';
lines{end+1} = sprintf('起动时间    t_start    %10.3f s    (n 首次进入 ±5%% n_N 带)', t_start);
lines{end+1} = sprintf('稳态转速    n_ss       %10.1f r/min', n_ss);
lines{end+1} = sprintf('静态误差    e_ss       %10.3f %%', e_ss);
lines{end+1} = sprintf('负载阶跃    t_load     %10.3f s    (IdL: 0 -> %.2f A)', t_load, IN);
lines{end+1} = '----------------------------------------------------------------';
if ~recovered
    lines{end+1} = '[警告] 负载阶跃后转速在仿真结束前未恢复到 ±0.5% n_N 误差带内, t_s 与判定不可靠。';
end
lines{end+1} = '说明: sigma_n / sigma_i 取起动阶段(t < t_load)最大超调;';
lines{end+1} = sprintf('      Delta_n = %.2f%% < 5%%, 若按 ±5%% 带则转速未离开该带、t_s≈0;', Delta_n);
lines{end+1} = '      故 t_s 采用更严的 ±0.5% n_N 误差带刻画真实恢复过程(自 t_load 起算)。';

% 控制台打印(逐行, 避免格式串中的 % 被重复解释)
fprintf('\n');
fprintf('%s\n', lines{:});

% 写入 UTF-8 文本文件, 便于报告直接引用
metricsFile = fullfile(resultsDir, 'metrics.txt');
fid = fopen(metricsFile, 'w', 'n', 'UTF-8');
if fid == -1
    warning('无法写入指标文件: %s', metricsFile);
else
    fprintf(fid, '%s\n', lines{:});
    fclose(fid);
    fprintf('指标已写入: %s\n', metricsFile);
end

%% ---------- 6. 绘图(英文标签, 白色背景) ----------
% 6.1 转速响应全程
fig1 = figure('Color', 'w', 'Name', 'Speed response');
plot(t, n, 'b-', 'LineWidth', 1.2);
hold on; grid on;
yline(n_N, 'k--', 'rated speed', 'LineWidth', 1.2);
yline(band_hi, 'r:', '+5% band', 'LineWidth', 1.0);
yline(band_lo, 'r:', '-5% band', 'LineWidth', 1.0);
xline(t_load, 'm--', 'load step', 'LineWidth', 1.2);
if ~isnan(t_start)
    xline(t_start, 'g-.', 'startup time', 'LineWidth', 1.0);
end
% 标注起动阶段转速超调峰值
[~, i_peak_rel] = max(n_start_seg);
t_peak = t_start_seg(i_peak_rel);
n_peak = n_start_seg(i_peak_rel);
plot(t_peak, n_peak, 'ro', 'MarkerFaceColor', 'r', 'MarkerSize', 6);
text(t_peak, n_peak, sprintf('  peak = %.1f r/min (sigma_n = %.2f%%)', n_peak, sigma_n), ...
     'VerticalAlignment', 'bottom', 'FontSize', 9);
xlabel('Time (s)');
ylabel('Speed n (r/min)');
title('Speed response under rated-load step disturbance');
xlim([t(1) t(end)]);
ylim([0, 1.08 * max(max(n), band_hi)]);     % 留出顶部空间, 避免峰值标注被裁剪
hold off;
print(fig1, '-dpng', '-r300', fullfile(resultsDir, 'fig_speed.png'));
fprintf('已保存: %s\n', fullfile(resultsDir, 'fig_speed.png'));

% 6.2 电枢电流响应全程
fig2 = figure('Color', 'w', 'Name', 'Current response');
plot(t, Id, 'b-', 'LineWidth', 1.2);
hold on; grid on;
yline(Idm, 'r--', sprintf('Idm = %.2f A', Idm), 'LineWidth', 1.2);
yline(IN, 'k:', sprintf('IN = %.2f A', IN), 'LineWidth', 1.2);
xline(t_load, 'm--', 'load step', 'LineWidth', 1.2);
xlabel('Time (s)');
ylabel('Current I_d (A)');
title('Armature current response');
xlim([t(1) t(end)]);
hold off;
print(fig2, '-dpng', '-r300', fullfile(resultsDir, 'fig_current.png'));
fprintf('已保存: %s\n', fullfile(resultsDir, 'fig_current.png'));

% 6.3 控制电压 Uct 与整流输出电压 Ud0
fig3 = figure('Color', 'w', 'Name', 'Voltage response');
hUct = plot(t, Uct, 'b-', 'LineWidth', 1.2);
hold on; grid on;
hUd0 = plot(t, Ud0, 'r-', 'LineWidth', 1.2);
xline(t_load, 'm--', 'load step', 'LineWidth', 1.2, 'HandleVisibility', 'off');
xlabel('Time (s)');
ylabel('Voltage (V)');
title('Control voltage U_{ct} and rectifier output U_{d0}');
legend([hUct, hUd0], {'U_{ct}', 'U_{d0}'}, 'Location', 'best');
xlim([t(1) t(end)]);
hold off;
print(fig3, '-dpng', '-r300', fullfile(resultsDir, 'fig_voltage.png'));
fprintf('已保存: %s\n', fullfile(resultsDir, 'fig_voltage.png'));

% 6.4 起动过程放大(0 ~ 1.5 s)
t_zoom_end = min(1.5, t(end));
zoomMask   = t <= t_zoom_end;

fig4 = figure('Color', 'w', 'Name', 'Startup transient');
subplot(2,1,1);
plot(t(zoomMask), n(zoomMask), 'b-', 'LineWidth', 1.2);
grid on; hold on;
yline(n_N, 'k--', 'rated speed', 'LineWidth', 1.0);
yline(band_hi, 'r:', '+5% band', 'LineWidth', 0.8);
yline(band_lo, 'r:', '-5% band', 'LineWidth', 0.8);
xlabel('Time (s)');
ylabel('Speed n (r/min)');
title(sprintf('Startup transient (0 - %.1f s)', t_zoom_end));
xlim([t(1) t_zoom_end]);
ylim([0, 1.08 * max(max(n(zoomMask)), band_hi)]);
hold off;

subplot(2,1,2);
plot(t(zoomMask), Id(zoomMask), 'b-', 'LineWidth', 1.2);
grid on; hold on;
yline(Idm, 'r--', sprintf('Idm = %.2f A', Idm), 'LineWidth', 1.0);
yline(IN, 'k:', sprintf('IN = %.2f A', IN), 'LineWidth', 1.0);
xlabel('Time (s)');
ylabel('Current I_d (A)');
xlim([t(1) t_zoom_end]);
hold off;

print(fig4, '-dpng', '-r300', fullfile(resultsDir, 'fig_startup.png'));
fprintf('已保存: %s\n', fullfile(resultsDir, 'fig_startup.png'));

fprintf('\n分析完成, 共生成 4 幅图与 1 个指标文件。\n');