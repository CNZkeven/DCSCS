%% ========================================================================
%  plot_comparison.m — 双闭环 vs 单闭环+电流截止 对比图
%  ----------------------------------------------------------------------
%  功能:
%    1) 读取双闭环仿真结果 results/sim_data.mat (run_sim.m 生成)
%    2) 读取单闭环仿真结果 results/single_data.mat (build_single_loop.m 生成)
%    3) 绘制 0~2 s 区间的转速 n(t) 与电枢电流 Id(t) 对比图(上下两子图)
%    4) 输出 results/fig_comparison.png (PNG, 300 dpi)
%
%  依据: 课程设计的单闭环对比方案
%
%  图例约定:
%    Double closed loop              —— 双闭环, 蓝色实线
%    Single loop + current cutoff    —— 单闭环+电流截止, 红色虚线
%    水平参考线: n_N = 1400 r/min (上), I_dm = 3.75 A (下)
%
%  说明:
%    本脚本不运行仿真, 只对已有数据做对比绘图; 图中标签一律用英文,
%    避免中文字体在 MATLAB 图窗中显示为乱码。
%% ========================================================================

%% ------------------------------------------------------------------------
%  0) 定位脚本目录与结果目录
%  ------------------------------------------------------------------------
scriptDir = fileparts(mfilename('fullpath'));
if isempty(scriptDir)
    scriptDir = pwd;                      % 兼容 eval / 非文件方式调用
end

%  results 目录定位: 优先 pwd/results(与 run_sim/design_calc 的相对路径一致),
%  否则回退到脚本目录的 results。
candResults = {fullfile(pwd, 'results'), fullfile(scriptDir, 'results')};
resultsDir  = '';
for k = 1:numel(candResults)
    if exist(fullfile(candResults{k}, 'sim_data.mat'), 'file') && ...
       exist(fullfile(candResults{k}, 'single_data.mat'), 'file')
        resultsDir = candResults{k};
        break;
    end
end
if isempty(resultsDir)
    % 未同时找到两份数据: 默认指向脚本目录, 并在下面给出精确的缺失提示
    resultsDir = fullfile(scriptDir, 'results');
end

doubleFile = fullfile(resultsDir, 'sim_data.mat');
singleFile = fullfile(resultsDir, 'single_data.mat');

if ~exist(doubleFile, 'file')
    error(['未找到双闭环仿真数据: %s\n' ...
           '请先运行 run_sim.m 生成 results/sim_data.mat。'], doubleFile);
end
if ~exist(singleFile, 'file')
    error(['未找到单闭环仿真数据: %s\n' ...
           '请先运行 build_single_loop.m 生成 results/single_data.mat。'], singleFile);
end

%% ------------------------------------------------------------------------
%  1) 加载两组仿真数据并提取 timeseries 的 Time/Data
%  ------------------------------------------------------------------------
D = load(doubleFile);                     % 双闭环: n_ts, Id_ts, Uct_ts, ...
S = load(singleFile);                     % 单闭环: n_s_ts, Id_s_ts

needD = {'n_ts', 'Id_ts'};
needS = {'n_s_ts', 'Id_s_ts'};
for k = 1:numel(needD)
    if ~isfield(D, needD{k})
        error('双闭环数据缺少变量 "%s", 请检查 run_sim.m。', needD{k});
    end
end
for k = 1:numel(needS)
    if ~isfield(S, needS{k})
        error('单闭环数据缺少变量 "%s", 请检查 build_single_loop.m。', needS{k});
    end
end

t_d  = D.n_ts.Time(:);       n_d  = D.n_ts.Data(:);     % 双闭环
Id_d = D.Id_ts.Data(:);
t_s  = S.n_s_ts.Time(:);     n_s  = S.n_s_ts.Data(:);   % 单闭环
Id_s = S.Id_s_ts.Data(:);

%% ------------------------------------------------------------------------
%  2) 对比绘图参数
%  ------------------------------------------------------------------------
n_N  = 1400;                 % 额定转速 (r/min)
Idm  = 3.75;                 % 截止/限流电流 (A) = 1.5*I_N
tLim = [0 2];                % 对比时间窗 (s)

%% ------------------------------------------------------------------------
%  3) 绘制对比图(上: 转速, 下: 电枢电流)
%  ------------------------------------------------------------------------
fig = figure('Color', 'w', 'Units', 'pixels', 'Position', [100 100 900 720]);

%  3.1 子图 1: 转速 n(t)
ax1 = subplot(2, 1, 1);
hold(ax1, 'on');
grid(ax1, 'on');
box(ax1, 'on');

hD = plot(ax1, t_d, n_d, 'b-',  'LineWidth', 1.4);   % 双闭环: 蓝色实线
hS = plot(ax1, t_s, n_s, 'r--', 'LineWidth', 1.4);   % 单闭环: 红色虚线
yline(ax1, n_N, 'k:', 'n_N = 1400 r/min', ...
    'LineWidth', 1, 'HandleVisibility', 'off');      % 额定转速参考线, 不进图例
xlim(ax1, tLim);
xlabel(ax1, 'Time (s)');
ylabel(ax1, 'Speed n (r/min)');
title(ax1, 'Speed response comparison');
legend(ax1, [hD hS], {'Double closed loop', 'Single loop + current cutoff'}, ...
    'Location', 'best');

%  3.2 子图 2: 电枢电流 Id(t)
ax2 = subplot(2, 1, 2);
hold(ax2, 'on');
grid(ax2, 'on');
box(ax2, 'on');

hD2 = plot(ax2, t_d, Id_d, 'b-',  'LineWidth', 1.4); % 双闭环: 蓝色实线
hS2 = plot(ax2, t_s, Id_s, 'r--', 'LineWidth', 1.4); % 单闭环: 红色虚线
yline(ax2, Idm, 'k:', 'I_{dm} = 3.75 A', ...
    'LineWidth', 1, 'HandleVisibility', 'off');      % 截止电流参考线, 不进图例
xlim(ax2, tLim);
xlabel(ax2, 'Time (s)');
ylabel(ax2, 'Armature current I_d (A)');
title(ax2, 'Armature current comparison');
legend(ax2, [hD2 hS2], {'Double closed loop', 'Single loop + current cutoff'}, ...
    'Location', 'best');

%% ------------------------------------------------------------------------
%  4) 输出 PNG (300 dpi)
%  ------------------------------------------------------------------------
pngFile = fullfile(resultsDir, 'fig_comparison.png');
print(fig, '-dpng', '-r300', pngFile);
fprintf('对比图已保存至: %s\n', pngFile);

%  打印简要数据说明(便于核对对比窗口与数据范围)
fprintf('双闭环数据: %d 点, %.3f ~ %.3f s\n', numel(t_d), t_d(1), t_d(end));
fprintf('单闭环数据: %d 点, %.3f ~ %.3f s\n', numel(t_s), t_s(1), t_s(end));
fprintf('对比时间窗: %g ~ %g s; 参考线 n_N = %g r/min, I_dm = %g A\n', ...
    tLim(1), tLim(2), n_N, Idm);