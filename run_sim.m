%% ========================================================================
%  run_sim.m — 双闭环直流调速系统仿真运行脚本
%
%  功能:
%    1) 运行 design_calc.m, 初始化全部设计参数(base workspace)
%    2) 加载 Simulink 模型 DC_DoubleClosedLoop.slx
%    3) 按设计配置求解器(ode23tb, 变步长, MaxStep=1e-3,
%       RelTol=1e-6, AbsTol=1e-8, StopTime=t_stop)
%    4) 运行 sim(mdl), 从 To Workspace 变量取得结果
%    5) 保存 results/sim_data.mat, 并打印仿真摘要
%
%  依赖:
%    - design_calc.m            : 设计计算与参数初始化脚本(定义 t_stop 等)
%    - DC_DoubleClosedLoop.slx  : 双闭环 Simulink 模型
%
%  命名契约(To Workspace, Timeseries 格式, 存入 base workspace):
%    n_ts, Id_ts, Uct_ts, Ud0_ts, Uiref_ts, IdL_ts
%
%  说明:
%    本脚本只负责"运行与保存", 不绘图、不修改模型结构;
%    性能指标计算与绘图由 analyze_results.m 完成。
%% ========================================================================

%% 0) 定位脚本所在目录(用于查找 design_calc.m 与模型文件)
scriptDir = fileparts(mfilename('fullpath'));
if isempty(scriptDir)
    scriptDir = pwd;   % 极端情况下退化为当前目录
end

%% 1) 先运行 design_calc.m 加载全部设计参数
%  注意: design_calc.m 内部含 clc; clear;, 会清空工作区,
%        因此必须"最先"运行, 且运行后其定义的变量留在当前(base)工作区。
%        清空会同时抹掉本脚本此前定义的变量, 故 scriptDir 在运行后重新获取。
designCalcFile = fullfile(scriptDir, 'design_calc.m');
if exist(designCalcFile, 'file') ~= 2
    error('run_sim:missingDesignCalc', ...
        '未找到参数初始化脚本: %s', designCalcFile);
end
fprintf('正在运行设计计算脚本 design_calc.m ...\n');
run(designCalcFile);

% design_calc 中的 clear 已清空工作区, 重新取得脚本目录
scriptDir = fileparts(mfilename('fullpath'));
if isempty(scriptDir)
    scriptDir = pwd;
end

% 校验关键参数 t_stop 已由 design_calc 提供
if ~exist('t_stop', 'var')
    error('run_sim:missingParam', ...
        'design_calc.m 未提供 t_stop 参数, 请检查其是否正确执行。');
end

%% 2) 加载 Simulink 模型
mdl = 'DC_DoubleClosedLoop';

% 若模型已在内存中则直接复用, 否则从脚本目录或搜索路径加载
if ~bdIsLoaded(mdl)
    mdlFile = fullfile(scriptDir, [mdl '.slx']);
    if exist(mdlFile, 'file')
        load_system(mdlFile);
    elseif exist([mdl '.slx'], 'file')
        load_system(mdl);
    else
        error('run_sim:modelNotFound', ...
            ['未找到模型文件 %s.slx。\n' ...
             '请确认 DC_DoubleClosedLoop.slx 位于脚本所在目录, 再运行本脚本。'], mdl);
    end
    fprintf('已加载模型: %s\n', mdl);
else
    fprintf('模型 %s 已打开, 直接使用。\n', mdl);
end

%% 3) 配置求解器与输出选项(spec 第4节)
%  变步长 stiff 求解器 ode23tb, 限制最大步长以保证波形分辨率;
%  SaveTime/SaveOutput 打开, 保证时间向量与输出可被记录。
set_param(mdl, ...
    'Solver',     'ode23tb', ...
    'StopTime',   num2str(t_stop), ...
    'MaxStep',    '1e-3', ...
    'RelTol',     '1e-6', ...
    'AbsTol',     '1e-8', ...
    'SaveTime',   'on', ...
    'SaveOutput', 'on');

fprintf('求解器配置: ode23tb, StopTime = %g s, MaxStep = 1e-3, RelTol = 1e-6, AbsTol = 1e-8\n', ...
    t_stop);

%% 4) 运行仿真
%  To Workspace 块以 Timeseries 格式把结果写入 base workspace:
%  n_ts, Id_ts, Uct_ts, Ud0_ts, Uiref_ts, IdL_ts
fprintf('开始仿真 ...\n');
simTimer = tic;
try
    simOut = sim(mdl);
    % R2025a: To Workspace 数据封装在 SimulationOutput 中, 显式提取到 base workspace
    n_ts     = simOut.n_ts;
    Id_ts    = simOut.Id_ts;
    Uct_ts   = simOut.Uct_ts;
    Ud0_ts   = simOut.Ud0_ts;
    Uiref_ts = simOut.Uiref_ts;
    IdL_ts   = simOut.IdL_ts;
catch ME
    % 捕获并打印仿真错误(含错误栈), 然后中止脚本
    fprintf(2, '\n[仿真失败] %s\n', ME.message);
    for k = 1:numel(ME.stack)
        fprintf(2, '    位于 %s (第 %d 行)\n', ME.stack(k).name, ME.stack(k).line);
    end
    rethrow(ME);
end
simElapsed = toc(simTimer);
fprintf('仿真结束, 耗时 %.2f s。\n', simElapsed);

%% 5) 校验 To Workspace 输出变量是否齐全
logVars = {'n_ts', 'Id_ts', 'Uct_ts', 'Ud0_ts', 'Uiref_ts', 'IdL_ts'};
missingVars = {};
for k = 1:numel(logVars)
    if exist(logVars{k}, 'var') ~= 1
        missingVars{end+1} = logVars{k}; %#ok<AGROW>
    end
end
if ~isempty(missingVars)
    error('run_sim:missingLog', ...
        ['仿真结束但未找到以下 To Workspace 变量: %s\n' ...
         '请检查模型中 To Workspace 块是否配置为 Timeseries 格式且变量名正确。'], ...
        strjoin(missingVars, ', '));
end

%% 6) 保存仿真数据到 results/sim_data.mat
if ~exist('results', 'dir')
    mkdir('results');
end
save(fullfile('results', 'sim_data.mat'), ...
    'n_ts', 'Id_ts', 'Uct_ts', 'Ud0_ts', 'Uiref_ts', 'IdL_ts');
fprintf('仿真数据已保存至: %s\n', fullfile(pwd, 'results', 'sim_data.mat'));

%% 7) 打印仿真摘要
tVec  = n_ts.Time;       % 时间向量
nVec  = n_ts.Data;       % 转速 r/min
idVec = Id_ts.Data;      % 电枢电流 A

fprintf('\n========== 仿真结果摘要 ==========\n');
fprintf('模型名称     : %s\n', mdl);
fprintf('求解器       : ode23tb (变步长, MaxStep = 1e-3)\n');
fprintf('仿真时长     : %.3f s\n', t_stop);
fprintf('采样点数     : %d\n', numel(tVec));
fprintf('时间范围     : %.4f ~ %.4f s\n', tVec(1), tVec(end));
fprintf('转速终值 n   : %.2f r/min\n', nVec(end));
fprintf('电流终值 Id  : %.3f A\n', idVec(end));
fprintf('==================================\n');
fprintf('下一步: 运行 analyze_results.m 计算性能指标并绘制响应曲线。\n');