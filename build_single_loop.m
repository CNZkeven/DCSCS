%% ========================================================================
%  build_single_loop.m — 转速单闭环 + 电流截止负反馈 对比模型
%  ----------------------------------------------------------------------
%  功能:
%    1) 用 Simulink API 从零构建模型 DC_SingleClosedLoop
%       (转速单闭环 + 电流截止负反馈, 无电流内环, 用于 2.1 方案比较)
%    2) 配置求解器(ode23tb, MaxStep=1e-3, RelTol=1e-6, AbsTol=1e-8,
%       StopTime=2.5 s)
%    3) 空载起动仿真, 保存 results/single_data.mat (n_s_ts, Id_s_ts)
%
%  依据: 课程设计的单闭环对比方案
%
%  模型拓扑(信号流):
%    nref(Step, 0->10 V @t=0) -> Sum_n(+) -> ASR_s(PI, 限幅 0~10, 抗饱和)
%    ASR_s -> Rectifier[40/(0.0017s+1)] -> Ud0
%    Ud0 -> Sum_a(+,-,-) -> Gain 1/L -> Integrator(限幅 0~inf) -> Id
%      dId/dt = (Ud0 - E - R*Id)/L, Id >= 0 (单象限桥式单向导电)
%    Id -> Gain R -> Sum_a(-)
%    Id -> Gain beta -> Filter 1/(0.002s+1) -> Sum_cut(+,-) <- Const beta*Idcr=10
%    Sum_cut -> Saturation(0, inf) -> Sum_n(-)      [电流截止负反馈]
%    Id -> Sum_T(+,-) <- Constant 0 (空载) -> Gain mech -> Integrator -> n
%    n -> Gain Ce -> Sum_a(-)                        [反电动势反馈]
%    n -> Gain alpha -> Filter 1/(0.01s+1) -> Sum_n(-) [转速反馈]
%
%  命名契约(To Workspace, Timeseries 格式, 存入 base workspace):
%    n_s_ts, Id_s_ts
%
%  说明:
%    - 本脚本自包含: 单闭环对比模型的设计参数以字面量锁定, 不依赖
%      design_calc.m 中的变量。
%    - 脚本可重复运行: 若模型已加载/文件已存在, 先关闭并删除后重建;
%      只关闭本模型, 不使用 bdclose all。
%    - 建模、求解器配置、仿真、保存一次完成; 绘图由 plot_comparison.m 完成。
%% ========================================================================

%% ------------------------------------------------------------------------
%  0) 定位脚本目录与结果目录
%  ------------------------------------------------------------------------
scriptDir = fileparts(mfilename('fullpath'));
if isempty(scriptDir)
    scriptDir = pwd;                      % 兼容 eval / 非文件方式调用
end

resultsDir = fullfile(scriptDir, 'results');
if ~exist(resultsDir, 'dir')
    mkdir(resultsDir);
end

%% ------------------------------------------------------------------------
%  1) 设计参数(单闭环对比方案锁定值)
%  ------------------------------------------------------------------------
%  被控对象(与双闭环一致的环节)
R      = 5.9;                 % 电枢回路总电阻 (Ω)
L      = 0.1;                 % 电枢回路总电感 (H), 1/L = 10 A/(V·s)
Ce     = 0.146;               % 电动势系数 (V·min/r)
Tm     = 0.16;                % 机电时间常数 (s)
Tl     = 0.017;               % 电磁时间常数 (s) —— R*Tl≈0.1003, 与 L=0.1 一致
Ts     = 0.0017;              % 整流平均延迟 (s)
Ton    = 0.01;                % 转速滤波时间常数 (s)
Toi    = 0.002;               % 电流滤波时间常数 (s) —— 截止支路软化用
Ks     = 40;                  % 整流装置放大系数
alpha  = 0.00714285714;       % 转速反馈系数 (V·min/r) = Unm/n_N
beta   = 2.666666667;         % 电流反馈系数 (V/A) = Uim/Idm, Idm=3.75 A
Idcr   = 3.75;                % 电流截止值 (A) = 1.5*I_N
mech_gain = 252.568;          % 机械环节增益 = R/(Ce*Tm)
Uim    = 10;                  % ASR_s 输出上限 (V), 下限 0 (单象限 Uct>=0)
n_ref_val = 10;               % 转速给定终值 (V)
t_stop = 2.5;                 % 单闭环仿真停止时刻 (s)

%  单闭环 ASR_s 设计 —— 典型 II 型系统 (h = 5)
%    与双闭环不同: 无电流内环, Tsum_n_s 只含整流延迟 + 转速滤波
Tsum_n_s = Ts + Ton;                                  % = 0.0117 s
h_s      = 5;
tau_n_s  = h_s * Tsum_n_s;                            % = 0.0585 s
KN_s     = (h_s + 1) / (2 * h_s^2 * Tsum_n_s^2);      % = 876.6163 s^-2
Kp_n_s   = 75.8024;           % ASR_s 比例系数 (spec 锁定值)
Ki_n_s   = 1295.768;          % ASR_s 积分增益 (spec 锁定值, 1/s)

U_cut_const = beta * Idcr;    % 电流截止比较常数 = 10 V

%% ------------------------------------------------------------------------
%  2) 参数一致性校核(spec 第 10 节公式 vs 锁定值, 防止字面量笔误)
%  ------------------------------------------------------------------------
Kp_n_s_calc = KN_s * tau_n_s * beta * Ce * Tm / (alpha * R);
Ki_n_s_calc = Kp_n_s_calc / tau_n_s;

assert(abs(Tsum_n_s - 0.0117)         < 1e-9, 'Tsum_n_s 与 spec 不符');
assert(abs(tau_n_s  - 0.0585)         < 1e-9, 'tau_n_s 与 spec 不符');
assert(abs(KN_s     - 876.6163)       < 1e-3, 'KN_s 与 spec 不符');
assert(abs(Kp_n_s_calc - Kp_n_s)      < 1e-2, 'Kp_n_s 与设计公式不符');
assert(abs(Ki_n_s_calc - Ki_n_s)      < 5e-2, 'Ki_n_s 与设计公式不符');
assert(abs(U_cut_const - 10)          < 1e-6, 'beta*Idcr 应为 10 V');
assert(abs(R*Tl - L)                  < 1e-3, 'L 与 R*Tl 不一致(电枢回路一致性)');

fprintf('\n[单闭环 ASR_s 设计参数]\n');
fprintf('  Tsum_n_s = %g s, h = %g, tau_n_s = %g s\n', Tsum_n_s, h_s, tau_n_s);
fprintf('  KN_s = %.4f s^-2, Kp_n_s = %.4f, Ki_n_s = %.3f 1/s\n', ...
    KN_s, Kp_n_s, Ki_n_s);
fprintf('  限幅 0~%g V, 电流截止 Idcr = %g A (常数 %.3f V)\n\n', ...
    Uim, Idcr, U_cut_const);

%% ------------------------------------------------------------------------
%  3) 重建模型(可重复运行: 先关闭并删除旧模型)
%  ------------------------------------------------------------------------
mdl     = 'DC_SingleClosedLoop';
slxFile = fullfile(scriptDir, [mdl '.slx']);

if bdIsLoaded(mdl)
    close_system(mdl, 0);      % 丢弃未保存修改, 只关闭本模型
end
if exist(slxFile, 'file')
    delete(slxFile);           % 删除旧文件, 保证从零重建
end
new_system(mdl, 'Model');

%% ------------------------------------------------------------------------
%  4) 添加模块(坐标仅用于排版, 不影响功能)
%  ------------------------------------------------------------------------
%  4.1 转速给定与主相加点
add_block('simulink/Sources/Step', [mdl '/nref'], ...
    'Time', '0', 'Before', '0', 'After', num2str(n_ref_val), ...
    'SampleTime', '0', 'Position', [30 95 70 125]);

add_block('simulink/Math Operations/Sum', [mdl '/Sum_n'], ...
    'Inputs', '+--', 'Position', [110 85 140 145]);

%  4.2 转速调节器 ASR_s (PI, 限幅 0~10, clamping 抗饱和)
add_block('simulink/Continuous/PID Controller', [mdl '/ASR_s'], ...
    'Controller', 'PI', ...
    'P', num2str(Kp_n_s, '%.4f'), ...
    'I', num2str(Ki_n_s, '%.3f'), ...
    'LimitOutput', 'on', ...
    'UpperSaturationLimit', num2str(Uim), ...
    'LowerSaturationLimit', '0', ...
    'AntiWindupMode', 'clamping', ...
    'Position', [190 85 250 145]);

%  4.3 整流环节与电枢环节
add_block('simulink/Continuous/Transfer Fcn', [mdl '/Rectifier'], ...
    'Numerator', sprintf('[%g]', Ks), ...
    'Denominator', sprintf('[%g 1]', Ts), ...
    'Position', [300 95 380 135]);

%  电枢回路采用积分形式: dId/dt = (Ud0 - E - R*Id)/L
%  积分器输出限幅 0~inf, 模拟单象限晶闸管整流桥的单向导电(Id >= 0),
%  避免平均模型允许反向电流而导致的非物理持续振荡。
add_block('simulink/Math Operations/Sum', [mdl '/Sum_a'], ...
    'Inputs', '+--', 'Position', [410 85 440 145]);

add_block('simulink/Math Operations/Gain', [mdl '/Gain_Arm'], ...
    'Gain', num2str(1/L), ...
    'Position', [465 100 505 130]);

add_block('simulink/Continuous/Integrator', [mdl '/Integrator_Id'], ...
    'LimitOutput', 'on', ...
    'UpperSaturationLimit', 'inf', ...
    'LowerSaturationLimit', '0', ...
    'Position', [535 95 575 135]);

add_block('simulink/Math Operations/Gain', [mdl '/Gain_R'], ...
    'Gain', num2str(R), ...
    'Position', [520 185 580 220]);

%  4.4 电流截止负反馈: beta*(Id - Idcr) 经 Saturation(0,inf) 注入 Sum_n
add_block('simulink/Math Operations/Gain', [mdl '/Gain_beta'], ...
    'Gain', num2str(beta, '%.10g'), ...
    'Position', [640 190 700 225]);

%  截止支路串入电流滤波 1/(Toi*s+1), 软化 Saturation 非线性引起的截止抖振
add_block('simulink/Continuous/Transfer Fcn', [mdl '/Filter_cut'], ...
    'Numerator', '[1]', ...
    'Denominator', sprintf('[%g 1]', Toi), ...
    'Position', [725 195 795 230]);

add_block('simulink/Sources/Constant', [mdl '/Const_Idcr'], ...
    'Value', num2str(U_cut_const, '%.10g'), ...
    'Position', [755 275 815 305]);

add_block('simulink/Math Operations/Sum', [mdl '/Sum_cut'], ...
    'Inputs', '+-', 'Position', [820 185 850 245]);

add_block('simulink/Discontinuities/Saturation', [mdl '/Sat_cut'], ...
    'UpperLimit', 'inf', 'LowerLimit', '0', ...
    'Position', [880 190 940 230]);

%  4.5 机械环节: (Id - IdL) * mech_gain / s -> n
add_block('simulink/Math Operations/Sum', [mdl '/Sum_T'], ...
    'Inputs', '+-', 'Position', [650 65 680 125]);

add_block('simulink/Sources/Constant', [mdl '/Const_zero'], ...
    'Value', '0', 'Position', [590 25 630 55]);

add_block('simulink/Math Operations/Gain', [mdl '/Gain_mech'], ...
    'Gain', num2str(mech_gain, '%.10g'), ...
    'Position', [720 70 780 110]);

add_block('simulink/Continuous/Integrator', [mdl '/Integrator_n'], ...
    'Position', [820 70 860 110]);

%  4.6 反馈通道: 反电动势 Ce*n 与转速反馈 alpha*n/(Ton*s+1)
add_block('simulink/Math Operations/Gain', [mdl '/Gain_Ce'], ...
    'Gain', num2str(Ce, '%.10g'), ...
    'Position', [330 185 390 220]);

add_block('simulink/Math Operations/Gain', [mdl '/Gain_alpha'], ...
    'Gain', num2str(alpha, '%.11g'), ...
    'Position', [960 280 1020 315]);

add_block('simulink/Continuous/Transfer Fcn', [mdl '/Filter_alpha'], ...
    'Numerator', '[1]', 'Denominator', '[0.01 1]', ...
    'Position', [1060 280 1140 320]);

%  4.7 记录输出(To Workspace, Timeseries)
add_block('simulink/Sinks/To Workspace', [mdl '/ToWS_n'], ...
    'VariableName', 'n_s_ts', 'SaveFormat', 'timeseries', ...
    'Position', [920 140 1010 175]);

add_block('simulink/Sinks/To Workspace', [mdl '/ToWS_Id'], ...
    'VariableName', 'Id_s_ts', 'SaveFormat', 'timeseries', ...
    'Position', [460 0 550 35]);

%% ------------------------------------------------------------------------
%  5) 连线
%  ------------------------------------------------------------------------
%  5.1 前向主通道: ASR -> 整流 -> 电枢积分 dId/dt -> Id
add_line(mdl, 'nref/1',          'Sum_n/1',         'autorouting', 'on');
add_line(mdl, 'Sum_n/1',         'ASR_s/1',         'autorouting', 'on');
add_line(mdl, 'ASR_s/1',         'Rectifier/1',     'autorouting', 'on');
add_line(mdl, 'Rectifier/1',     'Sum_a/1',         'autorouting', 'on');
add_line(mdl, 'Sum_a/1',         'Gain_Arm/1',      'autorouting', 'on');
add_line(mdl, 'Gain_Arm/1',      'Integrator_Id/1', 'autorouting', 'on');

%  5.2 电枢电流 Id 分支: 机械环节 / 电流截止 / 电阻压降反馈 / 记录
add_line(mdl, 'Integrator_Id/1', 'Sum_T/1',      'autorouting', 'on');
add_line(mdl, 'Integrator_Id/1', 'Gain_beta/1',  'autorouting', 'on');
add_line(mdl, 'Integrator_Id/1', 'Gain_R/1',     'autorouting', 'on');
add_line(mdl, 'Integrator_Id/1', 'ToWS_Id/1',    'autorouting', 'on');
add_line(mdl, 'Gain_R/1',        'Sum_a/3',      'autorouting', 'on');  % -R*Id

%  5.3 机械环节
add_line(mdl, 'Const_zero/1', 'Sum_T/2',     'autorouting', 'on');
add_line(mdl, 'Sum_T/1',      'Gain_mech/1', 'autorouting', 'on');
add_line(mdl, 'Gain_mech/1',  'Integrator_n/1', 'autorouting', 'on');

%  5.4 转速 n 分支: 反电动势 / 转速反馈 / 记录
add_line(mdl, 'Integrator_n/1', 'Gain_Ce/1',    'autorouting', 'on');
add_line(mdl, 'Integrator_n/1', 'Gain_alpha/1', 'autorouting', 'on');
add_line(mdl, 'Integrator_n/1', 'ToWS_n/1',     'autorouting', 'on');

%  5.5 反馈闭环
add_line(mdl, 'Gain_Ce/1',      'Sum_a/2',  'autorouting', 'on');  % 反电动势 -
add_line(mdl, 'Gain_alpha/1',   'Filter_alpha/1', 'autorouting', 'on');
add_line(mdl, 'Filter_alpha/1', 'Sum_n/2',  'autorouting', 'on');  % 转速反馈 -

%  5.6 电流截止负反馈闭环(截止支路串入 Toi 滤波)
add_line(mdl, 'Gain_beta/1',  'Filter_cut/1', 'autorouting', 'on');
add_line(mdl, 'Filter_cut/1', 'Sum_cut/1',    'autorouting', 'on');
add_line(mdl, 'Const_Idcr/1', 'Sum_cut/2',    'autorouting', 'on');
add_line(mdl, 'Sum_cut/1',    'Sat_cut/1',    'autorouting', 'on');
add_line(mdl, 'Sat_cut/1',    'Sum_n/3',      'autorouting', 'on');  % 截止信号 -

%% ------------------------------------------------------------------------
%  6) 求解器配置(spec 第 10 节)
%  ------------------------------------------------------------------------
set_param(mdl, ...
    'Solver',     'ode23tb', ...
    'SolverType', 'Variable-step', ...
    'StopTime',   num2str(t_stop), ...
    'MaxStep',    '1e-3', ...
    'RelTol',     '1e-6', ...
    'AbsTol',     '1e-8');

fprintf('求解器配置: ode23tb, StopTime = %g s, MaxStep = 1e-3, RelTol = 1e-6, AbsTol = 1e-8\n', ...
    t_stop);

%% ------------------------------------------------------------------------
%  7) 保存模型
%  ------------------------------------------------------------------------
save_system(mdl, slxFile);
fprintf('模型已构建并保存: %s\n', slxFile);

%% ------------------------------------------------------------------------
%  8) 运行仿真(空载起动)
%  ------------------------------------------------------------------------
fprintf('开始仿真 ...\n');
simTimer = tic;
try
    simOut = sim(mdl);
    %  R2025a: To Workspace 数据封装在 SimulationOutput 中, 显式提取
    n_s_ts  = simOut.n_s_ts;
    Id_s_ts = simOut.Id_s_ts;
catch ME
    fprintf(2, '\n[仿真失败] %s\n', ME.message);
    for k = 1:numel(ME.stack)
        fprintf(2, '    位于 %s (第 %d 行)\n', ME.stack(k).name, ME.stack(k).line);
    end
    rethrow(ME);
end
simElapsed = toc(simTimer);
fprintf('仿真结束, 耗时 %.2f s。\n', simElapsed);

%  校验输出变量(未取到则提示 To Workspace 配置问题)
logVars = {'n_s_ts', 'Id_s_ts'};
for k = 1:numel(logVars)
    if exist(logVars{k}, 'var') ~= 1
        error('build_single_loop:missingLog', ...
            '仿真结束但未找到 To Workspace 变量 "%s"。', logVars{k});
    end
end

%% ------------------------------------------------------------------------
%  9) 保存单闭环仿真数据
%  ------------------------------------------------------------------------
singleFile = fullfile(resultsDir, 'single_data.mat');
save(singleFile, 'n_s_ts', 'Id_s_ts');
fprintf('单闭环仿真数据已保存至: %s\n', singleFile);

%% ------------------------------------------------------------------------
%  10) 仿真摘要
%  ------------------------------------------------------------------------
tVec  = n_s_ts.Time;
nVec  = n_s_ts.Data;
idVec = Id_s_ts.Data;

fprintf('\n========== 单闭环仿真结果摘要 ==========\n');
fprintf('模型名称     : %s\n', mdl);
fprintf('工况         : 空载起动, nref 0 -> %g V @ t = 0\n', n_ref_val);
fprintf('求解器       : ode23tb (变步长, MaxStep = 1e-3)\n');
fprintf('仿真时长     : %.3f s\n', t_stop);
fprintf('采样点数     : %d\n', numel(tVec));
fprintf('时间范围     : %.4f ~ %.4f s\n', tVec(1), tVec(end));
fprintf('转速终值 n   : %.2f r/min\n', nVec(end));
fprintf('电流终值 Id  : %.3f A\n', idVec(end));
fprintf('电流峰值 Id  : %.3f A\n', max(idVec));
fprintf('转速峰值 n   : %.2f r/min\n', max(nVec));
fprintf('下一步: 运行 plot_comparison.m 与双闭环结果对比。\n');
fprintf('========================================\n');