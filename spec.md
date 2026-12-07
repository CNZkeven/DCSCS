# 双闭环直流调速系统 — 架构与设计契约 (SPEC)

本文件汇总设计参数、模型架构与仿真契约，数值以此为准。
任务书：课程设计任务书（未随仓库发布）

## 1. 已知参数 (来自任务书)
| 符号 | 值 | 说明 |
|---|---|---|
| P_N | 500 W | 电动机额定功率 |
| n_N | 1400 r/min | 额定转速 |
| U_N | 220 V | 额定电压 |
| I_N | 2.5 A | 额定电流 |
| R | 5.9 Ω | 电枢回路总电阻(含Rrec/RL) |
| L | 0.1 H | 电枢回路总电感 (100 mH) |
| I_dbl | 5 A | 堵转/最大电流 = 2*I_N |
| I_dcr | 3.75 A | 截止电流 = 1.5*I_N |
| GD2 | 2.37 N·m² | 飞轮矩 |
| Ks | 40 | 三相全控整流装置放大系数 |
| Rrec | 1.3 Ω | 整流装置内阻(参考) |
| RL | 0.3 Ω | 平波电抗器电阻(参考) |
| Ce | 0.146 V·min/r | 电动势系数 |
| Tm | 0.16 s | 机电时间常数 |
| Tl | 0.017 s | 电磁时间常数 (=L/R≈0.0169) |
| Toi | 0.002 s | 电流滤波时间常数 |
| Ton | 0.01 s | 转速滤波时间常数 |
| Ts | 0.0017 s | 三相全控桥整流平均延迟 |
| Unm | 10 V | 转速给定最大值 U*nm |
| Uim | 10 V | 电流给定最大值 U*im (ASR输出限幅) |
| Ucm | 10 V | 控制电压最大值 (ACR输出限幅) |

## 2. 性能指标 (任务书)
- 转速超调量 sigma_n <= 10%
- 电流超调量 sigma_i <= 5%
- 动态速降 Delta_n <= 10% (额定负载阶跃下)
- 过渡过程时间 t_s <= 0.5 s
- 静态无静差 (PI 调节器保证)

## 3. 设计计算结果 (锁定值)
反馈系数:
- alpha = Unm/n_N = 10/1400 = 0.00714285714 V·min/r
- beta  = Uim/I_dm = 10/3.75 = 2.666666667 V/A   (I_dm = lambda*I_N = 1.5*2.5 = 3.75 A; 课上统一 lambda=1.5, 见§9)

电流环 ACR (典型I型, KT=0.5 -> sigma_i≈4.3%):
- Tsum_i = Ts + Toi = 0.0037 s
- tau_i  = Tl = 0.017 s   (对消电磁极点)
- Kp_i   = 0.5*tau_i*R/(Tsum_i*Ks*beta) = 0.127069257
- Ki_i   = Kp_i/tau_i = 7.474662162  (积分增益)
- 输出限幅 ±Ucm = ±10 V

转速环 ASR (典型II型, h=5):
- Tsum_n = 2*Tsum_i + Ton = 0.0174 s
- h      = 5
- tau_n  = h*Tsum_n = 0.087 s
- KN     = (h+1)/(2*h^2*Tsum_n^2) = 396.3535 s^-2
- Kp_n   = KN*tau_n*beta*Ce*Tm/(alpha*R) = 50.970583
- Ki_n   = Kp_n/tau_n = 585.868770  (积分增益)
- 输出限幅 ±Uim = ±10 V

被控对象增益:
- rect:  Ks/(Ts*s+1) = 40/(0.0017s+1)
- arm:   (1/R)/(Tl*s+1) = 0.169492/(0.017s+1)
- mech_gain = R/(Ce*Tm) = 252.568  ; 机械环节 = mech_gain * (1/s)
- back-EMF gain = Ce = 0.146
- current feedback gain = beta = 2.666666667 ; filter 1/(Toi*s+1)
- speed feedback gain = alpha = 0.00714285714 ; filter 1/(Ton*s+1)

## 4. Simulink 模型架构 (动态结构图)
模型名: DC_DoubleClosedLoop  (文件 DC_DoubleClosedLoop.slx)
求解器: ode23tb (stiff), 变步长, MaxStep=1e-3, StopTime=3.5, RelTol=1e-6

信号流:
n_ref(Step,0->10V@t=0) -> Sum_n(+,-) -> ASR(PI,限幅±10,抗饱和) -> U*i
U*i -> Sum_i(+,-) -> ACR(PI,限幅±10,抗饱和) -> Uct
Uct -> Rectifier[Ks/(Ts s+1)] -> Ud0
Ud0 -> Sum_E(+,-) -> Armature[(1/R)/(Tl s+1)] -> Id
Id -> (电流反馈) Gain[beta] -> Filter[1/(Toi s+1)] -> Ui -> Sum_i(-)
Id -> Sum_T(+,-) -> Gain[mech_gain] -> Integrator[1/s] -> n
n -> (反电动势) Gain[Ce] -> E -> Sum_E(-)
n -> (转速反馈) Gain[alpha] -> Filter[1/(Ton s+1)] -> Un -> Sum_n(-)
IdL(Step,0->2.5A@t=2) -> Sum_T(-)

ASR/ACR 用 Simulink "PID Controller" 块 (Controller=PI, 抗饱和clamping, 输出限幅)。
ASR: P=Kp_n, I=Ki_n, 限幅±Uim。 ACR: P=Kp_i, I=Ki_i, 限幅±Ucm。

## 5. 命名契约 (To Workspace, Timeseries 格式, 存入 base workspace)
- n_ts      : 转速 n (r/min)
- Id_ts     : 电枢电流 Id (A)
- Uct_ts    : ACR输出/控制电压 (V)
- Ud0_ts    : 整流输出电压 (V)
- Uiref_ts  : ASR输出/电流给定 U*i (V)
- IdL_ts    : 负载电流 (A)

## 6. base-workspace 变量契约 (design_calc.m 定义, 模型块引用)
R, L, Ce, Tm, Tl, Ts, Toi, Ton, Ks, Rrec, RL, GD2
IN, Idm, Idcr, alpha, beta
Unm, Uim, Ucm
Tsum_i, tau_i, Kp_i, Ki_i
Tsum_n, h, tau_n, KN, Kp_n, Ki_n
mech_gain, arm_gain, arm_T, rect_gain, rect_T
n_ref_val(=10), IdL_step(=2.5), t_load(=2), t_stop(=3.5)

## 7. 测试工况与指标定义
单一仿真 StopTime=3.5s, 负载阶跃 t_load=2s (IdL 0->2.5A):
- sigma_i: 起动阶段 Id 最大超调 = (max(Id)-Idm)/Idm*100% (相对稳态限流值)
- sigma_n: 起动阶段 n 超调 = (max(n)-n_N)/n_N*100%
- Delta_n: t>=2s 负载阶跃后最大速降 = (n_N - min(n[t>=2]))/n_N*100%
- t_s: 负载阶跃后转速恢复到 ±5% n_N 带内并保持的时间 (从t=2s起算)
- 起动时间 t_start: n 首次进入 ±5% n_N 带的时间 (报告用, 物理限流约束)
注: 全速起动斜坡时间受 I_dm=2I_N 与 Tm 物理限制(~1.1s); t_s<=0.5s 指转速环
过渡过程(扰动恢复/退饱和整定), 与起动斜坡分别报告。

## 8. 交付物
- design_calc.m      : 设计计算+参数初始化脚本
- run_sim.m          : 仿真运行脚本
- analyze_results.m  : 指标计算+绘图脚本
- DC_DoubleClosedLoop.slx : Simulink 模型
- results/*.png      : 转速/电流/电压响应曲线
- results/metrics.txt: 指标汇总
- report.tex / report.pdf : 设计报告

## 9. 课上统一约定 (2026-12-01, 覆盖任务书冲突项)
- lambda = 1.5 → I_dm = 3.75 A (限幅设计用; 任务书 I_dbl=2I_N 仅作电机堵转能力参考)
- R0 = 40 kΩ (调节器输入电阻, 实际运放电路 R/C 计算统一取值)
- U*nm = U*im = Ucm = 10 V; n_max = n_N; K_I*TΣi = 0.5; h = 5 (同前)
- PI 运放电路元件 (R1 = Kp*R0, C1 = tau/R1, 平衡电阻 R2 = R0∥R1):
  ACR: R1_i = 5082.77 Ω (标称取 5.1 kΩ), C1_i = 3.3446 µF (取 3.3 µF), R2_i ≈ 4.52 kΩ
  ASR: R1_n = 2.03882 MΩ (取 2 MΩ), C1_n = 0.042672 µF (取 43 nF), R2_n ≈ 39.2 kΩ
  反馈滤波电容 (滤波电阻取 R0): Coi = Toi/R0 = 0.05 µF; Con = Ton/R0 = 0.25 µF
- 报告目录按课程统一要求: 1绪论 / 2总体方案设计(2.1比较 2.2论证 2.3选择 2.4设计要求) /
  3单元模块设计(3.1给定 3.2转速检测 3.3电流检测 3.4整流及保护[3.4.1过压du/dt 3.4.2过流di/dt 3.4.3参数计算] 3.5电源 3.6控制电路) /
  4系统调试(线下实验占位+仿真) / 5设计总结 / 6总结与体会 / 7参考文献

## 10. 单闭环对比模型 (2.1 方案比较用)
模型名 DC_SingleClosedLoop: 转速单闭环 + 电流截止负反馈 (无电流内环)
- ASR_s: PI, 典型II, TΣn_s = Ts+Ton = 0.0117 s, h=5, τn_s = 0.0585 s,
  KN_s = 6/(50*0.0117^2) = 876.6163, Kp_n_s = 75.8024, Ki_n_s = 1295.768, 限幅±10 V
- 电流截止: Idcr = 3.75 A; Ui_cut = max(beta*(Id-Idcr), 0), 注入 Sum_n(-)
- ASR_s 输出直接 → 整流 Ks/(Ts s+1); 其余对象环节同双闭环
- 工况: 空载起动, StopTime = 2.5 s; To Workspace: n_s_ts, Id_s_ts (Timeseries)
- 交付: build_single_loop.m (建模+仿真+存 results/single_data.mat),
  plot_comparison.m (读 sim_data.mat + single_data.mat → results/fig_comparison.png, 300dpi, 0~2s n/Id 两子图)