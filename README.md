# 双闭环直流调速系统课程设计  
## Course Design of Double Closed-Loop DC Speed Control System

基于 **V-M（三相全控整流）** 供电的 500 W 直流电动机 **转速—电流双闭环** 调速系统。仓库包含工程设计计算、Simulink 动态仿真、Multisim 电路原理图、仿真结果与完整的 LaTeX 设计报告（脱敏公开版）。

![转速响应与负载阶跃](results/fig_speed.png)

## 项目内容

- **方案论证**：对比“转速单闭环 + 电流截止负反馈”与双闭环方案，用同一电机、同一限流值的仿真量化单闭环的电流冲击与脉动。
- **主电路与保护**：三相全控桥、晶闸管 RC 阻容吸收、压敏电阻、快速熔断器、平波电抗器，完成器件选型与参数计算。
- **调节器设计**：ACR 按典型 I 型系统整定（KT = 0.5），ASR 按典型 II 型系统整定（h = 5），并校验小惯性环节近似条件。
- **运放实现**：输入电阻 R0 = 40 kΩ，计算 PI 反馈 R/C、平衡电阻与 ±10 V 钳位限幅电路。
- **仿真验证**：Simulink 双闭环模型（ode23tb），空载起动 + 2 s 额定负载阶跃；另建单闭环对比模型。
- **电路制图**：5 幅 Multisim 原理图（转速给定、转速检测、电流检测、ASR、ACR）。
- **设计报告**：7 章、17 幅图、6 张表、14 篇 GB/T 7714 参考文献，XeLaTeX 排版。

## 系统结构

```
U*n ──► ASR(PI, ±10 V) ──► U*i ──► ACR(PI, ±10 V) ──► Uct ──► 三相全控桥 ──► Ud0
          ▲                              ▲                                      │
          │ Un = αn/(Ton·s+1)            │ Ui = βId/(Toi·s+1)                   ▼
          └──────────── n ◄──────── 电动机 ◄──────────── Id ◄──────────── 电枢回路
```

转速外环保证稳态无静差并给出电流给定，电流内环保证起动恒流、限制最大电流并抑制电网扰动；两个 PI 调节器均带输出限幅与抗饱和。

## 关键参数

| 参数 | 数值 |
| --- | --- |
| 额定功率 / 电压 / 电流 | 500 W / 220 V / 2.5 A |
| 额定转速 | 1400 r/min |
| 电枢回路电阻 / 电感 | 5.9 Ω / 0.1 H |
| 电动势系数 Ce | 0.146 V·min/r |
| 整流装置放大系数 Ks | 40 |
| 最大电流 Idm（λ = 1.5） | 3.75 A |
| 反馈系数 α / β | 0.007143 V·min/r / 2.6667 V/A |
| ACR（Kp / Ki） | 0.1271 / 7.4747，限幅 ±10 V |
| ASR（Kp / Ki） | 50.9706 / 585.8688，限幅 ±10 V |

> 参数按课上统一约定：λ = 1.5、R0 = 40 kΩ、U\*nm = U\*im = Ucm = 10 V、h = 5、KI·TΣi = 0.5。

## 仿真结果

测试工况：0 s 空载起动，2 s 时负载电流由 0 阶跃至 2.5 A，仿真 3.5 s。

| 指标 | 计算值 | 要求 | 判定 |
| --- | --- | --- | --- |
| 转速超调量 σn | 0.45 % | ≤ 10 % | PASS |
| 电流超调量 σi | 3.82 % | ≤ 5 % | PASS |
| 动态速降 Δn | 1.24 % | ≤ 10 % | PASS |
| 扰动恢复时间 ts（±0.5% 带） | 0.107 s | ≤ 0.5 s | PASS |
| 稳态误差 ess | 0 | 无静差 | PASS |
| 起动时间 t_start | 1.474 s | — | 受 Idm 恒流限幅约束 |

![单闭环与双闭环起动对比](results/fig_comparison.png)

## 仓库结构

```
.
├── README.md
├── spec.md                          # 设计规格：参数、模型架构与仿真契约
├── report.tex / report.pdf          # 设计报告（LaTeX 源码 / 脱敏公开版 PDF）
├── print_images.tex / print_images.pdf  # 全部插图单独打印版（原尺寸、留裁剪空白）
├── diagrams.tex                     # 原理结构图、单闭环结构图、动态结构图（TikZ）
├── diagrams_steady.tex              # 稳态结构图（TikZ）
├── circuits.tex                     # 整流保护电路、控制电源电路（circuitikz）
├── refs.tex                         # 参考文献（GB/T 7714，按引用顺序）
├── design_calc.m                    # 设计计算与参数初始化
├── run_sim.m                        # 运行双闭环 Simulink 模型
├── analyze_results.m                # 指标计算与响应曲线绘制
├── build_single_loop.m              # 构建单闭环对比模型并仿真（可选）
├── plot_comparison.m                # 生成单/双闭环对比图（可选）
├── DC_DoubleClosedLoop.slx          # 双闭环 Simulink 模型
├── DC_SingleClosedLoop.slx          # 单闭环对比模型
├── multisim/                        # 5 幅 Multisim 原理图（.ms14）
├── results/                         # 仿真曲线、Multisim 导出图、指标汇总
└── references/运控课设.bib           # 参考文献 BibTeX 数据库
```

## 快速开始

### 1. MATLAB / Simulink

环境：MATLAB R2025a + Simulink（已验证）。将 MATLAB 当前目录切换到仓库根目录后依次运行：

```matlab
run_sim            % 调用 design_calc.m，运行双闭环模型，生成 results/sim_data.mat
analyze_results    % 计算性能指标，绘制 4 幅响应曲线并写入 results/metrics.txt
```

可选（单闭环对比）：

```matlab
build_single_loop  % 从零构建单闭环模型并仿真，生成 results/single_data.mat
plot_comparison    % 读取两组数据，生成 results/fig_comparison.png
```

说明：

- 脚本以 `results/` 相对路径保存数据与图片，请在仓库根目录运行；
- 模型中的 PID Controller 已启用输出限幅（`LimitOutput = on`）与抗饱和，重新搭建时需保持该设置；
- 求解器为 `ode23tb`，变步长，`MaxStep = 1e-3`，`StopTime = 3.5 s`。

### 2. Multisim

使用 NI Multisim 14.x 打开 `multisim/*.ms14` 即可查看或修改原理图；导出的 PNG 已放在 `results/`。

### 3. LaTeX 报告

使用 XeLaTeX 编译（需要 ctex、TikZ、circuitikz 宏包）：

```bash
xelatex report.tex
xelatex report.tex
```

仓库已附带编译好的 `report.pdf`（25 页）与 `print_images.pdf`（17 幅插图按正文顺序、原尺寸、图间留 1.5 cm 裁剪空白）；图片打印版可用 `xelatex print_images.tex` 重新生成。

## 报告目录

1. 绪论
2. 总体方案设计（方案比较、论证、选择、设计要求）
3. 单元模块设计（给定、转速检测、电流检测、整流及保护、电源、控制电路）
4. 系统调试（线下实验占位 + Simulink 仿真）
5. 设计总结
6. 总结与体会
7. 参考文献

## 说明

- **报告为脱敏公开版**：封面校名、校徽、组号、成员姓名与学号均已移除；Simulink 模型元数据中的用户名也已匿名化。
- 仓库不包含课程任务书、教师讲义等课程材料；复现时请以自己课程的参数与要求为准。
- 已知局限：平均模型未计电流纹波；负载电流低于临界连续值（约 1.386 A）时电流断续，电流环增益会变化；线下实验部分未开展。
- 本项目仅用于学习与技术交流，请勿直接照搬作为课程作业提交。

## 参考

设计报告引用 14 篇文献（GB/T 7714—2015 顺序编码制），BibTeX 数据库见 `references/运控课设.bib`。
