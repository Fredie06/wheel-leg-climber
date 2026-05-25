# Wheel-Leg Climber — 四足麦轮复合攀爬底盘

> 四足独立摆角 + 麦克纳姆轮 + 履带辅助的复合移动底盘。
> 核心任务：遥控器一键触发，自主爬上两级 20cm 台阶。

**当前状态**：实物跑通（两级台阶），IMU 姿态自稳已加入，D 项阻尼已调参。

---

## 硬件

| 组件 | 型号 | 数量 | 控制 | 总线 |
|------|------|------|------|------|
| 关节电机 | DM4340 | 4 | MIT 阻抗模式 | CAN2, 50Hz |
| 麦轮电机 | M3508+C620 | 4 | PID 速度闭环 | CAN1, 200Hz |
| 履带电机 | M3508+C620 | 2 | PID 速度闭环 | CAN1, 200Hz |
| IMU | cf_ins | 1 | uMCN | 50Hz |
| 主控 | STM32F7 | 1 | RT-Thread | — |

---

## 文档导航

| 文档 | 内容 |
|------|------|
| [docs/theory/vmc_derivation.md](docs/theory/vmc_derivation.md) | VMC 数学推导（待完成） |
| [docs/theory/pitch_dynamics.md](docs/theory/pitch_dynamics.md) | Pitch 轴状态空间建模（待完成） |
| [docs/theory/state_machine.md](docs/theory/state_machine.md) | 六级攀爬状态机设计（待完成） |
| [docs/simulation/](docs/simulation/) | Python 仿真脚本（待完成） |
| [docs/experiments/bench_log.md](docs/experiments/bench_log.md) | 实车参数记录（待完成） |

---

## 软件架构

```
RT-Thread 四线程:
├── joint_ctrl     (50Hz)  关节状态机 + IMU 自稳 + ramp → DM4340
├── chasis_ctrl    (200Hz) M3508 PID 速度闭环
├── uart_debug     (50Hz)  VOFA+ 数据输出
└── remote         (100Hz) uMCN RC → 底盘/攀爬桥接
```

---

## 开源声明

机械结构由队友设计，本仓库仅包含本人独立完成的嵌入式控制系统软件。

2026 RM 国赛结束后正式公开。
