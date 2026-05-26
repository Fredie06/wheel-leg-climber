# Wheel-Leg Climber — 四足麦轮复合攀爬底盘

四足独立摆角 + 麦克纳姆轮 + 履带辅助的复合移动底盘。 <BR>
**核心任务** ：遥控器调整状态，通过简单的操作爬上两级台阶。

## 快速开始

1. 拷贝参数模板：`cp firmware/Control/robot_config_template.h firmware/Control/robot_config.h`
2. 填入你的机器人实际参数（几何尺寸、PID 增益、角度限位等）
3. 编译：`scons -j10`

> `robot_config.h` 已被 `.gitignore` 排除，不会提交到仓库。


---

## 硬件

| 组件 | 型号 | 数量 | 控制 | 总线 |
|------|------|------|------|------|
| 关节电机 | DM4340 | 4 | MIT 阻抗模式 | CAN2, 50Hz |
| 麦轮电机 | M3508+C620 | 4 | PID 速度闭环 | CAN1, 200Hz |
| 履带电机 | M3508+C620 | 2 | PID 速度闭环 | CAN1, 200Hz |
| 主控 | STM32F7 | 1 | RT-Thread | — |

---

## 文档导航

| 文档 | 内容 |
|------|------|
| [docs/theory/vmc_derivation.md](docs/theory/vmc_derivation.md) | VMC 数学推导 |
| [docs/theory/force_distribution.md](docs/theory/force_distribution.md) | 矢状面准静态力分配模型 |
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

## 代码归属

| 模块 | 作者 | 说明 |
|------|------|------|
| Joint_Ctrl | 本人 | 关节控制主循环、模式切换、ramp、自救 |
| Attitude_Balance | 本人 | Joint-Space VMC 姿态自稳（P+D） |
| Climb_Ctrl | 本人 | 六级攀爬状态机 |
| Chasis_Ctrl | 本人 | M3508 PID 速度控制 |
| DM4340_drv | 本人 | DM4340 MIT 模式 CAN 驱动 |
| M3508_drv | 本人 | M3508+C620 CAN 驱动 |
| mecanum_drv | 本人 | 麦轮运动学解算 |
| uart_debug | 本人 | VOFA+ 调试输出 |
| `pid_new` | HERO EC 战队 | 通用 PID 控制器框架（湖大跃鹿战队开源） |
| `app_remote` / `drv_remote` | 队友 | 遥控器驱动模块，未包含在本仓库 |

## 开源声明

机械结构由队友设计。本仓库软件部分除 `pid_new.c/h`（HERO EC 开源）外，均由本人独立完成。

