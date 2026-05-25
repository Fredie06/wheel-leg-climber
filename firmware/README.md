# CUAV V5+ Tasks

本目录包含 CUAV V5+ 目标板的任务层实现，负责本地任务入口、底盘与六矿机构控制、PID 调试、数据上报和相关设计文档。

## 目录结构

```
tasks/
├── local_task.c                  # 本地任务入口，创建并运行 Main_Task
├── Control/
│   ├── Chasis_Ctrl.c/h           # 底盘控制：麦克纳姆轮 + 履带 CAN PID 控制
│   ├── SixGripper_Ctrl.c/h       # 六矿抓取/拔出机构控制
│   ├── Joint_Ctrl.c/h            # 关节运动控制
│   ├── Motor/                    # 电机驱动实现
│   │   ├── M3508_drv.c/h         # DJI M3508 CAN 电机驱动
│   │   ├── A4315_drv.c/h         # ENCOS A4315 CAN 位置控制驱动
│   │   └── Servo_drv.c/h         # UART 舵机控制板驱动
│   ├── Algorithm/                # 控制算法实现
│   │   ├── Climb_Ctrl.c/h        # 抓取/爬升控制算法
│   │   ├── Attitude_Balance.c/h      # IMU 速度估计与融合
│   │   ├── pid_new.c/h           # 通用 PID 控制器
│   │   └── mecanum_drv.c/h       # 麦克纳姆轮速度解算
│   └── SConscript
├── Communication/
│   ├── app_remote.c/h            # 遥控应用逻辑
│   ├── drv_remote.c/h            # 遥控设备驱动
│   ├── SixGripper_pid_debug.c/h  # 六矿 PID 调试数据输出
│   ├── uart_debug.c/h            # UART 调试助手
│   └── SConscript
├── docs/                         # 设计与调试文档
│   ├── DM4340_PowerOn_Bug.md
│   ├── Power_Saving.md
│   ├── Step_Contact_Detection.md
│   ├── System_Overview.md
│   ├── VMC_Paper_Insights.md
│   └── README.md
├── motor_drv/                    # 旧驱动兼容层与测试代码
├── README.md
└── SConscript
```

## 主要模块说明

### `local_task.c`
- 定义 `Main_Task_init` 与 `Main_Task_entry`
- 初始化串口调试、控制模块和任务调度
- 启动主控制循环，周期性更新目标速度和控制状态

### `Control/Chasis_Ctrl.*`
- 负责底盘电机反馈读取、PID 计算与 CAN 电流输出
- 支持麦克纳姆轮和履带底盘驱动模式
- 采用固定 5ms 控制周期

### `Control/SixGripper_Ctrl.*`
- 管理六矿抓取与拔出机构的运动控制
- 读取反馈、执行 PID 运算并输出电流指令
- 以 5ms 周期调度控制任务

### `Control/Joint_Ctrl.*`
- 负责多关节/联合运动控制逻辑
- 支持关节级目标规划与执行
- 与 M3508、A4315 等电机驱动协同工作

### `Control/Motor/`
- `M3508_drv`：DJI M3508 电机通信与电流控制
- `A4315_drv`：ENCOS A4315 位置控制驱动
- `Servo_drv`：UART 舵机控制板驱动

### `Control/Algorithm/`
- `Climb_Ctrl`：爬升类运动控制算法
- `Attitude_Balance`：IMU 速度估计与融合辅助
- `pid_new`：通用 PID 控制器，支持多种调节方式
- `mecanum_drv`：麦克纳姆轮运动学速度计算

### `Communication/`
- `app_remote`：处理遥控输入与应用逻辑
- `drv_remote`：遥控设备驱动层
- `uart_debug`：UART 调试辅助功能
- `SixGripper_pid_debug`：六矿控制调试数据上报

### `docs/`
- 包含设计、调试与系统说明文档
- 例如：电源上电问题、低功耗优化、接触检测、系统架构、VMC 论文分析

## 运行流程概览

1. `Main_Task_entry` 初始化调试串口并启动任务
2. 初始化六矿控制模块与 CAN 通信
3. 六矿与联合运动控制线程按固定周期执行：读取反馈 → PID/算法计算 → 发送电流指令
4. 调试与遥控模块负责数据上报与控制输入处理

## 调试与数据输出

- `SixGripper_pid_debug` 发送六矿目标速度、实际速度、当前电流及 PID 输出数据
- `uart_debug` 支持 UART 调试帮助
- `app_remote` / `drv_remote` 处理遥控输入与设备状态

## 构建方式

```powershell
scons -j10
```

> 本目录代码依赖 `target/cuav/v5_plus` 的构建配置和板级支持包。