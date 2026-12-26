# Firmware — CUAV V5+ (STM32F7) 嵌入式控制源码

本目录存放运行在 **CUAV V5+（STM32F765, Firmament + RT-Thread）** 主控板上的底盘与四足关节控制任务源码。

## 目录结构

```text
firmware/
├── local_task.c                     # 任务入口：按 CAN1→CAN2 硬件依赖顺序启动各控制模块
├── Control/
│   ├── robot_config.h               # 整车实测几何尺寸、MIT 三态刚度、状态机阈值与 PID 参数
│   ├── Chasis_Ctrl.c/h              # 底盘控制线程 (200Hz, CAN1)：M3508×4 麦轮 + M3508×2 履带速度闭环
│   ├── Joint_Ctrl.c/h               # 关节控制线程 (50Hz, CAN2)：上电同步、模式钳位、前翻自救与斜坡平滑
│   ├── Motor/
│   │   ├── M3508_drv.c/h            # DJI M3508 + C620 电调 CAN1 电流控制驱动
│   │   └── DM4340_drv.c/h           # 达妙 DM4340 CAN2 MIT 阻抗模式驱动与弧度-角度双向映射
│   └── Algorithm/
│       ├── Climb_Ctrl.c/h           # 人机协同六级攀爬状态机（触阶确认 + Pitch 门控 + 变刚度）
│       ├── Attitude_Balance.c/h     # 准静态几何姿态配平与角速度阻尼（含软死区）
│       ├── mecanum_drv.c/h          # 机体/地面双坐标系麦克纳姆轮运动学逆解
│       └── pid_new.c/h              # 通用增强型 PID 控制器（团队公共库）
├── Communication/
│   └── uart_debug.c/h               # VOFA+ JustFloat 50Hz 串口波形上报（4 种调试视图）
└── docs/                            # 硬件踩坑、排障实录与控制设计文档
    ├── README.md                    # 模块接口与 STM32F7 双 CAN 初始化约束速查
    ├── System_Overview.md           # 整车硬件、四线程并发与控制策略总览
    ├── DM4340_PowerOn_Bug.md        # DM4340 上电首帧 CAN 竞争导致疯转过温 (0x0C) 排障全记录
    ├── Step_Contact_Detection.md    # 台阶接触检测四方案证伪演进（力矩阈值与三条 IMU 死路）
    ├── IMU_Balance.md               # 准静态几何姿态配平、对称防棘轮分配与前翻自救
    ├── Power_Saving.md              # 120W 功率上限约束下的分阶段关轮与软态省电分析
    └── VMC_Paper_Insights.md        # 四足 VMC 文献阅读与工程化取舍笔记
```

## 构建说明

将本目录挂载至对应 Firmament (`target/cuav/v5_plus`) 工程任务目录后执行：

```bash
scons -j10
```

> **STM32F7 双 CAN 初始化顺序铁律**：STM32F7 的 `CAN2` 为从控制器，共享 `CAN1` 滤波器组时钟与复位状态；`local_task.c` 中必须先调用 `Chasis_Ctrl_Init()`（初始化 `CAN1`），再调用 `Joint_Ctrl_Init()`（初始化 `CAN2`），否则 `CAN2` 无法接收 DM4340 反馈帧。
