# CUAV V5+ Tasks

## 目录结构

```
tasks/
├── local_task.c              # 任务入口
├── .claude/CLAUDE.md         # AI 协作规则
├── Control/
│   ├── Chasis_Ctrl.c/h       # 底盘控制（M3508 轮式+履带速度闭环, 200Hz）
│   ├── Joint_Ctrl.c/h        # 关节控制（DM4340 MIT 模式, NORMAL/CLIMB 双模式, 50Hz）
│   ├── Climb_Ctrl.c/h        # 攀爬状态机（纯逻辑，被 Joint_Ctrl 调用）
│   ├── Motor/                # 电机底层驱动
│   │   ├── M3508_drv.c/h     #   DJI M3508 + C620 电调（CAN1 电流控制）
│   │   ├── DM4340_drv.c/h    #   DM4340 MIT 模式（CAN2 位置/速度/力矩控制）
│   │   └── A4315_drv.c/h     #   A4315 电机驱动
│   ├── Algorithm/            # 控制算法
│   │   ├── pid_new.c/h       #   PID 控制器
│   │   └── mecanum_drv.c/h   #   麦轮运动学速度解算
│   └── SConscript
├── Communication/
│   ├── uart_debug.c/h        # 串口调试输出（JustFloat → VOFA+）
│   ├── app_remote.c/h         # 遥控器应用层（通道注册/映射/拨杆处理）
│   ├── drv_remote.c/h         # 遥控器驱动层（uMCN 订阅/解析/滤波）
│   └── SConscript
├── docs/
│   ├── README.md             # 本文档
│   ├── MIT.md                # MIT 控制模式详解
│   ├── Climb_Ctrl.md         # 攀爬状态机设计
│   ├── RC_Guide.md           # 遥控器对接指南（给遥控器同学）
│   └── Statics_Derivation.md  # 静力学推导与 T_FF 计算
└── SConscript
```

---

## 硬件注意事项

### CAN 初始化顺序（STM32F7 双 CAN 依赖）

CUAV V5+ 使用 STM32F7，CAN1 为主控制器（bank 0），CAN2 为从控制器（bank 14）。**CAN1 处于复位状态时 CAN2 会被强制复位**，导致 CAN2 寄存器写入无效。

因此在 `local_task.c` 中 **CAN1 外设必须先于 CAN2 初始化**：

```c
Chasis_Ctrl_Init();   /* CAN1 (M3508) — master，必须先初始化 */
Joint_Ctrl_Init();    /* CAN2 (DM4340) — slave，必须在 CAN1 之后  */
```

如果顺序颠倒，CAN2 无法接收反馈帧，表现为关节电机使能正常但数据不回传。

---

## 遥控器对接速查

遥控器同学只需关心 **4 个函数**，详见 [RC_Guide.md](RC_Guide.md)：

| 函数 | 所属模块 | 说明 |
|------|----------|------|
| `Chasis_Wheel_Ctrl_Set_Speed(vx, vy, omega)` | Chasis_Ctrl | 设置麦轮合成速度 (m/s, rad/s) |
| `Chasis_Track_Ctrl_Set_Speed(speed)` | Chasis_Ctrl | 设置履带线速度 (m/s) |
| `Climb_Ctrl_Start()` | Climb_Ctrl | 开始攀爬（IDLE → P1） |
| `Climb_Ctrl_Reset()` | Climb_Ctrl | 终止攀爬（任意状态 → IDLE） |

关节电机在攀爬时由 Climb_Ctrl 全自动控制，遥控器不需要干预。

---

## 底盘电机 (M3508 + C620 电调)

M3508 通过 C620 电调以 CAN 总线控制，采用**电流（转矩）闭环**。上层 Chasis_Ctrl 封装了速度闭环 PID，用户只需设置目标线速度。

### 外部接口

| 函数 | 说明 |
|------|------|
| `Chasis_Ctrl_Init()` | 初始化：打开 CAN1 → 初始化 6 路 PID → 启动 200Hz 控制线程 |
| `Chasis_Wheel_Ctrl_Set_Speed(vx, vy, omega)` | **遥控器接口**：设置底盘麦轮合成速度 (m/s, rad/s) |
| `Chasis_Track_Ctrl_Set_Speed(speed)` | **遥控器接口**：设置履带线速度 (m/s)，两条履带同速 |
| `Chasis_Ctrl_Get_Wheel_Feedback(out[4])` | 调试：获取四轮反馈 (`M3508_Feedback_t[4]`) |
| `Chasis_Ctrl_Get_Track_Feedback(out[2])` | 调试：获取履带反馈 (`M3508_Feedback_t[2]`) |
| `Chasis_Ctrl_Get_Wheel_Target_Speed(out[4])` | 调试：获取四轮目标转速 (RPM) |
| `Chasis_Ctrl_Get_Track_Target_Speed(out[2])` | 调试：获取履带目标转速 (RPM) |
| `Chasis_Ctrl_Get_Mecanum_Speed(speed[3])` | 调试：获取当前合成速度指令 `{vx, vy, omega}` |

### 数据流

```
遥控器线程                    Chasis_Ctrl 线程 (200Hz)
─────────                    ──────────────────────
Set_Wheel_Speed() ──mutex──→ chasis_vx/vy/omega ──→ Mecanum_Speed_Calc() ──→ PID ──→ CAN1
Set_Track_Speed() ──mutex──→ track_speed ──→ Track_Speed_Update() ──→ PID ──→ CAN1
```

麦轮解算使用固定 45° 关节角度，独立于实际关节状态。

### 反馈数据结构

```c
typedef struct {
    int16_t angle;        // 转子机械位置 0~8191
    int16_t speed;        // 电机侧转速 (rpm)，减速前
    int16_t current;      // 实际转矩电流
    uint8_t temperature;  // 电调温度 (°C)
} M3508_Feedback_t;
```

---

## 关节电机 (DM4340)

DM4340 使用 **MIT 模式**通过 CAN 总线进行位置控制。控制律由电机固件内部执行：

> **τ = KP × (pos_tar − pos_act) + KD × (vel_tar − vel_act) + T_FF**

默认参数：KP = 50 Nm/rad, KD = 10 Nm/(rad/s), T_FF = 0 Nm。

当前 NORMAL 模式 T_FF 前馈力矩（临时值，装车后需重新标定）：

| 电机 | T_FF (Nm) | 说明 |
|------|-----------|------|
| J1 (前左) | 3.425 | `T_FF_J1` |
| J2 (后左) | -1.84 | `T_FF_J2` |
| J3 (后右) | 3.0 | `T_FF_J3` |
| J4 (前右) | -3.515 | `T_FF_J4` |

定义于 `Joint_Ctrl.c` 顶部宏，修改时改宏即可。

静力学推导见 [Statics_Derivation.md](Statics_Derivation.md)，其中给出了 T_FF 的理论公式和实测参数。

详细原理见 [MIT.md](MIT.md)。

### 双模式设计

| 模式 | 枚举值 | 行为 |
|------|--------|------|
| `JOINT_MODE_NORMAL` | 0 | 从实际角度 ramp 到默认角度 `{-45°, -135°, -135°, -45°}`，到位后锁死 |
| `JOINT_MODE_CLIMB` | 1 | 调用 `Climb_Step()` 状态机，自动切换目标和增益 |

模式切换由 Climb_Ctrl 内部管理（Start → CLIMB, DONE/Reset → NORMAL），遥控器通过 `Climb_Ctrl_Start/Reset` 间接控制，不需要直接调用 `Set_Mode`。

### 外部接口

| 函数 | 说明 |
|------|------|
| `Joint_Ctrl_Init()` | 初始化：打开 CAN2 → 创建 50Hz 关节控制线程 |
| `Joint_Ctrl_Set_Mode(mode)` | 切换 NORMAL/CLIMB 模式 |
| `Joint_Ctrl_Get_Mode()` | 查询当前模式 |
| `Joint_Ctrl_Get_Joint_Angle(out)` | **Chasis_Ctrl 调用**：读取四关节当前物理角度（麦轮解算用） |
| `Joint_Ctrl_Get_Joint_Feedback(out[4])` | 调试：读取四关节原始反馈（pos/speed/tau/temp） |
| `Joint_Ctrl_Set_KP/KD/T_FF(id, val)` | **Climb_Ctrl 调用**：单独设置指定关节的 MIT 增益 |
| `Joint_Ctrl_Set_All_Gains(kp, kd, t_ff)` | **Climb_Ctrl 调用**：批量设置全部关节的 MIT 增益 |

### 斜坡发生器 (ramp)

`Joint_Ctrl_Entry` 中内置 ramp 逻辑，每 tick 最大步进 3°：

- **上电**：`joint_cmd` 从实际角度 ramp 到默认角度，平滑站立
- **NORMAL 模式**：到位后差≈0，ramp 无实际影响，关节锁死
- **CLIMB 主动运动** (P1/P4a/P5)：ramp 平滑过渡，避免角度跳变产生电流冲击
- **CLIMB 被动收缩** (P2/P3/P4b/P4c)：跳过 ramp，target 直接跳到位，用大误差产生 MIT 弹力

### 底层驱动接口 (DM4340_drv)

| 函数 | 说明 |
|------|------|
| `DM4340_Enable_All(can_dev)` | 使能全部 4 个电机（每周期调用，防止自动失能） |
| `DM4340_MIT_Ctrl(can_dev, id, pos, vel, kp, kd, t_ff)` | 发送 MIT 控制帧（底层单电机） |
| `DM4340_Set_All_Deg(can_dev, deg, vel_ff)` | 物理角度批量设置 4 个电机目标 |
| `DM4340_Set_All_Norm(can_dev, n1,n2,n3,n4, vel_ff)` | 归一化值批量设置 4 个电机目标 |
| `DM4340_Read_All_Feedback(can_dev, fb[4])` | 非阻塞读取全部电机反馈 |
| `DM4340_DegToPos(id, deg)` | 物理角度 → 弧度位置 |
| `DM4340_PosToDeg(id, pos)` | 弧度位置 → 物理角度 |

### 机械限位

| 电机 | 收缩 (deg) | 伸展 (deg) | 收缩 (rad) | 伸展 (rad) |
|------|-----------|-----------|-----------|-----------|
| 1 号 (前左) | -190° | -20° | 4.3 | 1.4 |
| 2 号 (后左) | -85° | -195° | -0.73 | 1.05 |
| 3 号 (后右) | -85° | -195° | -0.32 | -2.20 |
| 4 号 (前右) | -190° | -20° | -0.95 | 1.83 |

---

## 攀爬状态机 (Climb_Ctrl)

Climb_Ctrl 是**纯逻辑模块**，无线程、不碰 CAN。被 `Joint_Ctrl_Entry` 以 50Hz 调用，根据当前状态分发目标角度和 MIT 增益。被动收缩依靠 MIT 弹性（目标设远 + 低 KP + T_FF，车重自然推进）。

详细设计见 [Climb_Ctrl.md](Climb_Ctrl.md)。

### 状态流转

```
IDLE → P1 → P2 → P3 → P4(3子) → P5(2子) → DONE
```

| 阶段 | 动作 | ramp | 增益 |
|------|------|------|------|
| **P1** | 四腿到 -90°，到位后前变软 | 是 | 默认→前软 |
| **P2** | 前软，被动缩 | 否 | 前软 |
| **P3** | 全软，被动缩 | 否 | 全软 |
| **P4a** | 前腿主动抬至 -130° | 是 | 前硬后软 |
| **P4b** | 前变软，怼第二级 | 否 | 全软 |
| **P4c** | 全车推进 | 否 | 全软 |
| **P5** | 先前→后依次复位到 -90° | 是 | 默认 |
| **DONE** | 保持，切回 NORMAL 模式 | 是 | 默认 |

### 对外接口

| 函数 | 说明 |
|------|------|
| `Climb_Ctrl_Init()` | 初始化状态机，默认 IDLE + NORMAL 模式 |
| `Climb_Ctrl_Start()` | **遥控器**：开始攀爬（IDLE → P1） |
| `Climb_Ctrl_Reset()` | **遥控器**：终止攀爬（任意 → IDLE） |
| `Climb_Ctrl_Get_State()` | **遥控器/调试**：查询当前状态 |

`Climb_Step` 和 `Climb_Use_Ramp` 是内部接口，仅 Joint_Ctrl 调用，遥控器无需关心。

### 攀爬时控制分工

| 子系统 | 控制方 | 方式 |
|--------|--------|------|
| 关节电机 (DM4340 ×4) | Climb_Ctrl 自动 | 状态机分发目标 + 增益 + ramp |
| 麦轮 (M3508 ×4) | 操作手遥控 | `Chasis_Wheel_Ctrl_Set_Speed()` |
| 履带 (M3508 ×2) | 操作手遥控 | `Chasis_Track_Ctrl_Set_Speed()` |

---

## 构建

```powershell
scons -j10
python .\uploader.py
```
