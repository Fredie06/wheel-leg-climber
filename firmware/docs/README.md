# 控制模块接口与硬件约束速查

本目录汇总四足麦轮-履带复合底盘在实车联调中沉淀的架构说明、硬件踩坑与算法演进记录。

## 文档索引

| 文档 | 核心内容 |
| --- | --- |
| [System_Overview.md](System_Overview.md) | 整车双 CAN 拓扑、RT-Thread 四线程分工、控制数据流与六级状态机总览 |
| [DM4340_PowerOn_Bug.md](DM4340_PowerOn_Bug.md) | **【硬件排障】** 上电首 tick `CAN2` 空读与 BSS 段零值竞争导致关节疯转过温（`0x0C`）根因分析与修复 |
| [Step_Contact_Detection.md](Step_Contact_Detection.md) | **【方案证伪】** 实测证伪 1.8 N·m 力矩阈值与三种无 GPS 下 IMU 速度/加速度判停方案，定型人机协同触阶确认 |
| [IMU_Balance.md](IMU_Balance.md) | 平地准静态几何姿态配平、软死区渐入、对称防棘轮下沉与 `-70°` 前翻自救保护 |
| [Power_Saving.md](Power_Saving.md) | `600 W` 峰值估算 vs `120 W` 功率上限：按攀爬子阶段动态关停悬空轮与软态卸力方案 |
| [VMC_Paper_Insights.md](VMC_Paper_Insights.md) | VMC 文献阅读笔记及向准静态几何配平退化的工程取舍 |

---

## 1. STM32F7 双 CAN 初始化顺序约束

CUAV V5+ 主控为 STM32F7，`CAN1` 为主控制器（Bank 0），`CAN2` 为从控制器（Bank 14）。**`CAN1` 处于复位态时 `CAN2` 接收滤波器无法工作**，因此在 [`../local_task.c`](../local_task.c) 中必须严格保持：

```c
Chasis_Ctrl_Init();   /* 1. 先打开主控制器 CAN1 (M3508 × 6, 200Hz) */
Joint_Ctrl_Init();    /* 2. 再打开从控制器 CAN2 (DM4340 × 4, 50Hz) */
```

---

## 2. 遥控桥接与外部调用接口

遥控线程（100 Hz，订阅 `uMCN` `rc_channels`）通过以下 5 个核心接口驱动底盘与攀爬状态机：

| 接口函数 | 所属模块 | 职责说明 |
| --- | --- | --- |
| `Chasis_Wheel_Ctrl_Set_Speed(vx, vy, omega)` | `Chasis_Ctrl` | 设置四轮麦轮合成速度（`m/s`, `rad/s`，支持机体/地面坐标系切换） |
| `Chasis_Track_Ctrl_Set_Speed(speed)` | `Chasis_Ctrl` | 设置中部双履带推进线速度（`m/s`） |
| `Climb_Ctrl_Start()` | `Climb_Ctrl` | 切入攀爬模式并推进 `IDLE → P1`（四腿硬态靠拢至 `-90°`） |
| `Climb_Ctrl_Contact()` | `Climb_Ctrl` | 操作手触阶确认：驱动 `P1 → P2`（一级触阶）与 `P4 → P5`（二级触阶） |
| `Climb_Ctrl_Reset()` | `Climb_Ctrl` | 任意阶段紧急中止攀爬并平滑复位回 `IDLE / NORMAL` |

---

## 3. DM4340 关节控制与机械限位速查

DM4340 运行于电机固件内置 **MIT 阻抗模式**：

$$\tau = K_p (\theta_{\text{ref}} - \theta) + K_d (\dot{\theta}_{\text{ref}} - \dot{\theta}) + \tau_{\text{ff}}$$

### 三态阻抗参数（定义于 [`../Control/robot_config.h`](../Control/robot_config.h)）

| 状态 | `KP` | `KD` | `T_FF` | 典型工作阶段与物理作用 |
| --- | ---: | ---: | ---: | --- |
| **硬态（主动支撑）** | `60.0` | `12.0` | `0.0` | `IDLE / P1 / P4 / DONE` 主动定位与撑起整车 |
| **软态（纯阻尼顺应）** | `0.0` | `0.5` | `0.0` | `P2 / P3 / P5` 卸除位置刚度，顺应台阶推力被动折收 |
| **辅助态（防卡滞）** | `5.0` | `12.0` / `0.5` | `0.0` | `P2 / P5` 前腿被动折过死点后轻推收拢到底 |

### 四腿标定机械限位与重力前馈

| 关节编号 | 安装位置 | 物理收缩角 | 物理伸展角 | 编码器 `POS_MIN` | 编码器 `POS_MAX` | 平地 `T_FF` |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| `J1` | 前左 | `-190°` | `-20°` | `4.30 rad` | `1.40 rad` | `+3.425 N·m` |
| `J2` | 后左 | `-85°` | `-195°` | `-0.73 rad` | `1.05 rad` | `-1.840 N·m` |
| `J3` | 后右 | `-85°` | `-195°` | `-0.32 rad` | `-2.20 rad` | `+2.700 N·m` |
| `J4` | 前右 | `-190°` | `-20°` | `-0.95 rad` | `1.83 rad` | `-3.515 N·m` |

> **斜坡平滑（Ramp）**：`Joint_Ctrl_Entry` 输出端对关节目标角施加 `ROBOT_RAMP_MAX_STEP = 1.5° / tick`（`75°/s`）斜坡限幅，结合上电前 3 tick（60 ms）禁发保护，彻底消除上电与状态切换瞬间的电流冲击。
