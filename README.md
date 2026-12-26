# Wheel-Leg Climber — 四足麦轮-履带复合攀爬底盘控制系统

> **STM32F7 · RT-Thread · 双 CAN 十电机实时协同 · 准静态几何姿态配平 · 人机协同六级变刚度攀爬状态机**  
> 四条独立摆角腿（DM4340 MIT 阻抗驱动）+ 四轮麦克纳姆轮全向驱动 + 中部双履带辅助推进，实车稳定连续翻越 **20 cm + 15 cm** 两级台阶。

<div align="center">
<table>
  <tr>
    <th align="center">连续攀爬两级台阶（20 cm + 15 cm）</th>
    <th align="center">连续下两级台阶（俯仰角速度阻尼防前翻）</th>
  </tr>
  <tr>
    <td align="center"><img src="assets/climb_up.gif" height="256" alt="连续攀爬两级台阶实拍"></td>
    <td align="center"><img src="assets/climb_down.gif" height="256" alt="连续下两级台阶实拍"></td>
  </tr>
  <tr>
    <td align="center"><sub>触阶确认 + MIT 硬/软/辅助三态刚度切换 + IMU Pitch 水平门控收后腿</sub></td>
    <td align="center"><sub>准静态几何姿态配平 + 角速度阻尼抑制前倾冲击 + 前翻自救保护</sub></td>
  </tr>
</table>
</div>

---

## 一、系统硬件与双 CAN 总线拓扑

整车搭载 **10 台无刷电机**，按控制带宽与协议拆分至 STM32F7（CUAV V5+ / Firmament）两条独立 CAN 总线，在 **120 W 底盘功率上限**约束下协同运行：

<div align="center">
  <img src="assets/hardware_topology.svg" width="840" alt="双 CAN 硬件与实时总线拓扑图">
</div>

| 子系统 | 硬件型号 | 数量 | 总线与频率 | 控制模式与职责 |
| --- | --- | :---: | --- | --- |
| **摆角关节** | 达妙 DM4340 | 4 | `CAN2` · 50 Hz | MIT 阻抗模式：硬态主动支撑 / 软态纯阻尼顺应 / 辅助防卡滞 |
| **全向轮毂** | DJI M3508 + C620 | 4 | `CAN1` · 200 Hz | 速度闭环 PID，负责平地全向移动与攀爬推进 |
| **辅助履带** | DJI M3508 + C620 | 2 | `CAN1` · 200 Hz | 速度闭环 PID，提供台阶棱边攀附推进力 |
| **姿态与遥控** | 板载 IMU (`cf_ins`) + `uMCN` RC | — | 50 Hz / 100 Hz | 俯仰/横滚姿态门控与配平；拨杆切换模式与速度档位 |

> 精确几何尺寸、MIT 阻抗增益、PID 系数与各阶段角度阈值统一维护在 [`firmware/Control/robot_config.h`](firmware/Control/robot_config.h) 中。

---

## 二、软件并发架构与核心控制设计

### 1. RT-Thread 四线程分工

| 线程 / 模块 | 周期 | 核心职责 |
| --- | :---: | --- |
| `joint_ctrl` ([`Joint_Ctrl.c`](firmware/Control/Joint_Ctrl.c)) | 50 Hz | 上电 CAN 反馈同步防抢跑、调用攀爬状态机或平地姿态配平、双模式限位钳位、前翻自救与斜坡平滑输出 |
| `chasis_ctrl` ([`Chasis_Ctrl.c`](firmware/Control/Chasis_Ctrl.c)) | 200 Hz | 机体/地面双坐标系麦轮逆运动学解算、6 路 M3508 速度 PID 闭环与电流帧发送 |
| `remote`（`app_remote` / `drv_remote`） | 100 Hz | 订阅 `uMCN` 遥控话题，处理摇杆死区、底盘升降偏移、攀爬启停与 `Contact` 触阶确认指令 |
| `uart_debug` ([`uart_debug.c`](firmware/Communication/uart_debug.c)) | 50 Hz | VOFA+ `JustFloat` 实时波形流输出（支持麦轮转速、关节力矩、IMU 姿态、速度积分 4 种视图切换） |

### 2. 人机协同六级变刚度攀爬状态机（[`Climb_Ctrl.c`](firmware/Control/Algorithm/Climb_Ctrl.c)）

遵循**“被动顺应优先，能靠台阶反推绝不让关节电机硬顶”**的原则：在实测证伪单一力矩阈值（易受地面摩擦与腿角干扰误触发）及无 GPS 下 IMU 速度积分方案后，采用**操作手两次视觉触阶确认 + 其余阶段角度/IMU Pitch 水平门控自动流转**：

```mermaid
flowchart LR
    IDLE["IDLE 平地巡航"] -->|"切入攀爬"| P1["P1 四腿硬态靠拢"]
    P1 -->|"操作手一级触阶确认"| P2["P2 前软后硬被动折收"]
    P2 -->|"前腿收拢到位并去抖"| P3["P3 Pitch 水平门控自动收后腿"]
    P3 -->|"后腿收拢到位并去抖"| P4["P4 四腿分步主动撑起"]
    P4 -->|"操作手二级触阶确认"| P5["P5 二级折收与水平门控收尾"]
    P5 -->|"四腿到位并去抖"| DONE["DONE 登顶保持"]
```

### 3. 平地准静态几何姿态配平与前翻自救（[`Attitude_Balance.c`](firmware/Control/Algorithm/Attitude_Balance.c)）

- **准静态几何姿态配平 + 角速度阻尼**：针对 DM4340 内置 MIT 阻抗环架构，经线性软死区过滤小幅抖动后，按对称高度逆解分配四腿角度修正（消除单向修正导致的车身累积下沉“棘轮效应”），并叠加陀螺仪角速度阻尼抑制下台阶瞬态前倾冲击。
- **两段式前翻自救（Nose-Dive Protection）**：平地或下台阶过程中一旦监测到机身严重前倾，立即接管平衡输出，先快速收起前腿卸除翻转力矩，再重新撑起恢复平地标称姿态。

---

## 三、工程排障实录与理论推导导航

实车调试中踩过的真实硬件坑、被证伪的废方案与力学推导均完整归档于仓内文档：

| 专题文档 | 解决的核心工程问题 |
| --- | --- |
| [**DM4340 上电疯转过温 (`0x0C`) 排障实录**](firmware/docs/DM4340_PowerOn_Bug.md) | 定位首 tick `CAN2` 反馈未到、`joint_fb` 读取 BSS 段全 `0` 映射为 `-190°` 并被斜坡发生器锁存放大导致堵转夹手的完整破案过程 |
| [**台阶接触检测四方案证伪演进**](firmware/docs/Step_Contact_Detection.md) | 记录 1.8 N·m 关节力矩检测与三条 IMU 加速度/速度判停死路的实测失败数据，阐明人机协同触阶 + Pitch 门控的工程取舍 |
| [**从任务空间 VMC 到准静态几何配平的退化推导**](docs/theory/vmc_derivation.md) | 推导单腿雅可比、标准 $J^T F$ 任务空间 VMC 与实车准静态几何逆解的等价退化条件及 `kd_att` 量纲分析 |
| [**矢状面加速负载转移与功率控制**](docs/theory/force_distribution.md) | 建立 Newton-Euler 加速工况前后轮法向力转移模型（$a_x = 3\text{ m/s}^2$ 时后轮载荷升至 66%），配合 [120W 省电策略](firmware/docs/Power_Saving.md) 压降峰值功耗 |
| [**实车标定参数与系统总览**](firmware/docs/System_Overview.md) | 双 CAN 初始化主从硬件约束、四线程数据流与 [实车整定参数速查表](docs/experiments/bench_log.md) |

---

## 四、目录结构与快速集成

```text
wheel-leg-climber/
├── assets/                          # 实车上下两级台阶演示动图
├── docs/
│   ├── theory/                      # 准静态几何配平退化推导 & 矢状面法向力分配模型
│   └── experiments/bench_log.md     # 实车几何、MIT 阻抗与姿态标定参数记录
└── firmware/                        # STM32F7 (CUAV V5+ / Firmament) 嵌入式控制源码
    ├── local_task.c                 # 任务启动入口（严格保证 CAN1 先于 CAN2 初始化）
    ├── Control/
    │   ├── robot_config.h           # 全车 110+ 项实车标定参数汇总头文件（开箱即编译）
    │   ├── Chasis_Ctrl.c/h          # 200Hz M3508×6 麦轮+履带速度闭环
    │   ├── Joint_Ctrl.c/h           # 50Hz DM4340×4 关节主循环、限位钳位与前翻自救
    │   ├── Motor/                   # M3508 (C620) 与 DM4340 (MIT) CAN 底层驱动
    │   └── Algorithm/               # 六级攀爬状态机、几何姿态配平、麦轮逆解与通用 PID
    ├── Communication/uart_debug.c/h # 50Hz VOFA+ JustFloat 调试数据流
    └── docs/                        # 硬件排障记录与接口速查手册
```

**编译方式**：将 `firmware/` 放入对应 Firmament 飞控/主控工程（`target/cuav/v5_plus`）任务层目录，所有实车标定参数已内置于 [`firmware/Control/robot_config.h`](firmware/Control/robot_config.h)，直接编译即可：

```bash
scons -j10
```

---

## 五、代码归属与致谢

| 模块 | 归属 | 说明 |
| --- | :---: | --- |
| `Joint_Ctrl` / `Climb_Ctrl` / `Attitude_Balance` | **本人独立完成** | 50Hz 关节主循环、前翻自救、人机协同六级攀爬状态机、准静态几何姿态配平 |
| `Chasis_Ctrl` / `mecanum_drv` | **本人独立完成** | 200Hz 麦轮+履带双驱速度闭环、机体/地面双坐标系麦轮运动学逆解 |
| `DM4340_drv` / `M3508_drv` / `uart_debug` | **本人独立完成** | DM4340 MIT 模式 CAN2 驱动、M3508+C620 CAN1 驱动、VOFA+ 调试协议输出 |
| `app_remote` / `drv_remote` | **本人独立完成** | 100Hz 遥控通道解析与底盘/攀爬控制桥接（本人独立重写实现，因耦合底层飞控框架未单独拆入本仓） |
| `pid_new` | 团队公共库 | HERO 战队通用增强型 PID 控制模块 |
| 整车机械结构 | 队友设计 | 四足摆臂 + 麦轮 + 中部辅助履带复合机械构型 |
