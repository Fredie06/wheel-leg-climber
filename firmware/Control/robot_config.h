/**
 * @file    robot_config.h
 * @brief   四足麦轮-履带复合攀爬底盘实车标定参数配置
 *
 * 说明：
 *   本文件汇总整车几何尺寸、DM4340 MIT 三态阻抗参数、六级攀爬状态机阈值、
 *   M3508 速度环 PID 与 CAN 总线 ID 映射，均为 2026-05 实车攀爬两级台阶
 *   （20 cm + 15 cm）验证通过的真实标定值。
 */

#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

/* ======================== 1. 整车几何参数 (m) ======================== */

#define ROBOT_LEG_LENGTH            0.15f   /* 单腿摆臂长度 l (m) */
#define ROBOT_CHASSIS_LENGTH        0.40f   /* 前后关节安装轴距 (m)；45° 展开轮轴距 ≈ 0.612 m */
#define ROBOT_CHASSIS_WIDTH         0.296f  /* 左右轮距 W (m) */
#define ROBOT_WHEEL_RADIUS          0.076f  /* 152 mm 麦克纳姆轮半径 R (m) */
#define ROBOT_TRACK_RADIUS          0.035f  /* 中部辅助履带驱动轮半径 r (m) */
#define ROBOT_GEAR_RATIO            19.0f   /* M3508 减速比 (3591:187 ≈ 19:1) */

/* ======================== 2. IMU 姿态配平参数 ======================== */

#define ROBOT_PITCH_TARGET          8.0f    /* 底盘水平时实测 IMU pitch 安装偏置 (deg) */
#define ROBOT_ROLL_TARGET           0.0f    /* 底盘水平时实测 IMU roll 安装偏置 (deg) */
#define ROBOT_DEADZONE              2.5f    /* 姿态配平软死区下限 (deg)，低于此值不修正 */
#define ROBOT_RAMP_HI               7.0f    /* 姿态配平软死区上限 (deg)，2.5°~7.0° 线性渐入 */
#define ROBOT_KD_ATT_DEFAULT        0.0f    /* 模块静态初值；Joint_Ctrl_Init 启动后设为 ROBOT_JOINT_KD_ATT */

/* ======================== 3. 六级攀爬状态机参数 ======================== */

#define ROBOT_DEBOUNCE_CNT          5       /* 状态切换去抖计数 (50 Hz × 5 = 100 ms) */
#define ROBOT_ARRIVE_TOLERANCE      7.0f    /* 关节到位判定容差 ±7.0° */

/* 硬态增益 — IDLE / P1 / P4 / DONE（主动位置支撑） */
#define ROBOT_KP_DEFAULT            60.0f
#define ROBOT_KD_DEFAULT            12.0f
#define ROBOT_TFF_DEFAULT           0.0f

/* 软态增益 — P2 / P3 / P5（KP=0 纯速度阻尼，顺应台阶反推力被动折收） */
#define ROBOT_KP_SOFT               0.0f
#define ROBOT_KD_SOFT               0.5f
#define ROBOT_TFF_SOFT              0.0f

/* 辅助增益 — P2 / P5（前腿被动压过死点后施加小刚度防卡滞） */
#define ROBOT_KP_ASSIST             5.0f

/* IMU Pitch 水平门控 — 控制后腿何时允许卸力软化收起 */
#define ROBOT_PITCH_BASELINE        8.0f    /* 水平基准 pitch (deg) */
#define ROBOT_PITCH_DEVIATION       5.0f    /* 允许偏差 ±5.0°，即 [3°, 13°] 视为机身已搭平 */

/* 各阶段关节目标角与触发阈值 (deg，从车头 +x 逆时针起算) */
#define ROBOT_IDLE_ANGLE           -90.0f   /* P1 / IDLE 四腿竖直靠拢角 */
#define ROBOT_P2_DONE_ANGLE        -170.0f  /* P2 → P3 前腿被动折收完成角 */
#define ROBOT_P2_ASSIST_ANGLE      -92.0f   /* P2 前腿越过此角后开启 KP_ASSIST 辅助收拢 */
#define ROBOT_P2_ASSIST_TARGET     -190.0f  /* P2 前腿辅助收拢目标角 */
#define ROBOT_P2_PASSIVE_TARGET    -190.0f  /* P2 前腿软态目标角 */
#define ROBOT_P2_REAR_TARGET       -115.0f  /* P2 后腿硬态支撑角（防后翻） */
#define ROBOT_P3_DONE_ANGLE        -170.0f  /* P3 → P4 后腿折收完成角 */
#define ROBOT_P3_REAR_RETRACT      -195.0f  /* P3 Pitch 门控满足后，后腿完全收起目标角 */
#define ROBOT_P4_FRONT_TARGET      -110.0f  /* P4 前腿先主动下撑抬高车头 */
#define ROBOT_P4_REAR_TARGET       -145.0f  /* P4 前腿到位后，后腿跟进下撑抬升整车 */
#define ROBOT_P5_ASSIST_ANGLE      -115.0f  /* P5 二级台阶前腿辅助收拢触发角 */
#define ROBOT_P5_ASSIST_TARGET     -180.0f  /* P5 前腿辅助收拢目标角 */
#define ROBOT_P5_REAR_TARGET       -195.0f  /* P5 后腿软化收拢目标角 */
#define ROBOT_P5_DONE_ANGLE        -170.0f  /* P5 → DONE 四腿全部收拢登顶阈值 */

/* ======================== 4. 关节限位、斜坡与前翻自救 ======================== */

/* NORMAL 平地巡航模式标称关节角 (deg) */
#define ROBOT_J1_DEFAULT_ANGLE     -45.0f   /* 前左 */
#define ROBOT_J2_DEFAULT_ANGLE     -135.0f  /* 后左 */
#define ROBOT_J3_DEFAULT_ANGLE     -135.0f  /* 后右 */
#define ROBOT_J4_DEFAULT_ANGLE     -45.0f   /* 前右 */

/* NORMAL 模式安全钳位 (deg) — 避开 -90° 奇异陷阱区 */
#define ROBOT_NORMAL_FRONT_MIN     -75.0f
#define ROBOT_NORMAL_FRONT_MAX     -20.0f
#define ROBOT_NORMAL_REAR_MIN      -195.0f
#define ROBOT_NORMAL_REAR_MAX      -91.0f

/* CLIMB 模式机械限位钳位 (deg) — 允许跨过 -90° 大范围折收 */
#define ROBOT_CLIMB_FRONT_MIN      -190.0f
#define ROBOT_CLIMB_FRONT_MAX      -20.0f
#define ROBOT_CLIMB_REAR_MIN       -195.0f
#define ROBOT_CLIMB_REAR_MAX       -85.0f

/* 关节指令斜坡平滑步长 (deg / 20ms tick) */
#define ROBOT_RAMP_MAX_STEP         1.5f

/* NORMAL 下台阶前翻自救（Nose-Dive Protection） */
#define ROBOT_RESCUE_TRIGGER       -70.0f   /* pitch < -70° 触发两段式前腿自救 */
#define ROBOT_RESCUE_DEBOUNCE       5       /* 自救阶段到位去抖 (100 ms) */
#define ROBOT_RESCUE_PHASE1_ANGLE  -180.0f  /* 阶段 1：快速收前腿卸冲击 */
#define ROBOT_RESCUE_PHASE2_ANGLE  -45.0f   /* 阶段 2：重新撑起前腿恢复标称姿态 */
#define ROBOT_RESCUE_PHASE1_CLAMP  -190.0f
#define ROBOT_RESCUE_PHASE2_CLAMP  -75.0f
#define ROBOT_RESCUE_ARRIVE_TOL     7.0f

/* 平地模式各关节重力补偿前馈力矩 (N·m) */
#define ROBOT_T_FF_J1               3.425f
#define ROBOT_T_FF_J2              -1.84f
#define ROBOT_T_FF_J3               2.7f
#define ROBOT_T_FF_J4              -3.515f

/* 平地姿态阻尼增益（抑制下台阶瞬态俯仰冲击） */
#define ROBOT_JOINT_KD_ATT          0.15f

/* 上电等待 CAN2 反馈帧就绪的空窗 tick 数 (3 × 20 ms = 60 ms，防 BSS 全零抢跑) */
#define ROBOT_CAN_INIT_DELAY_TICKS  3

/* ======================== 5. DM4340 关节电机驱动映射 ======================== */

#define ROBOT_DM4340_KP_DEFAULT     50.0f
#define ROBOT_DM4340_KD_DEFAULT     10.0f
#define ROBOT_DM4340_TFF_DEFAULT    0.0f

/* 电机侧编码器弧度限位 (rad)，norm=0 → MIN，norm=1 → MAX */
#define ROBOT_J1_POS_MIN            4.3f
#define ROBOT_J1_POS_MAX            1.4f
#define ROBOT_J2_POS_MIN           -0.73f
#define ROBOT_J2_POS_MAX            1.05f
#define ROBOT_J3_POS_MIN           -0.32f
#define ROBOT_J3_POS_MAX           -2.20f
#define ROBOT_J4_POS_MIN           -0.95f
#define ROBOT_J4_POS_MAX            1.83f

/* 物理角度行程范围 (deg) */
#define ROBOT_FRONT_DEG_MIN        -190.0f
#define ROBOT_FRONT_DEG_MAX        -20.0f
#define ROBOT_REAR_DEG_MIN         -195.0f
#define ROBOT_REAR_DEG_MAX         -85.0f
#define ROBOT_FRONT_DEG_SPAN        170.0f  /* -20° - (-190°) */
#define ROBOT_REAR_DEG_SPAN         110.0f  /* -85° - (-195°) */

/* ======================== 6. 底盘麦轮与履带速度环 PID ======================== */

#define ROBOT_WHEEL_KP              7.0f
#define ROBOT_WHEEL_KI              0.005f
#define ROBOT_WHEEL_KD              0.05f
#define ROBOT_WHEEL_MAXOUT          16384.0f
#define ROBOT_WHEEL_DEADBAND        20.0f
#define ROBOT_WHEEL_INTEGRAL_LIMIT  1000.0f
#define ROBOT_WHEEL_DERIV_LPF_RC    0.005f

#define ROBOT_TRACK_KP              7.0f
#define ROBOT_TRACK_KI              0.005f
#define ROBOT_TRACK_KD              0.05f
#define ROBOT_TRACK_MAXOUT          16384.0f
#define ROBOT_TRACK_DEADBAND        20.0f
#define ROBOT_TRACK_INTEGRAL_LIMIT  1000.0f
#define ROBOT_TRACK_DERIV_LPF_RC    0.005f

/* ======================== 7. PID 堵转检测参数 (pid_new.c) ======================== */

#define ROBOT_PID_BLOCK_RATIO       0.001f
#define ROBOT_PID_BLOCK_ERR_RATIO   0.95f
#define ROBOT_PID_BLOCK_COUNT       500
#define ROBOT_PID_BLOCK_MIN_TARGET  1.0f

/* ======================== 8. CAN1 (M3508 + C620) 通信配置 ======================== */

#define ROBOT_CAN_TIMEOUT_MS        100

#define ROBOT_CAN_ID_WHEEL_BASE     0x200
#define ROBOT_CAN_ID_WHEEL_FB_MIN   0x201
#define ROBOT_CAN_ID_WHEEL_FB_MAX   0x204
#define ROBOT_CAN_ID_TRACK_BASE     0x1FF
#define ROBOT_CAN_ID_TRACK_FB_MIN   0x207
#define ROBOT_CAN_ID_TRACK_FB_MAX   0x208
#define ROBOT_CAN_ID_PULL           0x205
#define ROBOT_CAN_ID_MOVE_MIN       0x206
#define ROBOT_CAN_ID_MOVE_MAX       0x207

/* ======================== 9. VOFA+ 串口调试配置 ======================== */

#define ROBOT_DEBUG_MODE            4       /* 1=WHEEL, 2=JOINT, 3=IMU, 4=IMU_SPEED */
#define ROBOT_DEBUG_THREAD_DELAY_MS 50
#define ROBOT_DEBUG_SERIAL_NAME     "serial4"
#define ROBOT_DEBUG_BAUDRATE        57600

/* ======================== 10. IMU 航向安装偏置 ======================== */

#define ROBOT_IMU_YAW_OFFSET        (3.14159265f / 2.0f)

#endif /* ROBOT_CONFIG_H */
