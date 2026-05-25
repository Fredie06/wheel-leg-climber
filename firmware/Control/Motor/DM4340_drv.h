/**
 * @file    DM4340_drv.h
 * @brief   DM4340 MIT 模式 CAN 驱动
 *
 * 控制帧: CAN ID = SlaveID, 8B 大端, pos(16)+vel(12)+kp(12)+kd(12)+t_ff(12)
 * 反馈帧: CAN ID = MasterID(0x10), D[0]=错误码|SlaveID, D[1:2]=pos, D[3:4h]=vel, D[4l:5]=tau, D[6:7]=温度
 * 使能帧: [FF FF FF FF FF FF FF FC], 失能帧: [FF FF FF FF FF FF FF FD]
 * 控制律: τ = KP×(pos_tar - pos_act) + KD×(vel_tar - vel_act) + T_FF
 */

#ifndef DM4340_DRV_H
#define DM4340_DRV_H

#include <stdint.h>
#include <firmament.h>
#include "../robot_config.h"

/* ======================== CAN ID ======================== */

#define DM4340_MASTER_ID    0x10

/* 参数范围，与电机固件 float_to_uint/uint_to_float 映射基准一致 */
#define DM4340_P_MIN   -12.5f
#define DM4340_P_MAX    12.5f
#define DM4340_V_MIN   -6.0f
#define DM4340_V_MAX    6.0f
#define DM4340_KP_MAX   500.0f
#define DM4340_KD_MAX   5.0f
#define DM4340_T_MIN   -18.0f
#define DM4340_T_MAX    18.0f
#define DM4340_KP_DEFAULT  ROBOT_DM4340_KP_DEFAULT
#define DM4340_KD_DEFAULT  ROBOT_DM4340_KD_DEFAULT
#define DM4340_T_FF_DEFAULT ROBOT_DM4340_TFF_DEFAULT

/* 机械限位 (rad), norm=0→min, norm=1→max */
#define DM4340_J1_POS_MIN   ROBOT_J1_POS_MIN
#define DM4340_J1_POS_MAX   ROBOT_J1_POS_MAX
#define DM4340_J2_POS_MIN   ROBOT_J2_POS_MIN
#define DM4340_J2_POS_MAX   ROBOT_J2_POS_MAX
#define DM4340_J3_POS_MIN   ROBOT_J3_POS_MIN
#define DM4340_J3_POS_MAX   ROBOT_J3_POS_MAX
#define DM4340_J4_POS_MIN   ROBOT_J4_POS_MIN
#define DM4340_J4_POS_MAX   ROBOT_J4_POS_MAX

/* 物理角度限位 (deg) */
#define DM4340_FRONT_DEG_MIN ROBOT_FRONT_DEG_MIN
#define DM4340_FRONT_DEG_MAX ROBOT_FRONT_DEG_MAX
#define DM4340_REAR_DEG_MIN  ROBOT_REAR_DEG_MIN
#define DM4340_REAR_DEG_MAX  ROBOT_REAR_DEG_MAX

/* ======================== 数据结构 ======================== */

typedef struct {
    uint8_t  id;            /* D[0]低4位: SlaveID                 */
    uint8_t  error;         /* D[0]高4位: 错误码                  */
    float    pos;           /* 位置 (rad)                         */
    float    speed;         /* 速度 (rad/s)                       */
    float    tau;           /* 力矩 (Nm)                          */
    uint8_t  temp_mos;      /* MOS温度 (°C)                       */
    uint8_t  temp_rotor;    /* 线圈温度 (°C)                      */
} DM4340_Feedback_t;

typedef struct {
    float deg1, deg2, deg3, deg4;   /* 四关节物理角度 (deg) */
} Joint_Angle_t;

/* ======================== 坐标映射 ======================== */

float DM4340_NormToPos(uint8_t id, float norm);       /* 归一化 0~1 → rad       */
float DM4340_DegToPos(uint8_t id, float deg);         /* 物理角度 deg → rad     */
float DM4340_PosToDeg(uint8_t id, float pos);         /* rad → 物理角度 deg      */

/* ======================== MIT 控制 ======================== */

/** @brief 发送单电机 MIT 控制帧 */
void DM4340_MIT_Ctrl(rt_device_t can_dev, uint8_t id,
                     float pos, float vel, float kp, float kd, float t_ff);
void DM4340_Set_All_Norm(rt_device_t can_dev,
                         float n1, float n2, float n3, float n4, float vel_ff);
void DM4340_Set_All_Deg(rt_device_t can_dev,
                        Joint_Angle_t* deg, float vel_ff);

/* ======================== 运行时增益 ======================== */

void DM4340_Set_KP(uint8_t id, float kp);
void DM4340_Set_KD(uint8_t id, float kd);
void DM4340_Set_T_FF(uint8_t id, float t_ff);
void DM4340_Set_All_Gains(float kp, float kd, float t_ff);

/* ======================== 使能 ======================== */

void DM4340_Enable(rt_device_t can_dev, uint8_t id);
void DM4340_Disable(rt_device_t can_dev, uint8_t id);
void DM4340_Enable_All(rt_device_t can_dev);

/* ======================== 反馈读取 ======================== */

fmt_err_t DM4340_Read_Feedback(rt_device_t can_dev, uint8_t expect_id,
                                DM4340_Feedback_t* fb);
void DM4340_Read_All_Feedback(rt_device_t can_dev, DM4340_Feedback_t fb[4]);

#endif
