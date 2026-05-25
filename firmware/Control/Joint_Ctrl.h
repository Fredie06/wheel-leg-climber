/**
 * @file    Joint_Ctrl.h
 * @brief   关节电机控制模块（DM4340 ×4, 50Hz, CAN2）
 */

#ifndef JOINT_CTRL_H
#define JOINT_CTRL_H

#include "DM4340_drv.h"

/* ======================== 模式 ======================== */

#define JOINT_MODE_NORMAL  0
#define JOINT_MODE_CLIMB   1

/* ======================== 初始化 ======================== */

void Joint_Ctrl_Init(void);

/* ======================== 模式切换（Climb_Ctrl 用） ======================== */

void     Joint_Ctrl_Set_Mode(uint8_t mode);
uint8_t  Joint_Ctrl_Get_Mode(void);

/* ======================== 增益设置（仅 Climb_Ctrl 调用） ======================== */

void Joint_Ctrl_Set_KP(uint8_t id, float kp);
void Joint_Ctrl_Set_KD(uint8_t id, float kd);
void Joint_Ctrl_Set_T_FF(uint8_t id, float t_ff);
void Joint_Ctrl_Set_All_Gains(float kp, float kd, float t_ff);

/* ======================== 指令同步（Climb_Ctrl Reset 用） ======================== */

void Joint_Ctrl_Sync_Cmd_To_Actual(void);

/* ======================== 数据读取（Chasis_Ctrl / 调试用） ======================== */

void Joint_Ctrl_Get_Joint_Angle(Joint_Angle_t* out);
void Joint_Ctrl_Get_Joint_Feedback(DM4340_Feedback_t out[4]);

/* ======================== 高度调节（平地模式遥控器用） ======================== */

void Joint_Ctrl_Set_Height_Offset(float offset_deg);
#endif
