/**
 * @file    Chasis_Ctrl.h
 * @brief   底盘控制模块（M3508 ×4 麦轮 + ×2 履带, 5ms 周期）
 */

#ifndef CHASIS_CTRL_H
#define CHASIS_CTRL_H

#include "M3508_drv.h"

/* ======================== 对外接口 ======================== */

void Chasis_Ctrl_Init(void);

/* 遥控器接口 */
void Chasis_Wheel_Ctrl_Set_Speed(float vx, float vy, float omega);
void Chasis_Track_Ctrl_Set_Speed(float speed);

/* 调试接口 */
void Chasis_Ctrl_Get_Wheel_Feedback(M3508_Feedback_t out[4]);
void Chasis_Ctrl_Get_Wheel_Target_Speed(int16_t out[4]);
void Chasis_Ctrl_Get_Track_Feedback(M3508_Feedback_t out[2]);
void Chasis_Ctrl_Get_Track_Target_Speed(int16_t out[2]);
void Chasis_Ctrl_Get_Mecanum_Speed(float speed[3]);

#endif
