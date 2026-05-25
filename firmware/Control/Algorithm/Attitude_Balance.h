/**
 * @file    Attitude_Balance.h
 * @brief   IMU 姿态读取 + NORMAL 模式姿态修正量计算
 *
 * 订阅 ins_output，缓存 pitch/roll。Get_Delta() 返回纯姿态修正量（不含限位），
 * 由 Joint_Ctrl 负责叠加和钳位。
 *
 * 坐标约定（实测）：
 *   ins_data.theta = Roll (横滚)，车尾→车头看逆时针为正（右侧抬高）
 *   ins_data.phi   = Pitch (俯仰)，车头抬起为正
 */

#ifndef ATTITUDE_BALANCE_H
#define ATTITUDE_BALANCE_H

#include "DM4340_drv.h"  /* Joint_Angle_t */

void Attitude_Balance_Init(void);
void Attitude_Balance_Update(void);       /* 每 tick 调用，poll INS 并缓存 pitch/roll + 角速度 */
float Attitude_Balance_Get_Pitch_Deg(void);
float Attitude_Balance_Get_Roll_Deg(void);
void Attitude_Balance_Get_Delta(Joint_Angle_t* out_delta);  /* P + D 修正量，含角速度阻尼 */
void Attitude_Balance_Set_KD(float kd);   /* 设置角速度阻尼增益，默认 0.0 */

#endif
