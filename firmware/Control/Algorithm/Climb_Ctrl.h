/**
 * @file    Climb_Ctrl.h
 * @brief   攀爬状态机模块（纯逻辑，被 Joint_Ctrl 50Hz 调用）
 */

#ifndef CLIMB_CTRL_H
#define CLIMB_CTRL_H

#include "DM4340_drv.h"

/* ======================== 状态枚举 ======================== */

typedef enum {
    CLIMB_IDLE = 0,
    CLIMB_PHASE1_APPROACH,
    CLIMB_PHASE2_RETRACT,
    CLIMB_PHASE3_REAR_RETRACT,
    CLIMB_PHASE4_LIFT,
    CLIMB_PHASE5_FRONT_RETRACT,
    CLIMB_DONE,
} Climb_State_t;

/* ======================== 对外接口（遥控器调用） ======================== */

void          Climb_Ctrl_Init(void);
void          Climb_Ctrl_Start(void);
void          Climb_Ctrl_Contact(void);
void          Climb_Ctrl_Reset(void);
Climb_State_t Climb_Ctrl_Get_State(void);

/* ======================== 内部接口（仅 Joint_Ctrl 调用） ======================== */

Joint_Angle_t Climb_Step(DM4340_Feedback_t fb[4]);

#endif
