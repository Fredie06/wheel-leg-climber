/**
 * @file    Joint_Ctrl.c
 * @brief   关节电机控制模块（50Hz, CAN2, DM4340 MIT模式）
 *
 * 参数配置：见 Control/robot_config_template.h → robot_config.h
 */
#include <firmament.h>
#include "hal/can/can.h"
#include "module/task_manager/task_manager.h"
#include "DM4340_drv.h"
#include "Joint_Ctrl.h"
#include "Climb_Ctrl.h"
#include "Attitude_Balance.h"
#include "../robot_config.h"
#include <math.h>

/* forward prototype for ramp helper to avoid implicit declaration */
static float joint_ramp_step(float cur, float tgt, float max_step);

#define CLAMP(v,lo,hi) ((v)<(lo)?(lo):(v)>(hi)?(hi):(v))

static rt_device_t          can_dev                = RT_NULL;
static rt_thread_t          joint_thread           = RT_NULL;
static rt_mutex_t           joint_mutex            = RT_NULL;
static rt_sem_t             tick_sem               = RT_NULL;
static rt_timer_t           tick_timer             = RT_NULL;

static Joint_Angle_t        joint_default_target   = {
    ROBOT_J1_DEFAULT_ANGLE, ROBOT_J2_DEFAULT_ANGLE,
    ROBOT_J3_DEFAULT_ANGLE, ROBOT_J4_DEFAULT_ANGLE
};

static Joint_Angle_t        joint_cmd;                       /* ramp 后的缓变指令 */
static uint8_t              joint_cmd_init         = 0;      /* 首次初始化为实际角度 */
static uint8_t              joint_init_delay       = 0;      /* 上电等 CAN 数据稳定 */

static uint8_t              joint_mode             = JOINT_MODE_NORMAL;
static float                joint_height_offset    = 0.0f;

static uint8_t rescue_state = 0;  /* 0=空闲, 1=收前腿, 2=撑前腿回默认角度 */
static uint8_t rescue_db    = 0;

static Joint_Angle_t        joint_actual_deg;
static DM4340_Feedback_t    joint_fb[4];


static void joint_tick_timeout(void* param)
{
    rt_sem_release((rt_sem_t)param);
}

/* ======================== 内部辅助 ======================== */

static void joint_fb_to_angle(DM4340_Feedback_t fb[4], Joint_Angle_t* deg)
{
    deg->deg1 = DM4340_PosToDeg(1, fb[0].pos);
    deg->deg2 = DM4340_PosToDeg(2, fb[1].pos);
    deg->deg3 = DM4340_PosToDeg(3, fb[2].pos);
    deg->deg4 = DM4340_PosToDeg(4, fb[3].pos);
}

/* ======================== 控制线程 ======================== */

static void Joint_Ctrl_Entry(void* parameter)
{
    Joint_Angle_t target;

    while (1) {
        rt_sem_take(tick_sem, RT_WAITING_FOREVER);
        DM4340_Enable_All(can_dev);

        /* 读反馈 + 更新实际角度（与 Get 函数的 mutex 配对） */
        rt_mutex_take(joint_mutex, RT_WAITING_FOREVER);
        DM4340_Read_All_Feedback(can_dev, joint_fb);
        joint_fb_to_angle(joint_fb, &joint_actual_deg);
        rt_mutex_release(joint_mutex);

        if (joint_cmd_init == 0) {
            if (joint_init_delay < ROBOT_CAN_INIT_DELAY_TICKS) {
                joint_init_delay++;
                continue;
            }
            joint_cmd = joint_actual_deg;
            joint_cmd_init = 1;
        }
        Attitude_Balance_Update();

        if (joint_mode == JOINT_MODE_CLIMB) {
            target = Climb_Step(joint_fb);
            target.deg1 = CLAMP(target.deg1, ROBOT_CLIMB_FRONT_MIN, ROBOT_CLIMB_FRONT_MAX);
            target.deg2 = CLAMP(target.deg2, ROBOT_CLIMB_REAR_MIN,  ROBOT_CLIMB_REAR_MAX);
            target.deg3 = CLAMP(target.deg3, ROBOT_CLIMB_REAR_MIN,  ROBOT_CLIMB_REAR_MAX);
            target.deg4 = CLAMP(target.deg4, ROBOT_CLIMB_FRONT_MIN, ROBOT_CLIMB_FRONT_MAX);
        } else {
            /* 自救检测：NORMAL 模式 pitch 过低触发，运行至完成不中断 */
            if (rescue_state == 0 && Attitude_Balance_Get_Pitch_Deg() < ROBOT_RESCUE_TRIGGER)
                rescue_state = 1;

            if (rescue_state != 0) {
                float ft = (rescue_state == 1) ? ROBOT_RESCUE_PHASE1_ANGLE
                                               : ROBOT_RESCUE_PHASE2_ANGLE;
                target.deg1 = ft;
                target.deg4 = ft;
                target.deg2 = joint_actual_deg.deg2;
                target.deg3 = joint_actual_deg.deg3;

                if (fabsf(joint_actual_deg.deg1 - ft) < ROBOT_RESCUE_ARRIVE_TOL &&
                    fabsf(joint_actual_deg.deg4 - ft) < ROBOT_RESCUE_ARRIVE_TOL) {
                    if (++rescue_db >= ROBOT_RESCUE_DEBOUNCE) { rescue_db = 0; rescue_state++; }
                } else { rescue_db = 0; }
                if (rescue_state > 2) rescue_state = 0;

                /* 阶段1允许更大角度，阶段2恢复安全钳位 */
                float flo = (rescue_state == 1) ? ROBOT_RESCUE_PHASE1_CLAMP
                                                : ROBOT_RESCUE_PHASE2_CLAMP;
                target.deg1 = CLAMP(target.deg1, flo, ROBOT_NORMAL_FRONT_MAX);
                target.deg4 = CLAMP(target.deg4, flo, ROBOT_NORMAL_FRONT_MAX);
                target.deg2 = CLAMP(target.deg2, ROBOT_NORMAL_REAR_MIN, ROBOT_NORMAL_REAR_MAX);
                target.deg3 = CLAMP(target.deg3, ROBOT_NORMAL_REAR_MIN, ROBOT_NORMAL_REAR_MAX);
            } else {
                Joint_Angle_t delta;
                Attitude_Balance_Get_Delta(&delta);
                target.deg1 = CLAMP(joint_default_target.deg1 + joint_height_offset + delta.deg1,
                                    ROBOT_NORMAL_FRONT_MIN, ROBOT_NORMAL_FRONT_MAX);
                target.deg2 = CLAMP(joint_default_target.deg2 - joint_height_offset + delta.deg2,
                                    ROBOT_NORMAL_REAR_MIN, ROBOT_NORMAL_REAR_MAX);
                target.deg3 = CLAMP(joint_default_target.deg3 - joint_height_offset + delta.deg3,
                                    ROBOT_NORMAL_REAR_MIN, ROBOT_NORMAL_REAR_MAX);
                target.deg4 = CLAMP(joint_default_target.deg4 + joint_height_offset + delta.deg4,
                                    ROBOT_NORMAL_FRONT_MIN, ROBOT_NORMAL_FRONT_MAX);
            }
        }

        /* 全状态走 ramp，平滑过渡 */
        joint_cmd.deg1 = joint_ramp_step(joint_cmd.deg1, target.deg1, ROBOT_RAMP_MAX_STEP);
        joint_cmd.deg2 = joint_ramp_step(joint_cmd.deg2, target.deg2, ROBOT_RAMP_MAX_STEP);
        joint_cmd.deg3 = joint_ramp_step(joint_cmd.deg3, target.deg3, ROBOT_RAMP_MAX_STEP);
        joint_cmd.deg4 = joint_ramp_step(joint_cmd.deg4, target.deg4, ROBOT_RAMP_MAX_STEP);


        DM4340_Set_All_Deg(can_dev, &joint_cmd, 0.0f);
    }
}

/* ======================== 对外接口 ======================== */

void Joint_Ctrl_Get_Joint_Angle(Joint_Angle_t* out)
{
    rt_mutex_take(joint_mutex, RT_WAITING_FOREVER);
    *out = joint_actual_deg;
    rt_mutex_release(joint_mutex);
}

void Joint_Ctrl_Get_Joint_Feedback(DM4340_Feedback_t out[4])
{
    rt_mutex_take(joint_mutex, RT_WAITING_FOREVER);
    out[0] = joint_fb[0];
    out[1] = joint_fb[1];
    out[2] = joint_fb[2];
    out[3] = joint_fb[3];
    rt_mutex_release(joint_mutex);
}


void Joint_Ctrl_Set_Mode(uint8_t mode)
{
    if (mode == JOINT_MODE_CLIMB)
        rescue_state = 0;
    joint_mode = mode;
}

uint8_t Joint_Ctrl_Get_Mode(void)
{
    return joint_mode;
}

void Joint_Ctrl_Sync_Cmd_To_Actual(void)
{
    rt_mutex_take(joint_mutex, RT_WAITING_FOREVER);
    joint_cmd = joint_actual_deg;
    rt_mutex_release(joint_mutex);
    DM4340_Set_All_Deg(can_dev, &joint_cmd, 0.0f);  /* 立即送到电机，此时 KP 仍为软态 */
}

void Joint_Ctrl_Set_Height_Offset(float offset_deg)
{
    joint_height_offset = offset_deg;
}

/* ======================== 斜坡发生器 ======================== */

/* 单轴斜坡步进（供"平躺→直立"等主动控制场景使用） */
static float joint_ramp_step(float cur, float tgt, float max_step)
{
    float diff = tgt - cur;
    if (fabsf(diff) < max_step) return tgt;
    return cur + (diff > 0.0f ? max_step : -max_step);
}

/* ======================== 设置电机的参数 ======================== */
void Joint_Ctrl_Set_KP(uint8_t id, float kp)
{
    DM4340_Set_KP(id, kp);
}
void Joint_Ctrl_Set_KD(uint8_t id, float kd)
{
     DM4340_Set_KD(id, kd);
}
void Joint_Ctrl_Set_T_FF(uint8_t id, float t_ff)
{
    DM4340_Set_T_FF(id, t_ff);
}
void Joint_Ctrl_Set_All_Gains(float kp, float kd, float t_ff)
{
    DM4340_Set_All_Gains(kp, kd, t_ff);
}



void Joint_Ctrl_Init(void)
{
    can_dev = Can_Init("can2");
    if (can_dev == RT_NULL) return;

    joint_mutex = rt_mutex_create("joint_mutex", RT_IPC_FLAG_FIFO);
    tick_sem = rt_sem_create("joint_tick", 0, RT_IPC_FLAG_FIFO);

    tick_timer = rt_timer_create("joint_timer", joint_tick_timeout, tick_sem,
                                 20, RT_TIMER_FLAG_PERIODIC | RT_TIMER_FLAG_HARD_TIMER);
    if (tick_timer != RT_NULL) rt_timer_start(tick_timer);

    joint_thread = rt_thread_create("joint_ctrl", Joint_Ctrl_Entry,
                                     RT_NULL, 2048, 10, 10);
    if (joint_thread != RT_NULL) rt_thread_startup(joint_thread);

    Attitude_Balance_Init();

    Joint_Ctrl_Set_T_FF(1, ROBOT_T_FF_J1);
    Joint_Ctrl_Set_T_FF(2, ROBOT_T_FF_J2);
    Joint_Ctrl_Set_T_FF(3, ROBOT_T_FF_J3);
    Joint_Ctrl_Set_T_FF(4, ROBOT_T_FF_J4);

    Attitude_Balance_Set_KD(ROBOT_JOINT_KD_ATT);
}
