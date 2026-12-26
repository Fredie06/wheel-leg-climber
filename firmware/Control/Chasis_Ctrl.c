/**
 * @file    Chasis_Ctrl.c
 * @brief   底盘控制模块（M3508×4 麦轮 + M3508×2 履带，5ms 周期）
 */

#include <firmament.h>
#include "hal/can/can.h"
#include "module/task_manager/task_manager.h"
#include "M3508_drv.h"
#include "pid_new.h"
#include "Chasis_Ctrl.h"
#include "mecanum_drv.h"
#include "../robot_config.h"

/* ======================== 速度单位换算 ======================== */

/* 轮式电机：M3508 减速比 ROBOT_GEAR_RATIO，152mm 麦轮半径 ROBOT_WHEEL_RADIUS (0.076 m) */
#define RPM_TO_MS(rpm)  ((rpm) / ROBOT_GEAR_RATIO * (2.0f * 3.14159265f / 60.0f) * ROBOT_WHEEL_RADIUS)
#define MS_TO_RPM(ms)   ((ms) / (2.0f * 3.14159265f / 60.0f) / ROBOT_WHEEL_RADIUS * ROBOT_GEAR_RATIO)

/* 履带电机：M3508 减速比 ROBOT_GEAR_RATIO，驱动轮半径 ROBOT_TRACK_RADIUS */
#define TRACK_RPM_TO_MS(rpm)  ((rpm) / ROBOT_GEAR_RATIO * (2.0f * 3.14159265f / 60.0f) * ROBOT_TRACK_RADIUS)
#define TRACK_MS_TO_RPM(ms)   ((ms) / (2.0f * 3.14159265f / 60.0f) / ROBOT_TRACK_RADIUS * ROBOT_GEAR_RATIO)

/* ===== 设备与同步 ===== */
static rt_device_t can_dev        = RT_NULL;
static rt_thread_t chasis_thread  = RT_NULL;
static rt_mutex_t  Chasis_mutex   = RT_NULL;
static rt_sem_t    tick_sem       = RT_NULL;
static rt_timer_t  tick_timer     = RT_NULL;

/* ===== 麦轮 M3508 ×4 ===== */
static M3508_Feedback_t        wheel_fb[4];
static PIDInstance             wheel_pid[4];
static int16_t                 wheel_target_speed[4];
static Wheels_Chasis_Current_t wheel_current;

/* ===== 履带 M3508 ×2 ===== */
static M3508_Feedback_t         track_fb[2];
static PIDInstance              track_pid[2];
static int16_t                  track_target_speed[2];
static Tracks_Chasis_Current_t  track_current;

/* ===== 底盘速度指令 ===== */
static float chasis_vx, chasis_vy, chasis_omega;
static float track_speed;

/* ======================== PID 配置 ======================== */

static PID_Init_Config_s wheel_pid_config = {
    .Kp = ROBOT_WHEEL_KP, .Ki = ROBOT_WHEEL_KI, .Kd = ROBOT_WHEEL_KD,
    .MaxOut = ROBOT_WHEEL_MAXOUT, .DeadBand = ROBOT_WHEEL_DEADBAND,
    .Improve = PID_Integral_Limit | PID_ErrorHandle | PID_DerivativeFilter | PID_Derivative_On_Measurement,
    .IntegralLimit = ROBOT_WHEEL_INTEGRAL_LIMIT, .Derivative_LPF_RC = ROBOT_WHEEL_DERIV_LPF_RC,
};

static PID_Init_Config_s track_pid_config = {
    .Kp = ROBOT_TRACK_KP, .Ki = ROBOT_TRACK_KI, .Kd = ROBOT_TRACK_KD,
    .MaxOut = ROBOT_TRACK_MAXOUT, .DeadBand = ROBOT_TRACK_DEADBAND,
    .Improve = PID_Integral_Limit | PID_ErrorHandle | PID_DerivativeFilter | PID_Derivative_On_Measurement,
    .IntegralLimit = ROBOT_TRACK_INTEGRAL_LIMIT, .Derivative_LPF_RC = ROBOT_TRACK_DERIV_LPF_RC,
};

/* ======================== 定时器回调 ======================== */

static void chasis_tick_timeout(void* param)
{
    rt_sem_release((rt_sem_t)param);
}
/* ======================== 内部子函数 ======================== */

static void Chasis_Read_All_Feedback(void)
{
    M3508_Read_All_Feedback(can_dev, wheel_fb, track_fb, RT_NULL, RT_NULL);
}

static void Chasis_Mecanum_Update(void)
{
#if COORD_FRAME_GROUND
    Mecanum_Speed_t s = Mecanum_Ground_Speed_Calc(chasis_vx, chasis_vy, chasis_omega);
#else
    Mecanum_Speed_t s = Mecanum_Speed_Calc(chasis_vx, chasis_vy, chasis_omega);
#endif
    /* 左侧电机取反：左/右电机安装方向镜像，同向指令需反向电流
     * [0]=前左 [1]=后左 [2]=后右 [3]=前右 */
    wheel_target_speed[0] = (int16_t)(-MS_TO_RPM(s.wheel_speed[0]));
    wheel_target_speed[1] = (int16_t)(-MS_TO_RPM(s.wheel_speed[1]));
    wheel_target_speed[2] = (int16_t)( MS_TO_RPM(s.wheel_speed[2]));
    wheel_target_speed[3] = (int16_t)( MS_TO_RPM(s.wheel_speed[3]));
}

static void Track_Speed_Update(void)
{
    track_target_speed[0] = (int16_t)(-TRACK_MS_TO_RPM(track_speed));
    track_target_speed[1] = (int16_t)( TRACK_MS_TO_RPM(track_speed));
}

static void Chasis_Wheel_PID_Calculate(void)
{
    for (int i = 0; i < 4; i++) {
        int16_t out = (int16_t)PIDCalculate(&wheel_pid[i],
                                            (float)wheel_fb[i].speed,
                                            (float)wheel_target_speed[i]);
        switch (i) {
            case 0: wheel_current.current1 = out; break;
            case 1: wheel_current.current2 = out; break;
            case 2: wheel_current.current3 = out; break;
            case 3: wheel_current.current4 = out; break;
        }
    }
}

static void Chasis_Track_PID_Calculate(void)
{
    for (int i = 0; i < 2; i++) {
        int16_t out = (int16_t)PIDCalculate(&track_pid[i],
                                            (float)track_fb[i].speed,
                                            (float)track_target_speed[i]);
        if (i == 0) track_current.current1 = out;
        else        track_current.current2 = out;
    }
}


/* ======================== 控制线程（5ms） ======================== */

static void Chasis_Ctrl_Entry(void* parameter)
{
    while (1) {
        rt_sem_take(tick_sem, RT_WAITING_FOREVER);

        rt_mutex_take(Chasis_mutex, RT_WAITING_FOREVER);
        Chasis_Read_All_Feedback();
        Chasis_Mecanum_Update();
        Track_Speed_Update();
        rt_mutex_release(Chasis_mutex);

        Chasis_Wheel_PID_Calculate();
        Wheels_M3508_Current_Set(can_dev, &wheel_current);

        Chasis_Track_PID_Calculate();
        Tracks_M3508_Current_Set(can_dev, &track_current);
    }
}

/* ======================== 对外接口 ======================== */

void Chasis_Ctrl_Init(void)
{
    can_dev = Can_Init("can1");
    if (can_dev == RT_NULL) return;

    for (int i = 0; i < 4; i++) PIDInit(&wheel_pid[i], &wheel_pid_config);
    for (int i = 0; i < 2; i++) PIDInit(&track_pid[i], &track_pid_config);

    Chasis_mutex = rt_mutex_create("Chasis_mutex", RT_IPC_FLAG_FIFO);
    tick_sem = rt_sem_create("chasis_tick", 0, RT_IPC_FLAG_FIFO);

    tick_timer = rt_timer_create("chasis_timer", chasis_tick_timeout, tick_sem,
                                 5, RT_TIMER_FLAG_PERIODIC | RT_TIMER_FLAG_HARD_TIMER);
    if (tick_timer != RT_NULL) rt_timer_start(tick_timer);

    chasis_thread = rt_thread_create("chasis_ctrl", Chasis_Ctrl_Entry,
                                      RT_NULL, 2048, 8, 10);
    if (chasis_thread != RT_NULL) rt_thread_startup(chasis_thread);
}

/* ======================== 遥控器接口 ======================== */

void Chasis_Wheel_Ctrl_Set_Speed(float vx, float vy, float omega)
{
    rt_mutex_take(Chasis_mutex, RT_WAITING_FOREVER);
    chasis_vx   = vx;
    chasis_vy   = vy;
    chasis_omega = omega;
    rt_mutex_release(Chasis_mutex);
}

void Chasis_Track_Ctrl_Set_Speed(float speed)
{
    rt_mutex_take(Chasis_mutex, RT_WAITING_FOREVER);
    track_speed = speed;
    rt_mutex_release(Chasis_mutex);
}

/*以下函数用来给外部提供调试的数据接口*/
void Chasis_Ctrl_Get_Track_Feedback(M3508_Feedback_t out[2])
{
    rt_mutex_take(Chasis_mutex, RT_WAITING_FOREVER);
    out[0] = track_fb[0];
    out[1] = track_fb[1];
    rt_mutex_release(Chasis_mutex);
}

void Chasis_Ctrl_Get_Track_Target_Speed(int16_t out[2])
{
    rt_mutex_take(Chasis_mutex, RT_WAITING_FOREVER);
    out[0] = track_target_speed[0];
    out[1] = track_target_speed[1];
    rt_mutex_release(Chasis_mutex);
}

void Chasis_Ctrl_Get_Wheel_Feedback(M3508_Feedback_t out[4])
{
    rt_mutex_take(Chasis_mutex, RT_WAITING_FOREVER);
    out[0] = wheel_fb[0];
    out[1] = wheel_fb[1];
    out[2] = wheel_fb[2];
    out[3] = wheel_fb[3];
    rt_mutex_release(Chasis_mutex);
}

void Chasis_Ctrl_Get_Wheel_Target_Speed(int16_t out[4])
{
    rt_mutex_take(Chasis_mutex, RT_WAITING_FOREVER);
    out[0] = wheel_target_speed[0];
    out[1] = wheel_target_speed[1];
    out[2] = wheel_target_speed[2];
    out[3] = wheel_target_speed[3];
    rt_mutex_release(Chasis_mutex);
}

void Chasis_Ctrl_Get_Mecanum_Speed(float speed[3])
{
    rt_mutex_take(Chasis_mutex, RT_WAITING_FOREVER);
    speed[0] = chasis_vx;
    speed[1] = chasis_vy;
    speed[2] = chasis_omega;
    rt_mutex_release(Chasis_mutex);
}