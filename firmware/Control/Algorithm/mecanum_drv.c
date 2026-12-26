/**
 * @file    mecanum_drv.c
 * @brief   麦克纳姆轮运动学解算实现
 */

#include <firmament.h>
#include "mecanum_drv.h"
#include <math.h>
#include "INS.h"

MCN_DECLARE(ins_output);

Mecanum_Speed_t Mecanum_Speed_Calc(float vx, float vy, float omega)
{
    /* 平地全向移动工作在 NORMAL 标称腿角（前腿 -45° / 后腿 -135°，|cos| 均为 cos 45°） */
    float angle_rad = -45 * (PI / 180.0f);
    float wheelbase = ROBOT_CHASSIS_LENGTH + 2 * ROBOT_LEG_LENGTH * cosf(angle_rad);
    float turn_radius = (wheelbase + ROBOT_CHASSIS_WIDTH) / 2.0f;
    Mecanum_Speed_t s;
    s.wheel_speed[0] =  vx + vy - turn_radius * omega;   /* 左前 */
    s.wheel_speed[1] = -vx + vy - turn_radius * omega;   /* 左后 */
    s.wheel_speed[2] =  vx + vy + turn_radius * omega;   /* 右后 */
    s.wheel_speed[3] = -vx + vy + turn_radius * omega;   /* 右前 */
    return s;
}

Mecanum_Speed_t Mecanum_Ground_Speed_Calc(float vx, float vy, float omega)
{
    INS_Out_Bus ins_out = {0};
    if (mcn_copy_from_hub(MCN_HUB(ins_output), &ins_out) != FMT_EOK) {
        /* IMU 航向话题未就绪时安全回退至机体坐标系解算，避免读取未初始化栈数据 */
        return Mecanum_Speed_Calc(vx, vy, omega);
    }

    float yaw = ins_out.psi;
    yaw = yaw - ROBOT_IMU_YAW_OFFSET;

    float vx_temp  = vx;
    float vy_temp  = vy;
    float yaw_temp = yaw;

    vx = -vx_temp * sin(yaw_temp) + vy_temp * cos(yaw_temp);
    vy =  vx_temp * cos(yaw_temp) + vy_temp * sin(yaw_temp);

    float angle_rad = -45 * (PI / 180.0f);
    float wheelbase = ROBOT_CHASSIS_LENGTH + 2 * ROBOT_LEG_LENGTH * cosf(angle_rad);
    float turn_radius = (wheelbase + ROBOT_CHASSIS_WIDTH) / 2.0f;
    Mecanum_Speed_t s;
    s.wheel_speed[0] =  vx + vy - turn_radius * omega;   /* 左前 */
    s.wheel_speed[1] = -vx + vy - turn_radius * omega;   /* 左后 */
    s.wheel_speed[2] =  vx + vy + turn_radius * omega;   /* 右后 */
    s.wheel_speed[3] = -vx + vy + turn_radius * omega;   /* 右前 */
    return s;
}
