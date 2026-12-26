/**
 * @file    Attitude_Balance.c
 * @brief   IMU 姿态读取 + NORMAL 模式准静态几何姿态配平与角速度阻尼计算
 *
 * 控制模型：准静态几何逆解姿态配平（Quasi-Static Geometric Attitude Compensation）
 *   针对 DM4340 工作在 MIT 位置-阻尼阻抗模式的特点，将机身 pitch/roll 误差
 *   经软死区（DEADZONE~RAMP_HI 线性渐入）后，通过准静态几何逆解对称映射为四腿
 *   关节目标角修正量，并叠加陀螺仪角速度阻尼项抑制下台阶前倾冲击：
 *     Δθ_pitch = sin(Δφ) × wheelbase / (2 × l × cos45°) + KD × ω_pitch
 *     Δθ_roll  = sin(Δψ) × width     / (2 × l × cos45°) + KD × ω_roll
 *
 * 坐标约定（实测）：
 *   ins_data.theta = Roll (横滚)，车尾→车头看逆时针为正（右侧抬高）
 *   ins_data.phi   = Pitch (俯仰)，车头抬起为正
 *   ins_data.p     = Roll rate (rad/s)
 *   ins_data.q     = Pitch rate (rad/s)
 *
 * 参数配置：见 Control/robot_config.h
 */

#include <firmament.h>
#include <math.h>
#include "INS.h"
#include "Attitude_Balance.h"
#include "../robot_config.h"

MCN_DECLARE(ins_output);
static McnNode_t ins_sub_node = NULL;

#define DEG_PER_RAD      57.29578f

static float pitch_deg;
static float roll_deg;
static float pitch_rate;           /* deg/s, ins_data.q 转换 */
static float roll_rate;            /* deg/s, ins_data.p 转换 */
static float kd_att = ROBOT_KD_ATT_DEFAULT;
static float wheelbase;            /* = CHASSIS_LENGTH + 2*LEG_LENGTH*cos(45°) */

/* ======================== 对外接口 ======================== */

void Attitude_Balance_Init(void)
{
    ins_sub_node = mcn_subscribe(MCN_HUB(ins_output), NULL);
    pitch_deg  = 0.0f;
    roll_deg   = 0.0f;
    pitch_rate = 0.0f;
    roll_rate  = 0.0f;
    kd_att     = ROBOT_KD_ATT_DEFAULT;
    wheelbase  = ROBOT_CHASSIS_LENGTH + 2.0f * ROBOT_LEG_LENGTH
               * cosf(45.0f / DEG_PER_RAD);
}

void Attitude_Balance_Update(void)
{
    INS_Out_Bus ins_data = {0};
    if (ins_sub_node == NULL) return;
    if (mcn_poll(ins_sub_node))
        mcn_copy(MCN_HUB(ins_output), ins_sub_node, &ins_data);
    pitch_deg  = ins_data.phi   * DEG_PER_RAD;
    roll_deg   = ins_data.theta * DEG_PER_RAD;
    pitch_rate = ins_data.q     * DEG_PER_RAD;   /* q = pitch 轴角速度 */
    roll_rate  = ins_data.p     * DEG_PER_RAD;   /* p = roll 轴角速度 */
}

float Attitude_Balance_Get_Pitch_Deg(void) { return pitch_deg; }
float Attitude_Balance_Get_Roll_Deg(void)  { return roll_deg;  }

void Attitude_Balance_Set_KD(float kd) { kd_att = kd; }

void Attitude_Balance_Get_Delta(Joint_Angle_t* out_delta)
{
    float pe = pitch_deg - ROBOT_PITCH_TARGET;
    float re = roll_deg  - ROBOT_ROLL_TARGET;

    /* 软死区：DEADZONE 以下不修正，DEADZONE~RAMP_HI 线性渐入，RAMP_HI 以上全量 */
    float ae;
    ae = fabsf(pe);
    if (ae < ROBOT_DEADZONE) pe = 0.0f;
    else if (ae < ROBOT_RAMP_HI) pe *= (ae - ROBOT_DEADZONE) / (ROBOT_RAMP_HI - ROBOT_DEADZONE);

    ae = fabsf(re);
    if (ae < ROBOT_DEADZONE) re = 0.0f;
    else if (ae < ROBOT_RAMP_HI) re *= (ae - ROBOT_DEADZONE) / (ROBOT_RAMP_HI - ROBOT_DEADZONE);

    float cos45 = cosf(45.0f / DEG_PER_RAD);

    /* P 项: Δθ = sin(err) × (wheelbase或width) / (2 × l × cos45°) ，结果转 deg */
    float dp = sinf(pe / DEG_PER_RAD) * wheelbase
             / (2.0f * ROBOT_LEG_LENGTH * cos45) * DEG_PER_RAD;
    float dr = sinf(re / DEG_PER_RAD) * ROBOT_CHASSIS_WIDTH
             / (2.0f * ROBOT_LEG_LENGTH * cos45) * DEG_PER_RAD;

    /* D 项: 角速度阻尼，抑制快速倾斜（下台阶前翻保护） */
    dp += kd_att * pitch_rate;
    dr += kd_att * roll_rate;

    /* pitch: 所有腿同向（前/后高度效果相反因为 |θ| 在 90° 两侧）
     * roll:  左侧抬高(-deg1,+deg2)，右侧降低(-deg3,+deg4) */
    out_delta->deg1 =  dp - dr;
    out_delta->deg2 =  dp + dr;
    out_delta->deg3 =  dp - dr;
    out_delta->deg4 =  dp + dr;
}
