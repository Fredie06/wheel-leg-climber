/**
 * @file    Attitude_Balance.c
 * @brief   IMU 姿态读取 + NORMAL 模式 P+D 姿态修正量计算
 *
 * 控制模型：Joint-Space Virtual Model Control (VMC)
 *   在 pitch/roll 轴上各挂一根虚拟扭簧-阻尼器：
 *     τ_virtual = K(φ) × Δφ  −  KD × ω
 *   其中 K(φ) ∝ tan(Δφ)，含软死区（2.5°~7° 线性渐入）。
 *   虚拟修正量通过静力学几何映射到四腿关节角度。
 *
 * 坐标约定（实测）：
 *   ins_data.theta = Roll (横滚)，车尾→车头看逆时针为正（右侧抬高）
 *   ins_data.phi   = Pitch (俯仰)，车头抬起为正
 *   ins_data.p     = Roll rate (rad/s)
 *   ins_data.q     = Pitch rate (rad/s)
 */

#include <firmament.h>
#include <math.h>
#include "INS.h"
#include "Attitude_Balance.h"

MCN_DECLARE(ins_output);
static McnNode_t ins_sub_node = NULL;

#define LEG_LENGTH       0.15f
#define CHASIS_WIDTH     0.296f
#define DEG_PER_RAD      57.29578f
#define WHEELBASE        0.612f    /* CHASIS_LENGTH + 2*LEG_LENGTH*cos(45°) */

#define PITCH_TARGET     8.0f      /* 水平时实测 pitch (°) */
#define ROLL_TARGET      0.0f
#define DEADZONE         2.5f      /* 死区 (°)，低于此值不修正 */
#define RAMP_HI          7.0f      /* 过渡上限 (°)，2.5~7° 线性渐入 */
#define KD_ATT_DEFAULT   0.0f      /* D 项增益，默认关闭，从 0 开始上调 */

static float pitch_deg;
static float roll_deg;
static float pitch_rate;           /* deg/s, ins_data.q 转换 */
static float roll_rate;            /* deg/s, ins_data.p 转换 */
static float kd_att = KD_ATT_DEFAULT;

/* ======================== 对外接口 ======================== */

void Attitude_Balance_Init(void)
{
    ins_sub_node = mcn_subscribe(MCN_HUB(ins_output), NULL);
    pitch_deg  = 0.0f;
    roll_deg   = 0.0f;
    pitch_rate = 0.0f;
    roll_rate  = 0.0f;
    kd_att     = KD_ATT_DEFAULT;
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
    float pe = pitch_deg - PITCH_TARGET;
    float re = roll_deg  - ROLL_TARGET;

    /* 软死区：2.5°以下不修正，2.5~7°线性渐入，7°以上全量 */
    float ae;
    ae = fabsf(pe);
    if (ae < DEADZONE) pe = 0.0f;
    else if (ae < RAMP_HI) pe *= (ae - DEADZONE) / (RAMP_HI - DEADZONE);

    ae = fabsf(re);
    if (ae < DEADZONE) re = 0.0f;
    else if (ae < RAMP_HI) re *= (ae - DEADZONE) / (RAMP_HI - DEADZONE);

    float cos45 = cosf(45.0f / DEG_PER_RAD);

    /* P 项: Δθ = tan(err) × (wheelbase或width) / (2 × l × cos45°) ，结果转 deg */
    float dp = tanf(pe / DEG_PER_RAD) * WHEELBASE
             / (2.0f * LEG_LENGTH * cos45) * DEG_PER_RAD;
    float dr = tanf(re / DEG_PER_RAD) * CHASIS_WIDTH
             / (2.0f * LEG_LENGTH * cos45) * DEG_PER_RAD;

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
