/**
 * @file    DM4340_drv.c
 * @brief   DM4340 MIT 模式 CAN 驱动实现
 *
 * 控制帧 (8B 大端):
 *   D[0:1]=pos(16)  D[2:3h]=vel(12)  D[3l:4]=kp(12)  D[5:6h]=kd(12)  D[6l:7]=t_ff(12)
 * 反馈帧 (8B 大端):
 *   D[0]=错误码|SlaveID  D[1:2]=pos(16)  D[3:4h]=vel(12)  D[4l:5]=tau(12)  D[6:7]=温度
 */

#include "firmament.h"
#include "DM4340_drv.h"
#include "hal/can/can.h"
#include <string.h>
/* ======================== 浮点 ↔ 整型映射 ======================== */

/* float → uint: (x - min)/(max - min) × (2^bits - 1) */
static uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return (uint16_t)((x - offset) * ((float)((1 << bits) - 1)) / span);
}

/* uint → float: x_int/(2^bits - 1) × (max - min) + min */
static float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

/* ======================== 坐标映射 ======================== */

static const float joint_limits[4][2] = {
    { DM4340_J1_POS_MIN, DM4340_J1_POS_MAX },
    { DM4340_J2_POS_MIN, DM4340_J2_POS_MAX },
    { DM4340_J3_POS_MIN, DM4340_J3_POS_MAX },
    { DM4340_J4_POS_MIN, DM4340_J4_POS_MAX },
};

float DM4340_NormToPos(uint8_t id, float norm)
{
    if (id < 1 || id > 4) return 0.0f;
    if (norm < 0.0f) norm = 0.0f;
    if (norm > 1.0f) norm = 1.0f;
    float min = joint_limits[id - 1][0];
    float max = joint_limits[id - 1][1];
    return min + norm * (max - min);
}

float DM4340_DegToPos(uint8_t id, float deg)
{
    float norm;
    if (id == 1 || id == 4) {
        norm = (deg - ROBOT_FRONT_DEG_MIN) / ROBOT_FRONT_DEG_SPAN;
    } else if (id == 2 || id == 3) {
        norm = (ROBOT_REAR_DEG_MAX - deg) / ROBOT_REAR_DEG_SPAN;
    } else {
        return 0.0f;
    }
    return DM4340_NormToPos(id, norm);
}

float DM4340_PosToDeg(uint8_t id, float pos)
{
    if (id < 1 || id > 4) return 0.0f;
    float min = joint_limits[id - 1][0];
    float max = joint_limits[id - 1][1];
    float norm = (pos - min) / (max - min);
    if (norm < 0.0f) norm = 0.0f;
    if (norm > 1.0f) norm = 1.0f;
    if (id == 1 || id == 4) {
        return ROBOT_FRONT_DEG_MIN + norm * ROBOT_FRONT_DEG_SPAN;
    } else {
        return ROBOT_REAR_DEG_MAX - norm * ROBOT_REAR_DEG_SPAN;
    }
}

/* ======================== MIT 控制 ======================== */

void DM4340_MIT_Ctrl(rt_device_t can_dev, uint8_t id,
                     float pos, float vel, float kp, float kd, float t_ff)
{
    can_msg msg = {0};
    msg.std_id     = id;
    msg.id_type    = CAN_ID_STANDARD;
    msg.frame_type = CAN_FRAME_DATA;
    msg.data_len   = 8;

    /* 浮点编码: pos(16) + vel(12) + kp(12) + kd(12) + t_ff(12) = 64bit */
    uint16_t p_int  = float_to_uint(pos,   DM4340_P_MIN, DM4340_P_MAX, 16);
    uint16_t v_int  = float_to_uint(vel,   DM4340_V_MIN, DM4340_V_MAX, 12);
    uint16_t kp_int = float_to_uint(kp,    0.0f,         DM4340_KP_MAX, 12);
    uint16_t kd_int = float_to_uint(kd,    0.0f,         DM4340_KD_MAX, 12);
    uint16_t t_int  = float_to_uint(t_ff,  DM4340_T_MIN, DM4340_T_MAX, 12);

    msg.data[0] = (p_int >> 8) & 0xFF;
    msg.data[1] = p_int & 0xFF;
    msg.data[2] = (v_int >> 4) & 0xFF;
    msg.data[3] = ((v_int & 0x0F) << 4) | ((kp_int >> 8) & 0x0F);
    msg.data[4] = kp_int & 0xFF;
    msg.data[5] = (kd_int >> 4) & 0xFF;
    msg.data[6] = ((kd_int & 0x0F) << 4) | ((t_int >> 8) & 0x0F);
    msg.data[7] = t_int & 0xFF;

    rt_device_write(can_dev, 1000, &msg, 1);
}

/* ======================== 运行时增益 ======================== */

/* 每电机独立增益，初始化为默认值 */
static float g_kp[4]   = { DM4340_KP_DEFAULT, DM4340_KP_DEFAULT, DM4340_KP_DEFAULT, DM4340_KP_DEFAULT };
static float g_kd[4]   = { DM4340_KD_DEFAULT, DM4340_KD_DEFAULT, DM4340_KD_DEFAULT, DM4340_KD_DEFAULT };
static float g_t_ff[4] = { DM4340_T_FF_DEFAULT, DM4340_T_FF_DEFAULT, DM4340_T_FF_DEFAULT, DM4340_T_FF_DEFAULT };

void DM4340_Set_KP(uint8_t id, float kp)
{
    if (id >= 1 && id <= 4) {
        if (kp < 0.0f) kp = 0.0f;
        if (kp > DM4340_KP_MAX) kp = DM4340_KP_MAX;
        g_kp[id - 1] = kp;
    }
}

void DM4340_Set_KD(uint8_t id, float kd)
{
    if (id >= 1 && id <= 4) {
        if (kd < 0.0f) kd = 0.0f;
        if (kd > DM4340_KD_MAX) kd = DM4340_KD_MAX;
        g_kd[id - 1] = kd;
    }
}

void DM4340_Set_T_FF(uint8_t id, float t_ff)
{
    if (id >= 1 && id <= 4) {
        if (t_ff < DM4340_T_MIN) t_ff = DM4340_T_MIN;
        if (t_ff > DM4340_T_MAX) t_ff = DM4340_T_MAX;
        g_t_ff[id - 1] = t_ff;
    }
}

void DM4340_Set_All_Gains(float kp, float kd, float t_ff)
{
    for (uint8_t i = 1; i <= 4; i++) {
        DM4340_Set_KP(i, kp);
        DM4340_Set_KD(i, kd);
        DM4340_Set_T_FF(i, t_ff);
    }
}

void DM4340_Set_All_Norm(rt_device_t can_dev,
                         float n1, float n2, float n3, float n4,
                         float vel_ff)
{
    float norms[4] = {n1, n2, n3, n4};
    for (uint8_t i = 0; i < 4; i++) {
        float pos = DM4340_NormToPos(i + 1, norms[i]);
        DM4340_MIT_Ctrl(can_dev, i + 1, pos, vel_ff, g_kp[i], g_kd[i], g_t_ff[i]);
    }
}

void DM4340_Set_All_Deg(rt_device_t can_dev,
                        Joint_Angle_t* deg, float vel_ff)
{
    float degs[4] = {deg->deg1, deg->deg2, deg->deg3, deg->deg4};
    for (uint8_t i = 0; i < 4; i++) {
        float pos = DM4340_DegToPos(i + 1, degs[i]);
        DM4340_MIT_Ctrl(can_dev, i + 1, pos, vel_ff, g_kp[i], g_kd[i], g_t_ff[i]);
    }
}

/* ======================== 使能 / 失能 ======================== */

void DM4340_Enable(rt_device_t can_dev, uint8_t id)
{
    can_msg msg = {0};
    msg.std_id     = id;
    msg.id_type    = CAN_ID_STANDARD;
    msg.frame_type = CAN_FRAME_DATA;
    msg.data_len   = 8;
    memset(msg.data, 0xFF, 7);
    msg.data[7]    = 0xFC;               /* 使能命令 */
    rt_device_write(can_dev, 1000, &msg, 1);
}

void DM4340_Disable(rt_device_t can_dev, uint8_t id)
{
    can_msg msg = {0};
    msg.std_id     = id;
    msg.id_type    = CAN_ID_STANDARD;
    msg.frame_type = CAN_FRAME_DATA;
    msg.data_len   = 8;
    memset(msg.data, 0xFF, 7);
    msg.data[7]    = 0xFD;               /* 失能命令 */
    rt_device_write(can_dev, 1000, &msg, 1);
}

void DM4340_Enable_All(rt_device_t can_dev)
{
    for (uint8_t i = 1; i <= 4; i++) {
        DM4340_Enable(can_dev, i);
    }
}

/* ======================== 反馈读取 ======================== */

static void parse_feedback_msg(const can_msg* rx_msg, DM4340_Feedback_t* fb)
{
    uint8_t slave_id = rx_msg->data[0] & 0x0F;
    fb->id    = slave_id;
    fb->error = (rx_msg->data[0] >> 4) & 0x0F;

    uint16_t pos_raw = ((uint16_t)rx_msg->data[1] << 8) | rx_msg->data[2];
    fb->pos = uint_to_float((int)pos_raw, DM4340_P_MIN, DM4340_P_MAX, 16);

    uint16_t vel_raw = ((uint16_t)rx_msg->data[3] << 4) | (rx_msg->data[4] >> 4);
    fb->speed = uint_to_float((int)vel_raw, DM4340_V_MIN, DM4340_V_MAX, 12);

    uint16_t t_raw = ((uint16_t)(rx_msg->data[4] & 0x0F) << 8) | rx_msg->data[5];
    fb->tau = uint_to_float((int)t_raw, DM4340_T_MIN, DM4340_T_MAX, 12);

    fb->temp_mos   = rx_msg->data[6];
    fb->temp_rotor = rx_msg->data[7];
}

fmt_err_t DM4340_Read_Feedback(rt_device_t can_dev, uint8_t expect_id,
                                DM4340_Feedback_t* fb)
{
    can_msg rx_msg;
    if (rt_device_read(can_dev, 0, &rx_msg, 1) != 1)
        return -RT_ETIMEOUT;
    if (rx_msg.std_id != DM4340_MASTER_ID)
        return -RT_ERROR;

    uint8_t slave_id = rx_msg.data[0] & 0x0F;
    if (slave_id != expect_id)
        return -RT_ERROR;

    parse_feedback_msg(&rx_msg, fb);
    return FMT_EOK;
}

void DM4340_Read_All_Feedback(rt_device_t can_dev, DM4340_Feedback_t fb[4])
{
    can_msg rx_msg;
    while (rt_device_read(can_dev, 0, &rx_msg, 1) == 1) {
        if (rx_msg.std_id != DM4340_MASTER_ID) continue;

        uint8_t slave_id = rx_msg.data[0] & 0x0F;
        if (slave_id < 1 || slave_id > 4) continue;

        parse_feedback_msg(&rx_msg, &fb[slave_id - 1]);
    }
}
