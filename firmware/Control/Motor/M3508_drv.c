/**
 * ============================================================================
 * @file    M3508_drv.c
 * @brief   DJI M3508 + C620 CAN 驱动实现
 *
 * 实现 CAN 总线初始化、反馈读取、电流指令发送等底层操作。
 * 本文件不包含 PID 或上层控制逻辑，仅为纯驱动层。
 * ============================================================================
 */

#include <firmament.h>

#include "hal/can/can.h"
#include "module/task_manager/task_manager.h"
#include "M3508_drv.h"
#include "pid_new.h"
#include "../robot_config.h"

/* ======================== CAN 设备初始化 ======================== */

/**
 * @brief 初始化并打开 CAN 设备
 * @param name CAN 设备名（如 "can1"）
 * @return 设备句柄，失败返回 RT_NULL
 */
rt_device_t Can_Init(const char* name)
{
    const char* dev_name = name;
    rt_device_t dev = rt_device_find(dev_name);

    if (dev == RT_NULL) {
        return RT_NULL;
    }

    rt_err_t open_res = rt_device_open(dev, RT_DEVICE_FLAG_INT_TX | RT_DEVICE_FLAG_INT_RX);
    if (open_res != RT_EOK) {
        return RT_NULL;
    }

    return dev;
}

/* ======================== 统一反馈读取 ======================== */

/**
 * @brief 统一读取所有电机反馈（一次排空 CAN 队列，按 ID 分发）
 *
 * 用一个 while 循环处理所有反馈帧，同时填充轮式和履带两个数组。
 * 解决原先分开读时第二个读函数读到空队列的问题。
 *
 * @param can_dev     CAN 设备句柄
 * @param wheel_fb[4] 输出：轮式反馈 (0x201~0x204)
 * @param track_fb[2] 输出：履带反馈 (0x207~0x208)
 * @param pull_fb[1]  输出：拔出电机反馈 (0x205)
 * @param Move_fb[2]  输出：平移电机反馈 (0x206~0x207)
 */
void M3508_Read_All_Feedback(rt_device_t can_dev, M3508_Feedback_t wheel_fb[4], M3508_Feedback_t track_fb[2], M3508_Feedback_t pull_fb[1], M3508_Feedback_t Move_fb[2])
{
    can_msg rx_msg;
    while (rt_device_read(can_dev, 0, &rx_msg, 1) == 1) {
        /* C620 反馈帧大端序：字节0-1=角度, 2-3=转速, 4-5=电流, 6=温度 */

        /* 轮式电机 */
        if (rx_msg.std_id >= ROBOT_CAN_ID_WHEEL_FB_MIN && rx_msg.std_id <= ROBOT_CAN_ID_WHEEL_FB_MAX && wheel_fb != RT_NULL) {
            uint8_t idx = rx_msg.std_id - ROBOT_CAN_ID_WHEEL_FB_MIN;
            wheel_fb[idx].angle       = (int16_t)(rx_msg.data[0] << 8 | rx_msg.data[1]);
            wheel_fb[idx].speed       = (int16_t)(rx_msg.data[2] << 8 | rx_msg.data[3]);
            wheel_fb[idx].current     = (int16_t)(rx_msg.data[4] << 8 | rx_msg.data[5]);
            wheel_fb[idx].temperature = rx_msg.data[6];
        }
        /* 履带电机 */
        if (rx_msg.std_id >= ROBOT_CAN_ID_TRACK_FB_MIN && rx_msg.std_id <= ROBOT_CAN_ID_TRACK_FB_MAX && track_fb != RT_NULL) {
            uint8_t idx = rx_msg.std_id - ROBOT_CAN_ID_TRACK_FB_MIN;
            track_fb[idx].angle       = (int16_t)(rx_msg.data[0] << 8 | rx_msg.data[1]);
            track_fb[idx].speed       = (int16_t)(rx_msg.data[2] << 8 | rx_msg.data[3]);
            track_fb[idx].current     = (int16_t)(rx_msg.data[4] << 8 | rx_msg.data[5]);
            track_fb[idx].temperature = rx_msg.data[6];
        }
        /* 拔出电机 */
        if (rx_msg.std_id == ROBOT_CAN_ID_PULL && pull_fb != RT_NULL) {
            pull_fb[0].angle       = (int16_t)(rx_msg.data[0] << 8 | rx_msg.data[1]);
            pull_fb[0].speed       = (int16_t)(rx_msg.data[2] << 8 | rx_msg.data[3]);
            pull_fb[0].current     = (int16_t)(rx_msg.data[4] << 8 | rx_msg.data[5]);
            pull_fb[0].temperature = rx_msg.data[6];
        }
        /* 平移电机 */
        if (rx_msg.std_id >= ROBOT_CAN_ID_MOVE_MIN && rx_msg.std_id <= ROBOT_CAN_ID_MOVE_MAX && Move_fb != RT_NULL) {
            uint8_t idx = rx_msg.std_id - ROBOT_CAN_ID_MOVE_MIN;
            Move_fb[idx].angle       = (int16_t)(rx_msg.data[0] << 8 | rx_msg.data[1]);
            Move_fb[idx].speed       = (int16_t)(rx_msg.data[2] << 8 | rx_msg.data[3]);
            Move_fb[idx].current     = (int16_t)(rx_msg.data[4] << 8 | rx_msg.data[5]);
            Move_fb[idx].temperature = rx_msg.data[6];
        }
    }
}

/**
 * @brief 读取单个电机的 CAN 反馈帧（阻塞，超时 100ms）
 * @param can_dev   CAN 设备句柄
 * @param target_id 目标 CAN ID
 * @param feedback  输出缓冲
 * @return FMT_EOK 成功，-RT_ETIMEOUT 超时
 */
fmt_err_t M3508_Feedback_Read(rt_device_t can_dev, uint32_t target_id, M3508_Feedback_t* feedback)
{
    can_msg rx_msg;
    int ret = rt_device_read(can_dev, ROBOT_CAN_TIMEOUT_MS, &rx_msg, 1);
    if (ret != 1) {
        return -RT_ETIMEOUT;
    }

    feedback->angle       = (int16_t)(rx_msg.data[0] << 8 | rx_msg.data[1]);
    feedback->speed       = (int16_t)(rx_msg.data[2] << 8 | rx_msg.data[3]);
    feedback->current     = (int16_t)(rx_msg.data[4] << 8 | rx_msg.data[5]);
    feedback->temperature = rx_msg.data[6];
    return FMT_EOK;
}

/* ======================== 电流指令发送 ======================== */

/**
 * @brief 发送四路轮式电机电流指令（CAN ID 0x200）
 *
 * C620 协议：发送至 0x200 的标准数据帧，8 字节各占 2 字节（大端序），
 * 分别对应四个电机电流值 -16384 ~ +16384。
 *
 * @param can_dev        CAN 设备句柄
 * @param Current_Struct 四路电流指令
 */
void Wheels_M3508_Current_Set(rt_device_t can_dev, Wheels_Chasis_Current_t* Current_Struct)
{
    can_msg msg = {0};
    msg.std_id     = ROBOT_CAN_ID_WHEEL_BASE;
    msg.id_type    = CAN_ID_STANDARD;
    msg.frame_type = CAN_FRAME_DATA;
    msg.data_len   = 8;

    int16_t c1 = Current_Struct->current1;
    int16_t c2 = Current_Struct->current2;
    int16_t c3 = Current_Struct->current3;
    int16_t c4 = Current_Struct->current4;

    /* 大端序：高字节在前 */
    msg.data[0] = (uint8_t)(c1 >> 8);    msg.data[1] = (uint8_t)(c1 & 0xFF);   /* 电机 1 */
    msg.data[2] = (uint8_t)(c2 >> 8);    msg.data[3] = (uint8_t)(c2 & 0xFF);   /* 电机 2 */
    msg.data[4] = (uint8_t)(c3 >> 8);    msg.data[5] = (uint8_t)(c3 & 0xFF);   /* 电机 3 */
    msg.data[6] = (uint8_t)(c4 >> 8);    msg.data[7] = (uint8_t)(c4 & 0xFF);   /* 电机 4 */

    rt_device_write(can_dev, 1000, &msg, 1);
}

/**
 * @brief 发送两路履带电机电流指令
 *
 * C620 协议：控制帧对应电机 5~8。本驱动将两路电流放在字节 4~7，
 * 分别对应电机 7（左履带）和电机 8（右履带），字节 0~3 置零。
 *
 * @param can_dev        CAN 设备句柄
 * @param Current_Struct 两路电流指令（current1=电机7左, current2=电机8右）
 */
void Tracks_M3508_Current_Set(rt_device_t can_dev, Tracks_Chasis_Current_t* Current_Struct)
{
    can_msg msg = {0};
    msg.std_id     = ROBOT_CAN_ID_TRACK_BASE;
    msg.id_type    = CAN_ID_STANDARD;
    msg.frame_type = CAN_FRAME_DATA;
    msg.data_len   = 8;

    int16_t c1 = Current_Struct->current1;
    int16_t c2 = Current_Struct->current2;

    /* 字节 0~3 对应电机 5~6（不使用） */
    msg.data[0] = 0x00;    msg.data[1] = 0x00;
    msg.data[2] = 0x00;    msg.data[3] = 0x00;
    /* 字节 4~7 对应电机 7~8（履带） */
    msg.data[4] = (uint8_t)(c1 >> 8);    msg.data[5] = (uint8_t)(c1 & 0xFF);   /* 电机 7 / 左履带 */
    msg.data[6] = (uint8_t)(c2 >> 8);    msg.data[7] = (uint8_t)(c2 & 0xFF);   /* 电机 8 / 右履带 */

    rt_device_write(can_dev, 1000, &msg, 1);
}

/**
 * @brief 发送六矿机构电机电流指令（CAN ID 0x1FF，字节 0~1）
 *
 * C620 协议：控制帧 0x1FF 对应电机 5~8。本驱动将六矿机构电机电流放在字节 0~5，
 * 分别对应电机 5（拔出电机）, 6（左右平移电机）, 7（前后平移电机），字节 6~7 置零。
 *
 * @param can_dev        CAN 设备句柄
 * @param Current_Struct 拔出电机电流指令
 */
void SixGripper_M3508_Current_Set(rt_device_t can_dev, Pull_SixGripper_Current_t* Pull_Current_Struct, Move_SixGripper_Current_t* Move_Current_Struct)
{
    can_msg msg = {0};
    msg.std_id     = ROBOT_CAN_ID_TRACK_BASE;
    msg.id_type    = CAN_ID_STANDARD;
    msg.frame_type = CAN_FRAME_DATA;
    msg.data_len   = 8;

    int16_t c  = Pull_Current_Struct->current;
    int16_t c1 = Move_Current_Struct->current1;
    int16_t c2 = Move_Current_Struct->current2;

    /* 字节 0~1 对应电机 5（拔出电机） */
    msg.data[0] = (uint8_t)(c >> 8);    msg.data[1] = (uint8_t)(c & 0xFF);
    /* 字节 2~3 对应电机 6（左右平移电机） */
    msg.data[2] = (uint8_t)(c1 >> 8);    msg.data[3] = (uint8_t)(c1 & 0xFF);
    /* 字节 4~5 对应电机 7（前后平移电机） */
    msg.data[4] = (uint8_t)(c2 >> 8);    msg.data[5] = (uint8_t)(c2 & 0xFF);
    msg.data[6] = 0x00;    msg.data[7] = 0x00;

    rt_device_write(can_dev, 1000, &msg, 1);
}
