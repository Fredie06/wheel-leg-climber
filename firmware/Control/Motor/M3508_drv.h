#ifndef M3508_DRV_H
#define M3508_DRV_H

#include <firmament.h>

/**
 * ============================================================================
 * @file    M3508_drv.h
 * @brief   DJI M3508 电机 + C620 电调 CAN 驱动（底层驱动层）
 *
 * 提供 CAN 总线初始化、电机反馈读取、电流指令发送功能。
 * 电机 CAN ID 分配：
 *   - 轮式电机 1~4 : 反馈 ID 0x201~0x204，控制帧 ID 0x200
 *   - 拔出电机 5   : 反馈 ID 0x205，      控制帧 ID 0x1FF
 *   - 履带电机 7~8 : 反馈 ID 0x207~0x208，控制帧 ID 0x1FF
 * ============================================================================
 */

/**
 * @brief M3508 电机 CAN 反馈数据
 * @note  C620 电调以 8 字节标准帧回报，大端序
 */
typedef struct {
    int16_t angle;          /* 转子机械位置 0~8191                     */
    int16_t speed;          /* 电机侧转速 (rpm)，减速前                 */
    int16_t current;        /* 实际转矩电流                             */
    uint8_t temperature;    /* 电调温度 (°C)                           */
} M3508_Feedback_t;

/**
 * @brief 四路轮式电机电流指令
 * @note  对应 CAN ID 0x200 控制帧，一次控制电机 1~4
 */
typedef struct {
    int16_t current1;       /* 电机 1 电流指令                         */
    int16_t current2;       /* 电机 2 电流指令                         */
    int16_t current3;       /* 电机 3 电流指令                         */
    int16_t current4;       /* 电机 4 电流指令                         */
} Wheels_Chasis_Current_t;

/**
 * @brief 两路履带电机电流指令
 * @note  对应 CAN ID 0x1FF 控制帧，数据在字节 4~7（电机 7~8）
 */
typedef struct {
    int16_t current1;       /* 电机 7（左履带）电流指令                 */
    int16_t current2;       /* 电机 8（右履带）电流指令                 */
} Tracks_Chasis_Current_t;

/**
 * @brief 拔出电机电流指令
 * @note  对应 CAN ID 0x1FF 控制帧，数据在字节 0~1（电机 5）
 */
typedef struct {
    int16_t current;       /* 电机 5（拔出电机）电流指令               */
} Pull_SixGripper_Current_t;


/**
 * @brief 平移电机电流指令
 * @note  对应 CAN ID 0x1FF 控制帧，数据在字节 2~3（电机 6）和字节 4~5（电机 7）
 */
typedef struct {
    int16_t current1;       /* 电机 6（左右平移电机）电流指令           */
    int16_t current2;       /* 电机 7（前后平移电机）电流指令           */
} Move_SixGripper_Current_t;

/* ======================== CAN 设备管理 ======================== */

/**
 * @brief 初始化并打开 CAN 设备
 * @param name CAN 设备名，如 "can1"
 * @return CAN 设备句柄，失败返回 RT_NULL
 */
rt_device_t Can_Init(const char* name);

/* ======================== 统一反馈读取 ======================== */

/**
 * @brief 统一读取所有电机反馈（一次排空 CAN 队列，按 ID 分发）
 *
 * 替代了原先分离的 M3508_Read_Wheels_Feedback 和 M3508_Read_Tracks_Feedback。
 * 一次 while 循环即可同时处理轮式（0x201~0x204）和履带（0x207~0x208）的反馈帧，
 * 避免多个读函数互相清空 CAN 接收队列的问题。
 *
 * @param can_dev     CAN 设备句柄
 * @param wheel_fb[4] 输出：轮式反馈 (0x201~0x204)
 * @param track_fb[2] 输出：履带反馈 (0x207~0x208)
 * @param pull_fb[1]  输出：拔出电机反馈 (0x205)
 * @param Move_fb[2]  输出：平移电机反馈 (0x206~0x207)
 */
void M3508_Read_All_Feedback(rt_device_t can_dev, M3508_Feedback_t wheel_fb[4], M3508_Feedback_t track_fb[2], M3508_Feedback_t pull_fb[1], M3508_Feedback_t Move_fb[2]);

/**
 * @brief 读取单个电机的 CAN 反馈帧（阻塞，超时 100ms）
 * @param can_dev   CAN 设备句柄
 * @param target_id 电机 CAN ID (0x201~0x208)
 * @param feedback  输出缓冲
 * @return FMT_EOK 成功，-RT_ETIMEOUT 超时
 */
fmt_err_t M3508_Feedback_Read(rt_device_t can_dev, uint32_t target_id, M3508_Feedback_t* feedback);

/* ======================== 电流指令发送 ======================== */

/**
 * @brief 发送四路轮式电机电流指令（CAN ID 0x200）
 * @param can_dev        CAN 设备句柄
 * @param Current_Struct 四路电流指令
 */
void Wheels_M3508_Current_Set(rt_device_t can_dev, Wheels_Chasis_Current_t* Current_Struct);

/**
 * @brief 发送两路履带电机电流指令（CAN ID 0x1FF，字节 4~7）
 * @param can_dev        CAN 设备句柄
 * @param Current_Struct 两路电流指令
 */
void Tracks_M3508_Current_Set(rt_device_t can_dev, Tracks_Chasis_Current_t* Current_Struct);

/**
 * @brief 发送六矿机构电机电流指令（CAN ID 0x1FF，字节 0~1）
 *
 * C620 协议：控制帧 0x1FF 对应电机 5~8。本驱动将六矿机构电机电流放在字节 0~5，
 * 分别对应电机 5（拔出电机）, 6（左右平移电机）, 7（前后平移电机），字节 6~7 置零。
 *
 * @param can_dev        CAN 设备句柄
 * @param Current_Struct 拔出电机电流指令
 */
void SixGripper_M3508_Current_Set(rt_device_t can_dev, Pull_SixGripper_Current_t* Pull_Current_Struct, Move_SixGripper_Current_t* Move_Current_Struct);

#endif
