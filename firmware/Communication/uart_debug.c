/**
 * @file    uart_debug.c
 * @brief   串口调试数据发送实现（VOFA+ JustFloat 协议）
 */

#include <firmament.h>
#include "hal/serial/serial.h"
#include "uart_debug.h"
#include "Joint_Ctrl.h"
#include "Chasis_Ctrl.h"
#include "INS.h"
#include "Attitude_Balance.h"
#include "../Control/robot_config.h"

MCN_DECLARE(ins_output);
static McnNode_t ins_sub_node = NULL;
MCN_DECLARE(rc_channels);
static McnNode_t rc_chan_nod = NULL;

/* ======================== 调试模式宏开关 ======================== */

#define DEBUG_MODE_WHEEL      1   /* 麦轮转速调试：四轮转速 + vx/vy/omega       */
#define DEBUG_MODE_JOINT      2   /* 关节力矩调试：四关节角度 + 力矩             */
#define DEBUG_MODE_IMU        3   /* IMU 姿态调试：俯仰/横滚 + 四关节角度        */
#define DEBUG_MODE_IMU_SPEED   4   /* IMU 速度调试：vel + ax + pitch + cmd        */
#define DEBUG_MODE  ROBOT_DEBUG_MODE    /* ← set in robot_config.h */

/* ======================== 静态变量 ======================== */

static rt_device_t   serial_dev  = RT_NULL;
static rt_thread_t   send_thread = RT_NULL;

static const uint8_t just_float_tail[4] = {
    JUST_FLOAT_TAIL_B0, JUST_FLOAT_TAIL_B1,
    JUST_FLOAT_TAIL_B2, JUST_FLOAT_TAIL_B3
};



/* ======================== 调试数据采集 ======================== */
/* 发送 JustFloat 帧：N 个 float + 4 字节帧尾 */
void Uart_Debug_Send(const float* data, uint32_t count)
{
    if (serial_dev == RT_NULL || data == NULL || count == 0) return;

    rt_device_write(serial_dev, 0, data, count * sizeof(float));
    rt_device_write(serial_dev, 0, just_float_tail, 4);
}

/* 采集底盘数据：四轮实际转速 + vx/vy/omega */
static void Uart_Debug_Wheel(void)
{
    M3508_Feedback_t wheel_fb[4];
    Chasis_Ctrl_Get_Wheel_Feedback(wheel_fb);

    float spd[3];
    Chasis_Ctrl_Get_Mecanum_Speed(spd);

    float data[7];
    data[0] = (float)wheel_fb[0].speed;
    data[1] = (float)wheel_fb[1].speed;
    data[2] = (float)wheel_fb[2].speed;
    data[3] = (float)wheel_fb[3].speed;
    data[4] = spd[0];
    data[5] = spd[1];
    data[6] = spd[2];
    Uart_Debug_Send(data, 7);
}

/* 采集关节数据：四关节角度 + 力矩（用于 T_FF 标定） */
static void Uart_Debug_Joint(void)
{
    DM4340_Feedback_t joint_fb[4];
    Joint_Ctrl_Get_Joint_Feedback(joint_fb);

    Joint_Angle_t joint_deg;

    Joint_Ctrl_Get_Joint_Angle(&joint_deg);

    float data[16];
    data[0]  = joint_deg.deg1;
    data[1]  = joint_deg.deg2;
    data[2]  = joint_deg.deg3;
    data[3]  = joint_deg.deg4;
    data[4]  = joint_fb[0].tau;
    data[5]  = joint_fb[1].tau;
    data[6]  = joint_fb[2].tau;
    data[7]  = joint_fb[3].tau;
    data[8]  = joint_fb[0].pos;
    data[9]  = joint_fb[1].pos;
    data[10] = joint_fb[2].pos;
    data[11] = joint_fb[3].pos;
    data[12] = (float)joint_fb[0].error;
    data[13] = (float)joint_fb[1].error;
    data[14] = (float)joint_fb[2].error;
    data[15] = (float)joint_fb[3].error;

    Uart_Debug_Send(data, 16);
}

/* 采集 IMU 姿态 + 关节角度（用于验证 IMU 反馈补偿的可行性）
 * CH0 = Roll (theta), CH1 = Pitch (phi) */
static void Uart_Debug_IMU(void)
{
    INS_Out_Bus ins_data = {0};
    Joint_Angle_t joint_deg;

    if (ins_sub_node && mcn_poll(ins_sub_node)) {
        mcn_copy(MCN_HUB(ins_output), ins_sub_node, &ins_data);
    }

    Joint_Ctrl_Get_Joint_Angle(&joint_deg);

    float data[6];
    data[0] = ins_data.theta * 57.29578f;  /* rad → deg，横滚 Roll  (车尾→车头看，逆时针为正) */
    data[1] = ins_data.phi * 57.29578f;     /* rad → deg，俯仰 Pitch (车头抬起为正)          */
    data[2] = joint_deg.deg1;
    data[3] = joint_deg.deg2;
    data[4] = joint_deg.deg3;
    data[5] = joint_deg.deg4;
    Uart_Debug_Send(data, 6);
}

/* 采集 IMU 速度（标定 SPEED_MOVING_THRESHOLD / SPEED_STALL_THRESHOLD 用）
 * CH0 = vel      (全时积分速度, m/s)
 * CH1 = ax       (cf_ins 已做重力补偿)
 * CH2 = pitch    (°)
 * CH3 = cmd      (遥控器 CH1 归一化, 0~1) */
static void Uart_Debug_IMU_Speed(void)
{
    float cmd = 0.0f;

    if (rc_chan_nod && mcn_poll(rc_chan_nod)) {
        int16_t rc[16];
        mcn_copy(MCN_HUB(rc_channels), rc_chan_nod, rc);
        cmd = fabsf((rc[1] - 1500) / 500.0f);
    }

    float data[4];
    data[0] = Attitude_Balance_Get_Pitch_Deg();
    data[1] = Attitude_Balance_Get_Roll_Deg();
    data[2] = 0.0f;
    data[3] = cmd;
    Uart_Debug_Send(data, 4);
}

/* ======================== 发送线程 ======================== */

/* 调试发送线程入口（50Hz 循环采集并发送） */
static void Uart_Debug_Entry(void* parameter)
{
    while (1) {
#if DEBUG_MODE == DEBUG_MODE_WHEEL
        Uart_Debug_Wheel();
#elif DEBUG_MODE == DEBUG_MODE_JOINT
        Uart_Debug_Joint();
#elif DEBUG_MODE == DEBUG_MODE_IMU
        Uart_Debug_IMU();
#elif DEBUG_MODE == DEBUG_MODE_IMU_SPEED
        Uart_Debug_IMU_Speed();
#endif
        rt_thread_mdelay(ROBOT_DEBUG_THREAD_DELAY_MS);
    }
}

/* ======================== 模块初始化 ======================== */

/* 初始化调试串口，配置波特率并启动 50Hz 发送线程 */
void Uart_Debug_Init(const char* serial_name, uint32_t baudrate)
{
    serial_dev = rt_device_find(serial_name);
    if (serial_dev == RT_NULL) return;

    /* 订阅 INS 输出，用于 IMU 姿态调试 */
    ins_sub_node = mcn_subscribe(MCN_HUB(ins_output), NULL);
    /* 订阅 RC 通道，用于速度调试模式读取摇杆指令 */
    rc_chan_nod = mcn_subscribe(MCN_HUB(rc_channels), NULL);
    if (ins_sub_node == NULL) {
        //rt_kprintf("[UartDebug] mcn_subscribe ins_output failed\n");
    }
//对于车上来说，theta代表的是roll，逆时针旋转为正方向，phi代表的是pitch，当车头抬起的时候角度增大
    rt_err_t ret = rt_device_open(serial_dev, RT_DEVICE_FLAG_RDWR | RT_DEVICE_FLAG_INT_RX);
    if (ret != RT_EOK) {
        serial_dev = RT_NULL;
        return;
    }

    struct serial_configure config = SERIAL_DEFAULT_CONFIG;
    config.baud_rate = baudrate;
    rt_device_control(serial_dev, RT_DEVICE_CTRL_CONFIG, &config);

    send_thread = rt_thread_create("uart_debug",
                                    Uart_Debug_Entry,
                                    RT_NULL,
                                    1024,
                                    22,
                                    10);
    if (send_thread != RT_NULL) rt_thread_startup(send_thread);
}
