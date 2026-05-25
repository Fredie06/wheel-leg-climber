/**
 * @file    uart_debug.h
 * @brief   串口调试数据发送（VOFA+ JustFloat 协议）
 */

#ifndef UART_DEBUG_H
#define UART_DEBUG_H

#include <stdint.h>

/* ======================== 协议常量 ======================== */

#define JUST_FLOAT_TAIL_B0 0x00
#define JUST_FLOAT_TAIL_B1 0x00
#define JUST_FLOAT_TAIL_B2 0x80
#define JUST_FLOAT_TAIL_B3 0x7F

/* ======================== 对外接口 ======================== */

/* 初始化调试串口并启动 50Hz 发送线程 */
void Uart_Debug_Init(const char* serial_name, uint32_t baudrate);
/* 发送 JustFloat 帧（N 个 float + 4B 帧尾） */
void Uart_Debug_Send(const float* data, uint32_t count);

#endif
