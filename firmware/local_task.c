
/******************************************************************************
 * Copyright 2021 The Firmament Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/
#include <firmament.h>
#include <rtthread.h>

#include "hal/can/can.h"
#include "module/task_manager/task_manager.h"
#include "Communication/app_remote.h"
#include "Chasis_Ctrl.h"
#include "SixGripper_Ctrl.h"
#include "Servo_drv.h"
#include "uart_debug.h"
#include "Joint_Ctrl.h"
#include "Climb_Ctrl.h"
#include "Communication/RefSystem/app_ref.h"
#include "Control/robot_config.h"


fmt_err_t Main_Task_init(void)
{
    return FMT_EOK;
}


void Main_Task_entry(void* parameter)
{
    Chasis_Ctrl_Init();
    Joint_Ctrl_Init();
    Remote_Init();         /* RC 线程最后启动，依赖 Chasis_mutex 已创建 */
    Ref_Init();            /* 裁判系统 serial2/USART3 */
    Uart_Debug_Init(ROBOT_DEBUG_SERIAL_NAME, ROBOT_DEBUG_BAUDRATE);
    Climb_Ctrl_Init();
    SixGripper_Ctrl_Init();
    Remote_Init();
    
}

TASK_EXPORT __fmt_task_desc_main = {
    .name = "Main_Task",
    .init = Main_Task_init,
    .entry = Main_Task_entry,
    .priority = 20,
    .auto_start = true,
    .stack_size = 4096,
    .param = NULL,
    .dependency = NULL
};
