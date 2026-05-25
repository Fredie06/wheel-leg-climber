#ifndef __PID_NEW_H
#define __PID_NEW_H
/**
 ******************************************************************************
 * @file	pid_new.h
 * @author  Li Jichen
 * @author  modified by Hou CC
 * @version V1.0.0
 * @date    2025/11/29
 * @brief
 ******************************************************************************
 * @attention
 *
 ******************************************************************************
 */

#ifndef ABS
#define ABS(x) ((x > 0) ? x : -x)
#endif

// PID 优化环节使能标志位,通过位与可以判断启用的优化环节，支持拓展优化算法
typedef enum
{
    PID_IMPROVE_NONE = 0, // 0000 0000  // 无优化
    // 比例P相关优化
    PID_Proportional_On_Measurement = (1 << 0), // 0000 0001  // 比例先行
    // 积分I相关优化
    PID_Integral_Limit = (1 << 1),          // 0000 0010  // 积分限幅
    PID_Trapezoid_Integral = (1 << 2),      // 0000 0100  // 梯形积分
    PID_ChangingIntegrationRate = (1 << 3), // 0000 1000  // 变速积分
    // 微分D相关优化
    PID_Derivative_On_Measurement = (1 << 4), // 0001 0000  // 微分先行
    PID_OutputFilter = (1 << 5),              // 0010 0000  // 输出滤波
    PID_DerivativeFilter = (1 << 6),          // 0100 0000  // 微分滤波器
    // 错误处理
    PID_ErrorHandle = (1 << 7), // 1000 0000  // 错误处理
} PID_Improvement_e;

/* PID 报错类型枚举*/
typedef enum errorType_e
{
    PID_ERROR_NONE = 0x00U,
    PID_MOTOR_BLOCKED_ERROR = 0x01U
} ErrorType_e;

/* PID 报错处理结构体*/
typedef void *(*PID_ErrorHandler_p)(void *);
typedef struct
{
    unsigned int ERRORCount;
    ErrorType_e ERRORType;
    PID_ErrorHandler_p ErrorHandleCallback;
} PID_ErrorHandler_t;

/* PID结构体 */
typedef struct
{
    //---------------------------------- init config block
    // config parameter
    float Kp;       // 比例
    float Ki;       // 积分
    float Kd;       // 微分
    float MaxOut;   // 最大输出（必须为正数）
    float DeadBand; // 死区
    // improve parameter
    PID_Improvement_e Improve; // 优化算法选项（建议使用积分限幅，微分先行，变速积分，堵转检测）
    float IntegralLimit;       // 积分限幅
    float CoefA;               // 变速积分上限值（当err大于该值时不使用积分） For Changing Integral
    float CoefB;               // 变速积分下限值（当err小于该值时100%使用积分，在两者之间线性化0~100%）ITerm = Err*((A-abs(err)+B)/A)  when B<|err|<A+B
    float Output_LPF_RC;       // 输出滤波器 RC = 1/omegac
    float Derivative_LPF_RC;   // 微分滤波器系数

    //-----------------------------------
    // for calculating
    float Measure;      // 反馈值
    float Last_Measure; // 上一次反馈值
    float Err;          // 误差
    float Last_Err;     // 上一次误差
    float Last_ITerm;   // 上一次积分项

    float Pout;        // 比例输出
    float Iout;        // 积分输出
    float Dout;        // 微分输出
    float ITerm;       // 积分项
    float Output;      // 输出
    float Last_Output; // 上一次输出
    float Last_Dout;   // 上一次微分输出

    float Target; // 目标值(设定值)

    unsigned int Last_Time; // 上次计算时间
    float dt;               // 本次计算与上次计算的时间差

    PID_ErrorHandler_t ERRORHandler;
} PIDInstance;

/* 用于PID初始化的结构体*/
typedef struct // config parameter
{
    // basic parameter
    float Kp;
    float Ki;
    float Kd;
    float MaxOut;   // 输出限幅
    float DeadBand; // 死区

    // improve parameter
    PID_Improvement_e Improve;
    float IntegralLimit;     // 积分限幅
    float CoefA;             // AB为变速积分参数,变速积分实际上就引入了积分分离
    float CoefB;             // ITerm = Err*((A-abs(err)+B)/A)  when B<|err|<A+B
    float Output_LPF_RC;     // RC = 1/omegac
    float Derivative_LPF_RC; // 微分滤波器系数

    PID_ErrorHandler_p ErrorHandleCallback;
} PID_Init_Config_s;

/**
 * @brief 初始化PID实例
 * @todo 待修改为统一的PIDRegister风格
 * @param pid    PID实例指针
 * @param config PID初始化配置
 */
void PIDInit(PIDInstance *pid, PID_Init_Config_s *config);

/**
 * @brief 计算PID输出
 *
 * @param pid     PID实例指针
 * @param measure 反馈值
 * @param Target     设定值
 * @return float  PID计算输出
 */
float PIDCalculate(PIDInstance *pid, float measure, float Target);

#endif
