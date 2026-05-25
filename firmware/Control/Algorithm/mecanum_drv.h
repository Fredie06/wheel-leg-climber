/**
 * @file    mecanum_drv.h
 * @brief   麦克纳姆轮运动学解算
 */

#ifndef MECANUM_DRV_H
#define MECANUM_DRV_H

/* 底盘几何参数: 前后轴距 / 左右轮距 (m) */
#define CHASIS_LENGTH 0.4f         //底盘的长
#define CHASIS_WIDTH  0.296f       //底盘的宽
#define LEG_LENGTH    0.15f        //关节长

/* 坐标系选择: 0 = 机体坐标系(摇杆前=车头方向), 1 = 地面坐标系(摇杆前=场地北向) */
#define COORD_FRAME_GROUND 1

typedef struct {
    float wheel_speed[4];   /* 0=左前, 1=左后, 2=右后, 3=右前 */
} Mecanum_Speed_t;

/**
 * @brief 麦克纳姆轮速度解算
 * @param vx           侧向速度 (m/s)，向右为正
 * @param vy           前后速度 (m/s)，向前为正
 * @param omega        角速度 (rad/s)，逆时针为正
 */
Mecanum_Speed_t Mecanum_Speed_Calc(float vx, float vy, float omega);

/**
 * @brief 地面参考系麦轮解算
 * 
 * @param vx            m/s,   相对地面速度，向东为正
 * @param vy            m/s,   相对地面速度，向北为正
 * @param omega         rad/s, 逆时针为正
 * @return Mecanum_Speed_t 
 */
Mecanum_Speed_t Mecanum_Ground_Speed_Calc(float vx, float vy, float omega);

#endif
