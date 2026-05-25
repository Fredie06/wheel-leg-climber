/**
 * @file    Climb_Ctrl.c
 * @brief   攀爬状态机 — 手动接触确认 + pitch 门控 + MIT 弹性收缩
 *
 * 第一级台阶：
 *   P1(四腿靠拢) → Contact → P2(前软后硬收前腿) → auto → P3(pitch门控收后腿)
 *
 * 第二级台阶：
 *   P3 到位 auto → P4(四腿撑起,先前腿后后腿) → Contact → P5(前软后硬,
 *   前腿被推过-102°辅助收缩至-180°, pitch水平后后腿软化收起) → auto → DONE
 */

#include <firmament.h>
#include <math.h>
#include "Climb_Ctrl.h"
#include "Joint_Ctrl.h"
#include "DM4340_drv.h"
#include "Attitude_Balance.h"

/* ======================== 通用配置 ======================== */

#define DEBOUNCE_CNT        5       /* 去抖计数 (50Hz * 5 = 100ms)     */
#define ARRIVE_TOLERANCE    7.0f    /* 到位判断 ±7°                  */

/* ======================== 增益配置 ======================== */

/* 默认增益 — IDLE / P1 / P4 / DONE */
#define KP_DEFAULT         60.0f
#define KD_DEFAULT         12.0f
#define TFF_DEFAULT         0.0f

/* 软态增益 — P2 / P3 / P5 (KP=0 纯阻尼，不主动出力) */
#define KP_SOFT             0.0f
#define KD_SOFT             0.5f
#define TFF_SOFT            0.0f

/* 辅助增益 — P2 / P5 防卡死辅助收缩 */
#define KP_ASSIST           5.0f

/* ======================== IMU 姿态门控 ======================== */

#define PITCH_BASELINE      8.0f    /* 水平基准 pitch (°)，实测得出        */
#define PITCH_DEVIATION     5.0f    /* 允许偏差 ±5°，即 [3°,13°] 视为水平 */

/* ======================== P2 前腿收缩 → P3 ======================== */

#define P2_DONE_ANGLE       -170.0f  /* 前腿到此角度 → P3              */
#define P2_ASSIST_ANGLE     -92.0f   /* 前腿压过此角触发辅助收缩       */
#define P2_ASSIST_TARGET    -190.0f  /* 辅助收缩目标角度               */
#define P2_REAR_TARGET      -115.0f  /* 后腿目标角度（防后翻）         */

/* ======================== P3 后腿收缩 → P4 ======================== */

#define P3_DONE_ANGLE       -170.0f  /* 后腿到此角度 → P4              */

/* ======================== P4 四腿撑起（先前腿后后腿） ======================== */

#define P4_FRONT_TARGET     -110.0f  /* 前腿撑起目标角度               */
#define P4_REAR_TARGET      -145.0f  /* 后腿撑起目标角度 (TODO: 待实测) */

/* ======================== P5 收腿 → DONE ======================== */

#define P5_ASSIST_ANGLE     -115.0f  /* 前腿被推到此角触发辅助收缩     */
#define P5_ASSIST_TARGET    -180.0f  /* 前腿辅助收缩目标角度           */
#define P5_REAR_TARGET      -195.0f  /* 后腿收缩目标角度               */
#define P5_DONE_ANGLE       -170.0f  /* 四腿到位 → DONE                */

/* ======================== 静态状态变量 ======================== */

static Climb_State_t state      = CLIMB_IDLE;
static Climb_State_t prev_state = CLIMB_IDLE;
static Joint_Angle_t target;
static Joint_Angle_t actual;
static uint8_t debounce;
static uint8_t p1_arrived;         /* P1: 0=靠拢中, 1=四腿已到位    */
static uint8_t p2_assist;          /* P2: 0=被动等, 1=辅助收缩中    */
static uint8_t p3_rear_soft;       /* P3: 0=后腿保持支撑, 1=允许软化 */
static uint8_t p4_front_lifted;    /* P4: 0=前腿撑起中, 1=前腿到位   */
static uint8_t p5_front_assist;    /* P5: 0=被动等, 1=辅助收缩中    */
static uint8_t p5_rear_soft;       /* P5: 0=后腿保持支撑, 1=允许软化 */

/* ======================== 反馈→角度 ======================== */

static void update_actual(DM4340_Feedback_t fb[4])
{
    actual.deg1 = DM4340_PosToDeg(1, fb[0].pos);
    actual.deg2 = DM4340_PosToDeg(2, fb[1].pos);
    actual.deg3 = DM4340_PosToDeg(3, fb[2].pos);
    actual.deg4 = DM4340_PosToDeg(4, fb[3].pos);
}

/* ======================== 状态切换检查 ======================== */

static void check_transitions(void)
{
    uint8_t cond = 0;

    switch (state) {
    case CLIMB_IDLE:
    case CLIMB_PHASE1_APPROACH:
        break;  /* P1→P2 由 Climb_Ctrl_Contact() 手动触发 */

    case CLIMB_PHASE2_RETRACT:
        cond = (actual.deg1 < P2_DONE_ANGLE) && (actual.deg4 < P2_DONE_ANGLE);
        break;

    case CLIMB_PHASE3_REAR_RETRACT:
        cond = (actual.deg2 < P3_DONE_ANGLE) && (actual.deg3 < P3_DONE_ANGLE);
        break;

    case CLIMB_PHASE4_LIFT:
        break;  /* P4→P5 由 Climb_Ctrl_Contact() 手动触发 */

    case CLIMB_PHASE5_FRONT_RETRACT:
        /* 后腿只有软化后才能收缩到位，隐含了 pitch 门控 */
        cond = (actual.deg1 < P5_DONE_ANGLE) && (actual.deg4 < P5_DONE_ANGLE) &&
               (actual.deg2 < P5_DONE_ANGLE) && (actual.deg3 < P5_DONE_ANGLE);
        break;

    case CLIMB_DONE:
        break;
    }

    if (cond) {
        if (++debounce >= DEBOUNCE_CNT) {
            debounce = 0;
            switch (state) {
            case CLIMB_PHASE2_RETRACT:
                state = CLIMB_PHASE3_REAR_RETRACT;
                p3_rear_soft = 0;
                break;
            case CLIMB_PHASE3_REAR_RETRACT:
                state = CLIMB_PHASE4_LIFT;
                break;
            case CLIMB_PHASE5_FRONT_RETRACT:
                state = CLIMB_DONE;
                break;
            default:
                break;
            }
        }
    } else {
        debounce = 0;
    }
}

/* ======================== 增益应用（仅状态切换时） ======================== */

static void apply_gains(void)
{
    if (state == prev_state) return;
    prev_state = state;

    switch (state) {
    case CLIMB_IDLE:
        Joint_Ctrl_Set_All_Gains(KP_DEFAULT, KD_DEFAULT, TFF_DEFAULT);
        break;

    case CLIMB_PHASE1_APPROACH:
        Joint_Ctrl_Set_All_Gains(KP_DEFAULT, KD_DEFAULT, TFF_DEFAULT);
        p1_arrived = 0;
        break;

    case CLIMB_PHASE2_RETRACT:
        /* 前腿软，后腿保持默认刚度（维持 -115° 支撑） */
        Joint_Ctrl_Set_KP(1, KP_SOFT); Joint_Ctrl_Set_T_FF(1, TFF_SOFT);
        Joint_Ctrl_Set_KP(4, KP_SOFT); Joint_Ctrl_Set_T_FF(4, TFF_SOFT);
        break;

    case CLIMB_PHASE3_REAR_RETRACT:
        /* 前腿继续软；后腿不在此处软化——由 set_targets 按 pitch 门控触发 */
        break;

    case CLIMB_PHASE4_LIFT:
        p4_front_lifted = 0;
        /* 四腿默认刚度，主动撑起（先前腿后后腿，由 set_targets 控制顺序） */
        Joint_Ctrl_Set_All_Gains(KP_DEFAULT, KD_DEFAULT, TFF_DEFAULT);
        break;

    case CLIMB_PHASE5_FRONT_RETRACT:
        p5_front_assist = 0;
        p5_rear_soft   = 0;
        /* 前腿软，后腿保持默认刚度（支撑 + 防后翻） */
        Joint_Ctrl_Set_KP(1, KP_SOFT); Joint_Ctrl_Set_T_FF(1, TFF_SOFT);
        Joint_Ctrl_Set_KP(4, KP_SOFT); Joint_Ctrl_Set_T_FF(4, TFF_SOFT);
        break;

    case CLIMB_DONE:
        Joint_Ctrl_Set_All_Gains(KP_DEFAULT, KD_DEFAULT, TFF_DEFAULT);
        break;
    }
}


/* ======================== 目标设定 ======================== */

static void set_targets(void)
{
    float pitch;

    switch (state) {
    case CLIMB_IDLE:
        target.deg1 = target.deg2 = target.deg3 = target.deg4 = -90.0f;
        break;

    case CLIMB_PHASE1_APPROACH:
        target.deg1 = target.deg2 = target.deg3 = target.deg4 = -90.0f;

        if (!p1_arrived &&
            fabsf(actual.deg1 - (-90.0f)) < ARRIVE_TOLERANCE &&
            fabsf(actual.deg2 - (-90.0f)) < ARRIVE_TOLERANCE &&
            fabsf(actual.deg3 - (-90.0f)) < ARRIVE_TOLERANCE &&
            fabsf(actual.deg4 - (-90.0f)) < ARRIVE_TOLERANCE) {
            p1_arrived = 1;
        }
        break;

    case CLIMB_PHASE2_RETRACT:
        if (!p2_assist && (actual.deg1 < P2_ASSIST_ANGLE || actual.deg4 < P2_ASSIST_ANGLE)) {
            p2_assist = 1;
        }
        if (p2_assist) {
            target.deg1 = P2_ASSIST_TARGET;
            target.deg4 = P2_ASSIST_TARGET;
            Joint_Ctrl_Set_KP(1, KP_ASSIST);
            Joint_Ctrl_Set_KP(4, KP_ASSIST);
        } else {
            target.deg1 = -190.0f;
            target.deg4 = -190.0f;
        }
        target.deg2 = P2_REAR_TARGET;
        target.deg3 = P2_REAR_TARGET;
        break;

    case CLIMB_PHASE3_REAR_RETRACT:
        /* pitch 门控：车身未水平时后腿保持支撑，水平后才允许软化 */
        pitch = Attitude_Balance_Get_Pitch_Deg();
        if (!p3_rear_soft && (fabsf(pitch - PITCH_BASELINE) < PITCH_DEVIATION)) {
            p3_rear_soft = 1;
            Joint_Ctrl_Set_KP(2, KP_SOFT); Joint_Ctrl_Set_KD(2, KD_SOFT);
            Joint_Ctrl_Set_T_FF(2, TFF_SOFT);
            Joint_Ctrl_Set_KP(3, KP_SOFT); Joint_Ctrl_Set_KD(3, KD_SOFT);
            Joint_Ctrl_Set_T_FF(3, TFF_SOFT);
        }
        target.deg1 = -190.0f;
        target.deg4 = -190.0f;
        if (p3_rear_soft) {
            target.deg2 = -195.0f;
            target.deg3 = -195.0f;
        } else {
            target.deg2 = P2_REAR_TARGET;
            target.deg3 = P2_REAR_TARGET;
        }
        break;

    case CLIMB_PHASE4_LIFT:
        /* 前腿先撑起，到位后再撑后腿（防止车辆下滑） */
        target.deg1 = P4_FRONT_TARGET;
        target.deg4 = P4_FRONT_TARGET;

        if (!p4_front_lifted &&
            fabsf(actual.deg1 - P4_FRONT_TARGET) < ARRIVE_TOLERANCE &&
            fabsf(actual.deg4 - P4_FRONT_TARGET) < ARRIVE_TOLERANCE) {
            p4_front_lifted = 1;
        }

        if (p4_front_lifted) {
            target.deg2 = P4_REAR_TARGET;
            target.deg3 = P4_REAR_TARGET;
        } else {
            target.deg2 = actual.deg2;
            target.deg3 = actual.deg3;
        }
        break;

    case CLIMB_PHASE5_FRONT_RETRACT:
        /* 前腿：被动被推过 -102° 后触发辅助收缩至 -180° */
        if (!p5_front_assist && (actual.deg1 < P5_ASSIST_ANGLE || actual.deg4 < P5_ASSIST_ANGLE)) {
            p5_front_assist = 1;
        }
        if (p5_front_assist) {
            target.deg1 = P5_ASSIST_TARGET;
            target.deg4 = P5_ASSIST_TARGET;
            Joint_Ctrl_Set_KP(1, KP_ASSIST);
            Joint_Ctrl_Set_KP(4, KP_ASSIST);
        } else {
            target.deg1 = P5_ASSIST_TARGET;
            target.deg4 = P5_ASSIST_TARGET;
        }

        /* 后腿：pitch 水平后软化收起 */
        pitch = Attitude_Balance_Get_Pitch_Deg();
        if (!p5_rear_soft &&
            fabsf(actual.deg1 - P5_ASSIST_TARGET) < ARRIVE_TOLERANCE &&
            fabsf(actual.deg4 - P5_ASSIST_TARGET) < ARRIVE_TOLERANCE &&
            (fabsf(pitch - PITCH_BASELINE) < PITCH_DEVIATION)) {
            p5_rear_soft = 1;
            Joint_Ctrl_Set_KP(2, KP_SOFT); Joint_Ctrl_Set_KD(2, KD_SOFT);
            Joint_Ctrl_Set_T_FF(2, TFF_SOFT);
            Joint_Ctrl_Set_KP(3, KP_SOFT); Joint_Ctrl_Set_KD(3, KD_SOFT);
            Joint_Ctrl_Set_T_FF(3, TFF_SOFT);
        }
        if (p5_rear_soft) {
            target.deg2 = P5_REAR_TARGET;
            target.deg3 = P5_REAR_TARGET;
        } else {
            target.deg2 = P4_REAR_TARGET;
            target.deg3 = P4_REAR_TARGET;
        }
        break;

    case CLIMB_DONE:
        target = actual;
        break;
    }
}

/* ======================== 对外接口 ======================== */

void Climb_Ctrl_Init(void)
{
    state           = CLIMB_IDLE;
    prev_state      = CLIMB_IDLE;
    debounce        = 0;
    p1_arrived      = 0;
    p2_assist       = 0;
    p3_rear_soft    = 0;
    p4_front_lifted = 0;
    p5_front_assist = 0;
    p5_rear_soft    = 0;

    Joint_Ctrl_Set_Mode(JOINT_MODE_NORMAL);
}

void Climb_Ctrl_Start(void)
{
    if (state == CLIMB_IDLE) {
        state           = CLIMB_PHASE1_APPROACH;
        prev_state      = CLIMB_IDLE;
        debounce        = 0;
        p1_arrived      = 0;
        p2_assist       = 0;
        p3_rear_soft    = 0;
        p4_front_lifted = 0;
        p5_front_assist = 0;
        p5_rear_soft    = 0;
        Joint_Ctrl_Set_All_Gains(KP_DEFAULT, KD_DEFAULT, TFF_DEFAULT);
        Joint_Ctrl_Set_Mode(JOINT_MODE_CLIMB);
    }
}

void Climb_Ctrl_Contact(void)
{
    switch (state) {
    case CLIMB_PHASE1_APPROACH:
        if (p1_arrived) {
            state    = CLIMB_PHASE2_RETRACT;
            debounce = 0;
        }
        break;
    case CLIMB_PHASE4_LIFT:
        /* 前腿 + 后腿均已撑起到位，操作手确认接触第二级台阶 */
        if (p4_front_lifted &&
            fabsf(actual.deg2 - P4_REAR_TARGET) < ARRIVE_TOLERANCE &&
            fabsf(actual.deg3 - P4_REAR_TARGET) < ARRIVE_TOLERANCE) {
            state    = CLIMB_PHASE5_FRONT_RETRACT;
            debounce = 0;
        }
        break;
    default:
        break;
    }
}

void Climb_Ctrl_Reset(void)
{
    prev_state      = state;
    state           = CLIMB_IDLE;
    debounce        = 0;
    p1_arrived      = 0;
    p2_assist       = 0;
    p3_rear_soft    = 0;
    p4_front_lifted = 0;
    p5_front_assist = 0;
    p5_rear_soft    = 0;
    Joint_Ctrl_Sync_Cmd_To_Actual();
    Joint_Ctrl_Set_All_Gains(KP_DEFAULT, KD_DEFAULT, TFF_DEFAULT);
    Joint_Ctrl_Set_Mode(JOINT_MODE_NORMAL);
}

Climb_State_t Climb_Ctrl_Get_State(void)
{
    return state;
}

Joint_Angle_t Climb_Step(DM4340_Feedback_t fb[4])
{
    update_actual(fb);
    check_transitions();
    apply_gains();
    set_targets();
    return target;
}
