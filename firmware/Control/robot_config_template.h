/**
 * @file    robot_config_template.h
 * @brief   Robot parameter configuration template
 *
 * COPY THIS FILE to robot_config.h and fill in your robot's actual values.
 * robot_config.h is gitignored and will NOT be committed.
 *
 * All values below are PLACEHOLDERS (0.0f / 0).
 * You MUST calibrate every parameter for your specific robot.
 */

#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

/* ======================== 1. Physical Geometry (meters) ======================== */

#define ROBOT_LEG_LENGTH           0.0f    /* TODO: leg length (m) */
#define ROBOT_CHASSIS_LENGTH       0.0f    /* TODO: chassis front-rear axle distance (m) */
#define ROBOT_CHASSIS_WIDTH        0.0f    /* TODO: chassis left-right wheel distance (m) */
#define ROBOT_WHEEL_DIAMETER       0.0f    /* TODO: mecanum wheel diameter (m) */
#define ROBOT_TRACK_RADIUS         0.0f    /* TODO: track drive wheel radius (m) */
#define ROBOT_GEAR_RATIO           0.0f    /* TODO: M3508 gear ratio (motor:output), e.g. 19.0f */

/* ======================== 2. IMU / Attitude ======================== */

#define ROBOT_PITCH_TARGET         0.0f    /* TODO: IMU pitch when chassis is level (deg) */
#define ROBOT_ROLL_TARGET          0.0f    /* TODO: IMU roll when chassis is level (deg) */
#define ROBOT_DEADZONE             0.0f    /* TODO: attitude deadzone, no correction below (deg) */
#define ROBOT_RAMP_HI              0.0f    /* TODO: attitude ramp upper bound, linear-in zone (deg) */
#define ROBOT_KD_ATT_DEFAULT       0.0f    /* TODO: attitude D-gain, start from 0 tune up */

/* ======================== 3. Climbing State Machine ======================== */

#define ROBOT_DEBOUNCE_CNT         0       /* TODO: debounce count (ticks) */
#define ROBOT_ARRIVE_TOLERANCE     0.0f    /* TODO: arrival tolerance (deg) */

/* Default (hard) gains -- IDLE / P1 / P4 / DONE */
#define ROBOT_KP_DEFAULT           0.0f    /* TODO: default KP for joint position control */
#define ROBOT_KD_DEFAULT           0.0f    /* TODO: default KD for joint velocity damping */
#define ROBOT_TFF_DEFAULT          0.0f    /* TODO: default torque feedforward (Nm) */

/* Soft gains -- P2 / P3 / P5 (passive, external-force-driven) */
#define ROBOT_KP_SOFT              0.0f    /* TODO: soft-state KP (typically 0 for passive) */
#define ROBOT_KD_SOFT              0.0f    /* TODO: soft-state KD (velocity damping only) */
#define ROBOT_TFF_SOFT             0.0f    /* TODO: soft-state torque feedforward (Nm) */

/* Assist gains -- P2 / P5 anti-stall */
#define ROBOT_KP_ASSIST            0.0f    /* TODO: assist KP (small, to prevent jamming) */

/* Pitch gating for passive leg release */
#define ROBOT_PITCH_BASELINE       0.0f    /* TODO: level pitch reference for gait gating (deg) */
#define ROBOT_PITCH_DEVIATION      0.0f    /* TODO: allowed pitch deviation for level detect (deg) */

/* Phase target angles (degrees) */
#define ROBOT_IDLE_ANGLE           0.0f    /* TODO: idle/default joint angle (deg) */
#define ROBOT_P2_DONE_ANGLE        0.0f    /* TODO: P2 front leg retract completion angle (deg) */
#define ROBOT_P2_ASSIST_ANGLE      0.0f    /* TODO: P2 assist trigger angle (deg) */
#define ROBOT_P2_ASSIST_TARGET     0.0f    /* TODO: P2 assist target angle (deg) */
#define ROBOT_P2_PASSIVE_TARGET    0.0f    /* TODO: P2 front passive target before assist (deg) */
#define ROBOT_P2_REAR_TARGET       0.0f    /* TODO: P2 rear leg support angle (deg) */
#define ROBOT_P3_DONE_ANGLE        0.0f    /* TODO: P3 rear retract completion angle (deg) */
#define ROBOT_P3_REAR_RETRACT      0.0f    /* TODO: P3 rear leg full retract target (deg) */
#define ROBOT_P4_FRONT_TARGET      0.0f    /* TODO: P4 front leg lift target angle (deg) */
#define ROBOT_P4_REAR_TARGET       0.0f    /* TODO: P4 rear leg lift target angle (deg) */
#define ROBOT_P5_ASSIST_ANGLE      0.0f    /* TODO: P5 assist trigger angle (deg) */
#define ROBOT_P5_ASSIST_TARGET     0.0f    /* TODO: P5 assist target angle (deg) */
#define ROBOT_P5_REAR_TARGET       0.0f    /* TODO: P5 rear retract target angle (deg) */
#define ROBOT_P5_DONE_ANGLE        0.0f    /* TODO: P5 all-legs-done angle (deg) */

/* ======================== 4. Joint Limits & Control ======================== */

/* Default joint targets (NORMAL mode standing angles, degrees) */
#define ROBOT_J1_DEFAULT_ANGLE     0.0f    /* TODO: front-left default angle */
#define ROBOT_J2_DEFAULT_ANGLE     0.0f    /* TODO: rear-left default angle */
#define ROBOT_J3_DEFAULT_ANGLE     0.0f    /* TODO: rear-right default angle */
#define ROBOT_J4_DEFAULT_ANGLE     0.0f    /* TODO: front-right default angle */

/* NORMAL mode clamps (deg) */
#define ROBOT_NORMAL_FRONT_MIN     0.0f    /* TODO */
#define ROBOT_NORMAL_FRONT_MAX     0.0f    /* TODO */
#define ROBOT_NORMAL_REAR_MIN      0.0f    /* TODO */
#define ROBOT_NORMAL_REAR_MAX      0.0f    /* TODO */

/* CLIMB mode clamps (deg) — typically mechanical limits */
#define ROBOT_CLIMB_FRONT_MIN      0.0f    /* TODO */
#define ROBOT_CLIMB_FRONT_MAX      0.0f    /* TODO */
#define ROBOT_CLIMB_REAR_MIN       0.0f    /* TODO */
#define ROBOT_CLIMB_REAR_MAX       0.0f    /* TODO */

/* Ramp / smoothing */
#define ROBOT_RAMP_MAX_STEP        0.0f    /* TODO: max angle step per tick (deg/tick) */

/* Rescue (nose-dive protection) */
#define ROBOT_RESCUE_TRIGGER       0.0f    /* TODO: pitch threshold to trigger rescue (deg) */
#define ROBOT_RESCUE_DEBOUNCE      0       /* TODO: rescue debounce count (ticks) */
#define ROBOT_RESCUE_PHASE1_ANGLE  0.0f    /* TODO: rescue phase 1 front leg retract target (deg) */
#define ROBOT_RESCUE_PHASE2_ANGLE  0.0f    /* TODO: rescue phase 2 front leg extend target (deg) */
#define ROBOT_RESCUE_PHASE1_CLAMP  0.0f    /* TODO: rescue phase 1 front clamp min (deg) */
#define ROBOT_RESCUE_PHASE2_CLAMP  0.0f    /* TODO: rescue phase 2 front clamp min (deg) */

/* Torque feedforward — per-joint gravity compensation (Nm) */
#define ROBOT_T_FF_J1              0.0f    /* TODO */
#define ROBOT_T_FF_J2              0.0f    /* TODO */
#define ROBOT_T_FF_J3              0.0f    /* TODO */
#define ROBOT_T_FF_J4              0.0f    /* TODO */

/* Attitude KD — initialized at Joint_Ctrl_Init */
#define ROBOT_JOINT_KD_ATT         0.0f    /* TODO: attitude D-gain for NORMAL mode */

/* CAN init delay (ticks) — wait for CAN data to stabilize after boot */
#define ROBOT_CAN_INIT_DELAY_TICKS 0       /* TODO */

/* Tolerance for rescue arrival check (deg) */
#define ROBOT_RESCUE_ARRIVE_TOL    0.0f    /* TODO */

/* ======================== 5. DM4340 Motor Driver ======================== */
/* NOTE: P_MIN/MAX, V_MIN/MAX, T_MIN/MAX, KP_MAX, KD_MAX are manufacturer
   datasheet values — kept in DM4340_drv.h, NOT here */

/* Default MIT gains (runtime, overridable per-mode) */
#define ROBOT_DM4340_KP_DEFAULT    0.0f    /* TODO: default KP for MIT mode */
#define ROBOT_DM4340_KD_DEFAULT    0.0f    /* TODO: default KD for MIT mode */
#define ROBOT_DM4340_TFF_DEFAULT   0.0f    /* TODO: default T_FF for MIT mode (Nm) */

/* Mechanical joint limits (radians, motor-side) */
#define ROBOT_J1_POS_MIN           0.0f    /* TODO */
#define ROBOT_J1_POS_MAX           0.0f    /* TODO */
#define ROBOT_J2_POS_MIN           0.0f    /* TODO */
#define ROBOT_J2_POS_MAX           0.0f    /* TODO */
#define ROBOT_J3_POS_MIN           0.0f    /* TODO */
#define ROBOT_J3_POS_MAX           0.0f    /* TODO */
#define ROBOT_J4_POS_MIN           0.0f    /* TODO */
#define ROBOT_J4_POS_MAX           0.0f    /* TODO */

/* Mechanical limits in degrees */
#define ROBOT_FRONT_DEG_MIN        0.0f    /* TODO: front leg mechanical min (deg) */
#define ROBOT_FRONT_DEG_MAX        0.0f    /* TODO: front leg mechanical max (deg) */
#define ROBOT_REAR_DEG_MIN         0.0f    /* TODO: rear leg mechanical min (deg) */
#define ROBOT_REAR_DEG_MAX         0.0f    /* TODO: rear leg mechanical max (deg) */

/* Deg-to-Pos mapping parameters */
#define ROBOT_FRONT_DEG_SPAN       0.0f    /* TODO: front leg total travel (deg) */
#define ROBOT_REAR_DEG_SPAN        0.0f    /* TODO: rear leg total travel (deg) */
#define ROBOT_FRONT_DEG_OFFSET     0.0f    /* TODO: front leg deg-range offset (deg) */
#define ROBOT_REAR_DEG_BASE        0.0f    /* TODO: rear leg deg-range base (deg) */

/* ======================== 6. Chassis / Wheel PID ======================== */

#define ROBOT_WHEEL_KP              0.0f   /* TODO */
#define ROBOT_WHEEL_KI              0.0f   /* TODO */
#define ROBOT_WHEEL_KD              0.0f   /* TODO */
#define ROBOT_WHEEL_MAXOUT          0.0f   /* TODO */
#define ROBOT_WHEEL_DEADBAND        0.0f   /* TODO */
#define ROBOT_WHEEL_INTEGRAL_LIMIT  0.0f   /* TODO */
#define ROBOT_WHEEL_DERIV_LPF_RC    0.0f   /* TODO */

#define ROBOT_TRACK_KP              0.0f   /* TODO */
#define ROBOT_TRACK_KI              0.0f   /* TODO */
#define ROBOT_TRACK_KD              0.0f   /* TODO */
#define ROBOT_TRACK_MAXOUT          0.0f   /* TODO */
#define ROBOT_TRACK_DEADBAND        0.0f   /* TODO */
#define ROBOT_TRACK_INTEGRAL_LIMIT  0.0f   /* TODO */
#define ROBOT_TRACK_DERIV_LPF_RC    0.0f   /* TODO */

/* ======================== 7. PID Block Detection (pid_new.c) ======================== */

#define ROBOT_PID_BLOCK_RATIO       0.0f   /* TODO: Output/MaxOut below this → check for block */
#define ROBOT_PID_BLOCK_ERR_RATIO   0.0f   /* TODO: error/target above this → considered blocked */
#define ROBOT_PID_BLOCK_COUNT       0      /* TODO: consecutive ticks to confirm blocked */
#define ROBOT_PID_BLOCK_MIN_TARGET  0.0f   /* TODO: min target to enable block detection */

/* ======================== 8. CAN / Communication ======================== */

#define ROBOT_CAN_TIMEOUT_MS        0       /* TODO: CAN single-read timeout (ms) */

/* M3508 CAN IDs — match your C620 DIP switch settings */
#define ROBOT_CAN_ID_WHEEL_BASE     0x000  /* TODO: C620 wheel broadcast ID */
#define ROBOT_CAN_ID_WHEEL_FB_MIN   0x000  /* TODO: C620 wheel feedback ID lower bound */
#define ROBOT_CAN_ID_WHEEL_FB_MAX   0x000  /* TODO: C620 wheel feedback ID upper bound */
#define ROBOT_CAN_ID_TRACK_BASE     0x000  /* TODO: C620 track broadcast ID */
#define ROBOT_CAN_ID_TRACK_FB_MIN   0x000  /* TODO: C620 track feedback ID lower bound */
#define ROBOT_CAN_ID_TRACK_FB_MAX   0x000  /* TODO: C620 track feedback ID upper bound */
#define ROBOT_CAN_ID_PULL           0x000  /* TODO: C620 pull motor feedback ID */
#define ROBOT_CAN_ID_MOVE_MIN       0x000  /* TODO: C620 move motor feedback ID lower bound */
#define ROBOT_CAN_ID_MOVE_MAX       0x000  /* TODO: C620 move motor feedback ID upper bound */

/* ======================== 9. Debug / Infrastructure ======================== */

#define ROBOT_DEBUG_MODE            0      /* TODO: default debug output mode (1=WHEEL,2=JOINT,3=IMU,4=IMU_SPEED) */
#define ROBOT_DEBUG_THREAD_DELAY_MS 0      /* TODO: debug thread loop delay (ms) */
#define ROBOT_DEBUG_SERIAL_NAME     ""     /* TODO: debug UART device name, e.g. "serial4" */
#define ROBOT_DEBUG_BAUDRATE        0      /* TODO: debug UART baud rate */

/* ======================== 10. IMU Frame Offset ======================== */

#define ROBOT_IMU_YAW_OFFSET        0.0f   /* TODO: yaw offset between IMU and chassis frame (rad) */

#endif /* ROBOT_CONFIG_H */
