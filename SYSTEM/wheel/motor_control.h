#ifndef __MOTOR_CONTROL_H
#define __MOTOR_CONTROL_H

#include "stm32f4xx.h"
#include "motor_drive.h"
#include "pid_controller.h"
#include "timer_config.h"

// ============================================================
//  单轮速度闭环控制（含换向静默、滞回、安全停车）
//
//  设计要点（针对原 DriveMotor 的安全缺陷）：
//   1. 换向必须先 PWM 归零 -> 静默若干拍 -> 再切方向脚，
//      杜绝“高速时直接反向”造成的反向制动/反向驱动。
//   2. 换向时清 PID 积分，避免旧的积分残留把输出顶到反向。
//   3. 安全停车是独立路径：绕过 PID，直接关 PWM + 方向脚归零，
//      并在恢复起步前保持若干拍静默。
//   4. 无论处于什么状态，每拍都刷新编码器快照，
//      避免恢复瞬间算出巨大速度增量。
// ============================================================

#define MOTOR_MIN_PWM              100      // 静止起步的最小 PWM（克服静摩擦）
#define MOTOR_DIR_HYST             25       // 换向滞回/死区
#define MOTOR_SPEED_EPS            20.0f    // 判定“静止”的速度阈值 (counts/s)
#define MOTOR_DIR_DEADTIME_TICKS   3        // 换向静默拍数（×10ms = 30ms）
#define MOTOR_SAFE_STOP_HOLD_TICKS 20       // 安全停车后禁止驱动的拍数（=200ms）

typedef struct {
    Motor_HandleTypeDef *motor;
    PID_HandleTypeDef   *pid;

    int8_t   dir_state;       // 滞回方向状态 (-1/0/1)
    uint8_t  dir_lock;        // >0 时强制 PWM=0（换向静默/停稳保持）
    uint8_t  safe_stopped;    // 1 = 处于安全停车保持态
    float    speed;           // 最近一次实测速度 (counts/s)
    int32_t  enc_last;        // 上次累计编码器值
    uint32_t stop_count;      // 进入安全停车的次数（诊断用）
} WheelCtrl_t;

void    Wheel_Init(WheelCtrl_t *w, Motor_HandleTypeDef *motor, PID_HandleTypeDef *pid);
void    Wheel_SafeStop(WheelCtrl_t *w);                 // 立即安全停车 + 清 PID + 保持静默
void    Wheel_Update(WheelCtrl_t *w, float setpoint);    // 每控制拍调用一次
float   Wheel_GetSpeed(const WheelCtrl_t *w);
uint8_t Wheel_IsSafeStopped(const WheelCtrl_t *w);

#endif
