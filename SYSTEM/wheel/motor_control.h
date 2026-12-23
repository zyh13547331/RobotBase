#ifndef __MOTOR_CONTROL_H
#define __MOTOR_CONTROL_H

#include "stm32f4xx.h"
#include "motor_drive.h"
#include "pid_controller.h"
#include "timer_config.h"

// ============================================================
//  单轮速度闭环控制
//
// 1) 换向次序：PWM 归零 -> 静默 N 拍 -> 切换方向脚（避免高速直接反向）
// 2) 换向时清 PID 积分，防止积分残留导致输出偏向相反方向
// 3) 安全停车独立于 PID：关 PWM + 方向脚归零 + 恢复前静默
// 4) 无论状态如何，每拍都刷新编码器快照，避免恢复瞬间产生突变的速度增量
// ============================================================

#define MOTOR_MIN_PWM              250      // 静止起步的最小 PWM（实测，克服静摩擦）
#define MOTOR_BOOST_PWM_MAX        1000     // 堵转助推上限（= PWM_TIM_ARR；实测右轮起转需 ~700）
#define MOTOR_BOOST_STEP_PWM       150      // 每 50ms 加一档
#define MOTOR_BOOST_STEP_TICKS     5u       // 50ms = 5 拍 ×10ms
#define MOTOR_MOTION_CONFIRM_TICKS 5u       // 连续 50ms 判为在转才清助推（抗编码器毛刺）

#define MOTOR_DIR_HYST             40       // 换向滞回/死区
#define MOTOR_SPEED_EPS            20.0f    // 判定"静止"的速度阈值 (counts/s)
// 堵转判据阈值：必须显著高于编码器噪声。1 个计数/10ms = 100 counts/s，
// 用 MOTOR_SPEED_EPS(20) 判堵转会每拍被抖动静默清零（2026-12-23 实测右轮
// 卡 2.6s 起不来，就是这条）。150 ≈ 15mm/s，只有真正没转才判堵转。
#define MOTOR_STALL_EPS            150.0f
#define MOTOR_DIR_DEADTIME_TICKS   7        // 换向静默拍数（×10ms = 70ms）
#define MOTOR_SAFE_STOP_HOLD_TICKS 20       // 安全停车后禁止驱动的拍数（=200ms）

// ===== 反馈一阶低通 =====
// 履带启动/转向打滑时，10ms 速度差分会出现尖刺；编码器 3120 counts/圈
// （WHEEL_COUNTS_PER_REV），2rps 时每拍约 62 counts，
// ±1 count 的量化误差约等于 ±0.016rps，若直接送入 PID 会造成 PWM 抖动。
// 滤波只作用于送入 PID 的反馈；Wheel_GetSpeed() 仍返回原始值。
// tau 越大越平稳但响应越慢，30ms 约等于 3 拍；ENABLE=0 时为直通。
#define MOTOR_SPEED_LPF_ENABLE     1
#define MOTOR_SPEED_LPF_TAU_S      0.030f

typedef struct {
    Motor_HandleTypeDef *motor;
    PID_HandleTypeDef   *pid;

    int8_t   dir_state;       // 滞回方向状态 (-1/0/1)
    uint8_t  dir_lock;        // >0 时强制 PWM=0（换向静默/停稳保持）
    uint8_t  safe_stopped;    // 1 = 处于安全停车保持态
    float    speed;           // 最近一次实测速度 (counts/s，未滤波)
    float    speed_filt;      // 送入 PID 的滤波后速度 (counts/s)
    int32_t  enc_last;        // 上次累计编码器值
    uint8_t  stall_ticks;     // 有目标但轮子不转的连续拍数（堵转助推，诊断）
    uint8_t  motion_ticks;    // 连续判为"在转"的拍数（连续 N 拍才清助推，抗噪声）
    uint32_t stop_count;      // 进入安全停车的次数（诊断）
} WheelCtrl_t;

void    Wheel_Init(WheelCtrl_t *w, Motor_HandleTypeDef *motor, PID_HandleTypeDef *pid);
void    Wheel_SafeStop(WheelCtrl_t *w);                 // 立即安全停车 + 清 PID + 保持静默
void    Wheel_UpdateMeasurement(WheelCtrl_t *w);         // 仅采样编码器并刷新 speed/speed_filt
void    Wheel_Update(WheelCtrl_t *w, float setpoint);    // 每控制拍调用一次（内含测速）
float   Wheel_GetSpeed(const WheelCtrl_t *w);
uint8_t Wheel_IsSafeStopped(const WheelCtrl_t *w);

#endif
