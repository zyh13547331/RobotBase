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
// PWM 硬上限：削电流峰值，防止 12V 轨被拉低到 MCU POR（2026-12-27 落地实测）
#define MOTOR_PWM_MAX              1000   /* TODO 实验：取消 800 硬限，看左轮堵转是否因扭矩不足 */
#define MOTOR_DIR_HYST             40       // 换向滞回/死区
#define MOTOR_SPEED_EPS            20.0f    // 判定"静止"的速度阈值 (counts/s)
#define MOTOR_STALL_TICKS          150     // 有目标且不转连续 1.5s -> 判堵转（不看 PWM 大小）
#define MOTOR_KICK_TICKS           14      // 反向点动总拍数（含前后空档）
#define MOTOR_KICK_PWM_TICKS       10      // 其中给反向 PWM 的拍数
#define MOTOR_KICK_PWM             400     // 反向点动占空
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
    uint16_t stall_ticks;     // 堵转计数（满 PWM 且不动）
    uint16_t kick_ticks;      // >0 = 正在反向点动重试
} WheelCtrl_t;

void    Wheel_Init(WheelCtrl_t *w, Motor_HandleTypeDef *motor, PID_HandleTypeDef *pid);
void    Wheel_SafeStop(WheelCtrl_t *w);                 // 立即安全停车 + 清 PID + 保持静默
void    Wheel_UpdateMeasurement(WheelCtrl_t *w);         // 仅采样编码器并刷新 speed/speed_filt
void    Wheel_Update(WheelCtrl_t *w, float setpoint);    // 每控制拍调用一次（内含测速）
float   Wheel_GetSpeed(const WheelCtrl_t *w);
uint8_t Wheel_IsSafeStopped(const WheelCtrl_t *w);

#endif
