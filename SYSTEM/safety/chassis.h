#ifndef __CHASSIS_H
#define __CHASSIS_H

#include "stm32f4xx.h"
#include <stdint.h>
#include "timer_config.h"
#include "comm_protocol.h"
#include "motor_control.h"

// ============================================================
//  底盘安全监督器
//
//  为什么需要它：
//    原设计把"失联停车"放在主循环 Comm_Task 里，而主循环会被
//    GPS 解析、超声波轮询、阻塞式 printf 卡住；TIM6 控制中断却不会停。
//    结果是主循环一卡，电机仍按上一次的目标继续跑。
//
//  本模块的所有判定都在 TIM6 控制中断里完成（100Hz），
//  与被控对象同拍，任何上层卡死都会在超时窗口内落到安全状态。
//
//  状态优先级（高 -> 低）：
//    FAULT > ESTOP > OBSTACLE > SENSOR_FAULT > LINK_LOST > DISABLED > RUN
//  只有 RUN 允许输出 PWM，其余状态一律走 Wheel_SafeStop()。
// ============================================================

typedef enum {
    CHASSIS_BOOT = 0,        // 上电尚未收到任何命令
    CHASSIS_DISABLED,        // 收到命令但未使能（flags bit0=0）
    CHASSIS_RUN,             // 正常受控运行
    CHASSIS_LINK_LOST,       // 下行链路超时
    CHASSIS_ESTOP,           // 急停锁存
    CHASSIS_OBSTACLE,        // 近障碍强制停车
    CHASSIS_SENSOR_FAULT,    // 必需传感器失效
    CHASSIS_FAULT            // 内部故障锁存（需明确清除）
} ChassisState_t;

// 上行帧 flags 位定义（与 TOOLS/rdk_x5_comm.py 保持一致）
#define CHASSIS_FLAG_LINK_OK        0x01    // 下行链路在超时窗口内
#define CHASSIS_FLAG_MOTION_EN      0x02    // 允许运动（== RUN）
#define CHASSIS_FLAG_ESTOP          0x04    // 急停已锁存
#define CHASSIS_FLAG_OBSTACLE       0x08    // 近障碍停车中
#define CHASSIS_FLAG_IMU_STALE      0x10    // IMU 数据过期
#define CHASSIS_FLAG_US_STALE       0x20    // 超声采样停滞
#define CHASSIS_FLAG_FAULT          0x40    // 内部故障已锁存
#define CHASSIS_FLAG_CMD_EXPIRED    0x80    // 命令超期（无有效在期命令）

// ============================================================
//  可调参数（标定/验收时主要改这里）
// ============================================================

// ---- 速度限幅与斜坡 ----
// CHASSIS_MAX_WHEEL_MMPS 必须与轮径标定一起核对：
//   counts/s = mm/s × WHEEL_COUNTS_PER_REV / (π × WHEEL_DIAMETER_MM)
#define CHASSIS_MAX_WHEEL_MMPS      500     // 实际运行速度上限 (mm/s)
#define CHASSIS_MAX_CMD_MMPS        2000    // 下行单帧允许的原始上限（超出先裁剪再限幅）
#define CHASSIS_ACCEL_MMPS2         800     // 加速斜坡 (mm/s^2)
#define CHASSIS_DECEL_MMPS2         1500    // 减速斜坡 (mm/s^2)

// ---- 反向保护 ----
// 目标符号与实测速度符号相反、且实测速度仍大于该阈值时，
// 把目标钳在 0，等车轮慢下来再反向，避免"反向驱动/反向制动"
#define CHASSIS_REVERSE_GUARD       1
#define CHASSIS_REVERSE_EPS_MMPS    100     // (mm/s)

// ---- 链路与命令有效期 ----
#define CHASSIS_LINK_TIMEOUT_MS     500u
#define CHASSIS_LINK_TIMEOUT_TICKS  (CHASSIS_LINK_TIMEOUT_MS / CTRL_TICK_MS)

// ---- 超声波避障 ----
#define CHASSIS_US_LIMIT_ENABLE     1
#define CHASSIS_US_STOP_CM          25u     // 低于此距离强制停车
#define CHASSIS_US_SLOW_CM          60u     // 低于此距离线性限速（到 STOP 处降为 0）
#define CHASSIS_US_STOP_DEBOUNCE_TICKS   2u     // 连续 N 拍才判定障碍（防单次抖动）
#define CHASSIS_US_CLEAR_DEBOUNCE_TICKS  8u     // 连续 N 拍清晰才解除
// 超声"采样停滞"判定（不是"无回波"）：
// 开阔场地下无回波是正常现象，只有轮次计数完全不推进才说明驱动/定时器死了
#define CHASSIS_US_STALE_MS         1500u
#define CHASSIS_US_STALE_TICKS      (CHASSIS_US_STALE_MS / CTRL_TICK_MS)
#define CHASSIS_US_REQUIRE          1       // 1 = 采样停滞判为 SENSOR_FAULT 并禁止运动

// ---- 超声"全体无回波"判定（与上面的"采样停滞"是两件事）----
//   采样停滞   = 轮次计数不推进：驱动/定时器死了
//   全体无回波 = 轮次正常推进，但三路都拿不到有效距离：
//                Echo 线脱落、探头损坏、被遮挡失效……
// 原实现只有前者。后者完全无法判定 —— 因为"超时无回波"也算完成一轮，
// 所以拔掉三路 Echo 后轮次照常推进、us_stale 恒为 0，车会带着零避障
// 能力正常运行（验收清单 2.10 期望的 SENSOR_FAULT 实际永远不会出现）。
//
// 取舍：开阔场地上三路都收不到回波在物理上是可能的（HC-SR04 量程 4m），
// 因此阈值取得较长（3s），并且只要任何一路恢复有效距离就立刻清零。
// 若你的实际场地确实会出现长时间三路无回波，把下面的开关改成 0。
#define CHASSIS_US_BLIND_REQUIRE    1
#define CHASSIS_US_BLIND_MS         3000u
#define CHASSIS_US_BLIND_TICKS      (CHASSIS_US_BLIND_MS / CTRL_TICK_MS)

// ---- IMU ----
// 底盘速度闭环本身不依赖姿态，姿态只上报；默认不因 IMU 过期而禁止运动，
// 但会在 flags 里报出来供上位机决策。
#define CHASSIS_IMU_REQUIRE         0
#define CHASSIS_IMU_STALE_MS        1000u
#define CHASSIS_IMU_STALE_TICKS     (CHASSIS_IMU_STALE_MS / CTRL_TICK_MS)

// ---- 诊断信息 ----
typedef struct {
    uint8_t  state;
    uint8_t  flags;
    uint16_t us_min_cm;
    uint8_t  link_alive;
    uint8_t  cmd_ticks_left;
    uint8_t  us_blind;              // 1 = 三路超声持续无有效回波（本拍判定结果）
    uint32_t estop_count;
    uint32_t obstacle_count;
    uint32_t link_lost_count;
    uint32_t blocked_cmd_count;     // 因状态不允许而丢弃的使能命令数
} Chassis_Stats_t;

// ========== 生命周期 ==========
// left/right 为两个轮控制器（由 Function.c 持有），Chassis 只读其测速结果
void Chassis_Init(WheelCtrl_t *left, WheelCtrl_t *right);
void Chassis_Update(void);                  // TIM6 中断每拍调用

// ========== 状态查询 ==========
ChassisState_t Chassis_GetState(void);
const char*    Chassis_StateToString(ChassisState_t st);
uint8_t        Chassis_GetFlags(void);
uint8_t        Chassis_IsRunAllowed(void);
int32_t        Chassis_GetSetpointLeft(void);    // counts/s（已斜坡/限速）
int32_t        Chassis_GetSetpointRight(void);
void           Chassis_GetStats(Chassis_Stats_t *st);

// ========== 输入（主循环/中断均可调用）==========
void Chassis_OnDownlink(const Comm_DownCmd_t *cmd);   // 收到合法下行帧
void Chassis_RequestEstop(void);                      // 控制台/内部急停
void Chassis_ClearEstop(void);
void Chassis_LatchFault(uint8_t code);                // 锁存故障（如 IWDG 复位）
void Chassis_ClearFault(void);
uint8_t Chassis_IsFaultLatched(void);
uint8_t Chassis_GetFaultCode(void);
uint8_t Chassis_IsEstopLatched(void);

#endif
