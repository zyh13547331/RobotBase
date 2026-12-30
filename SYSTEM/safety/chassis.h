#ifndef __CHASSIS_H
#define __CHASSIS_H

#include "stm32f4xx.h"
#include <stdint.h>
#include "timer_config.h"
#include "comm_protocol.h"
#include "motor_control.h"

// ============================================================
//  底盘安全监督器（在 TIM6 控制中断中每拍执行，100Hz）
//
//  放在中断而非主循环执行的原因：主循环可能被 GPS 解析、
//  超声波轮询、printf 等阻塞，中断不受其影响，
//  因此主循环异常时仍能在超时窗口内进入安全状态。
//
//  状态优先级（高 -> 低）：
//    FAULT > ESTOP > OBSTACLE > SENSOR_FAULT > LINK_LOST > DISABLED > RUN
//  仅 RUN 状态输出 PWM，其余状态均调用 Wheel_SafeStop()。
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
// 换算（car_v3 驱动齿盘分度圆直径 100.46mm）：
//   counts/s = mm/s * 3120/(pi*100.46) = mm/s * 9.886
// 理论上限（3S 满电 12.6V，183rpm@12V 对应约 192rpm）：192*pi*100.46/60 = 1010mm/s。
//   500mm/s 的限速约占理论上限的 49.5%，带载/上坡余量比旧车充足。
//   上车后仍需按地面距离法复测 D_eff 与左右轮一致性。
// 反向时先按减速度降至 0，再按加速度建立反向速度。
#define CHASSIS_MAX_WHEEL_MMPS      500     // 实际运行速度上限 (mm/s) = 1.58 rps = 4944 counts/s
#define CHASSIS_MAX_CMD_MMPS        2000    // 下行单帧允许的原始上限（超出先裁剪再限幅）
#define CHASSIS_ACCEL_MMPS2         800     // 加速斜坡 (mm/s^2)：0→500 约 0.6s，手感同原 0→300
#define CHASSIS_DECEL_MMPS2         1200    // 减速斜坡 (mm/s^2)

// ---- 反向保护 ----
// 目标方向与实测速度相反且 |实测速度| > 阈值时把目标钳为 0，
// 待轮速下降后再反向，避免反向制动/反向驱动
#define CHASSIS_REVERSE_GUARD       1
#define CHASSIS_REVERSE_EPS_MMPS    200     // (mm/s)

// ---- 原地转向（履带保护）----
// 履带原地转向靠两侧滑移实现：对地面拖痕大、堵转电流最高，且打滑时
// 编码器反馈与真实位移偏差最大。本开关仅作用于左右目标符号相反的工况，
// 单侧为 0 的普通差速转弯不受影响。
//   0 = 不限制；1 = 限速（两轮等比缩放，转向中心不变）；2 = 禁止（目标归 0）
// 缩放位于斜坡之前，因此不会阶跃。
// 本车（car_v3 中心距 324mm / 12V）允许原地转，默认先给 50%，
// 台架确认不过流、不拖印后可改 0 或把 SCALE 提到 80~100。
#define CHASSIS_PIVOT_MODE          1
#define CHASSIS_PIVOT_SCALE         50      // 百分比 (1~100)

// ---- 链路与命令有效期 ----
#define CHASSIS_LINK_TIMEOUT_MS     500u
#define CHASSIS_LINK_TIMEOUT_TICKS  (CHASSIS_LINK_TIMEOUT_MS / CTRL_TICK_MS)

// ---- 超声波避障 ----
// 0 = 超声波只上报距离，不参与任何强制减速/停车（近障碍也不再 OBSTACLE）
// 1 = 近障碍减速/停车：us_min < SLOW(30cm) 线性限速、<= STOP(10cm) 强制停车
//     （state 进 OBSTACLE）。（R7 之后的补充，2026-12-30 启用）
#define CHASSIS_US_LIMIT_ENABLE     1
#define CHASSIS_US_STOP_CM          10u     // 低于此距离强制停车
#define CHASSIS_US_SLOW_CM          30u     // 低于此距离线性限速（到 STOP 处降为 0）
#define CHASSIS_US_STOP_DEBOUNCE_TICKS   2u     // 连续 N 拍才判定障碍（防单次抖动）
#define CHASSIS_US_CLEAR_DEBOUNCE_TICKS  8u     // 连续 N 拍清晰才解除
// 清障幅值迟滞：已判 OBSTACLE 后，需 us_min > STOP + HYST 才允许清障。
// 否则 readings 正好卡在 10cm 上下时 state 会在 RUN/OBSTACLE 间来回抖
// （2026-12-30 整机栈实跑复现）。置障碍仍用 us_min <= STOP，不受影响。
#define CHASSIS_US_HYST_CM          5u
// 超声"采样停滞"：开阔场地下无回波属正常，只有轮次计数完全不推进
// （驱动/定时器停止）才判为采样停滞
#define CHASSIS_US_STALE_MS         1500u
#define CHASSIS_US_STALE_TICKS      (CHASSIS_US_STALE_MS / CTRL_TICK_MS)
// 0 = 只置 CHASSIS_FLAG_US_STALE 上报，不锁死运动（2026-10 起）
// 1 = 采样停滞 1.5s -> CHASSIS_SENSOR_FAULT（R7 联锁，2026-12-30 启用）
#define CHASSIS_US_REQUIRE          1

// ---- 超声"全体无回波"（与采样停滞是两个独立判据）----
// 轮次正常推进但三路均无有效距离：Echo 断线、探头损坏、被遮挡。
// "超时无回波"同样算完成一轮，故采样停滞无法覆盖此种情形。
// 阈值取 3s（HC-SR04 量程 4m，开阔地长时间三路无回波物理上可能），
// 任一路恢复有效距离即清零。
// 0 = 只置 CHASSIS_FLAG_US_STALE 上报，不锁死运动（2026-10 起）
// 1 = 三路无回波 3s -> CHASSIS_SENSOR_FAULT（R7 联锁，2026-12-30 启用；
//     注意：开阔地 >4m 连续 3s 无回波也会锁死，场地要留意）
#define CHASSIS_US_BLIND_REQUIRE    1
#define CHASSIS_US_BLIND_MS         3000u
#define CHASSIS_US_BLIND_TICKS      (CHASSIS_US_BLIND_MS / CTRL_TICK_MS)

// ---- IMU ----
// 速度闭环不依赖姿态，姿态仅上报。0 = 仅 flags 标注不禁止运动；
// 1 = IMU 1s 无数据 -> CHASSIS_SENSOR_FAULT（R7 联锁，2026-12-30 启用）
#define CHASSIS_IMU_REQUIRE         1
#define CHASSIS_IMU_STALE_MS        1000u
#define CHASSIS_IMU_STALE_TICKS     (CHASSIS_IMU_STALE_MS / CTRL_TICK_MS)

// ---- 诊断信息 ----
typedef struct {
    uint8_t  state;
    uint8_t  flags;
    uint16_t us_min_cm;
    uint8_t  link_alive;
    uint8_t  cmd_ticks_left;
    uint8_t  us_blind;              // 1 = 三路超声均无有效回波（本拍判定）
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
