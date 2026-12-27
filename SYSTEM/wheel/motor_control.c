#include "motor_control.h"

void Wheel_Init(WheelCtrl_t *w, Motor_HandleTypeDef *motor, PID_HandleTypeDef *pid) {
    if (w == 0 || motor == 0 || pid == 0) return;

    w->motor        = motor;
    w->pid          = pid;
    w->dir_state    = 0;
    w->dir_lock     = 0;
    w->safe_stopped = 1;        // 上电默认处于安全停车态，由上层放行后才能驱动
    w->speed        = 0.0f;
    w->speed_filt   = 0.0f;
    w->enc_last     = motor->encoder_count;
    w->stall_ticks  = 0;
    w->motion_ticks = 0;
    w->stop_count   = 0;
    w->stall_ticks  = 0;
    w->kick_ticks   = 0;

    Motor_SafeStop(motor);
    PID_Reset(pid);
}

void Wheel_SafeStop(WheelCtrl_t *w) {
    if (w == 0) return;

    // 顺序很重要：先清 PID 状态，再关功率，最后清方向
    PID_Reset(w->pid);
    w->dir_state    = 0;
    w->dir_lock     = MOTOR_SAFE_STOP_HOLD_TICKS;
    w->safe_stopped = 1;
    w->stall_ticks  = 0;
    w->motion_ticks = 0;
    w->stop_count++;
    w->stall_ticks  = 0;
    w->kick_ticks   = 0;
    Motor_SafeStop(w->motor);
}

float Wheel_GetSpeed(const WheelCtrl_t *w) {
    return (w != 0) ? w->speed : 0.0f;
}

uint8_t Wheel_IsSafeStopped(const WheelCtrl_t *w) {
    return (w != 0) ? w->safe_stopped : 1u;
}

// 仅测速：采样编码器 -> counts/s -> 低通。
// 与驱动状态解耦，任何状态（含安全停车/被推动）都必须每拍调用，
// 否则 speed 会冻结在旧值（上行帧轮速恒为 0）且恢复驱动时出现巨大增量。
void Wheel_UpdateMeasurement(WheelCtrl_t *w) {
    int32_t delta;

    if (w == 0 || w->motor == 0) return;

    Motor_UpdateEncoder(w->motor);
    delta = w->motor->encoder_count - w->enc_last;
    w->enc_last = w->motor->encoder_count;
    w->speed = (float)delta / PID_DT;
    w->motor->speed_rps = w->speed / (float)WHEEL_COUNTS_PER_REV;

    // 反馈一阶低通（仅 PID 使用）：y += alpha*(x - y), alpha = dt/(tau+dt)
#if MOTOR_SPEED_LPF_ENABLE
    {
        const float alpha = PID_DT / (MOTOR_SPEED_LPF_TAU_S + PID_DT);
        w->speed_filt += alpha * (w->speed - w->speed_filt);
    }
#else
    w->speed_filt = w->speed;
#endif
}

// 每控制拍调用（TIM6 中断上下文，必须是有界的短执行时间）
void Wheel_Update(WheelCtrl_t *w, float setpoint) {
    int32_t mag;
    float   out;
    int8_t  want;

    if (w == 0 || w->motor == 0 || w->pid == 0) return;

    // ---- 1. 测速：任何状态都要刷新，避免恢复驱动时出现巨大增量 ----
    Wheel_UpdateMeasurement(w);

    // ---- 2. 安全停车保持态：只允许保持输出为 0 ----
    if (w->safe_stopped) {
        Motor_StopPWM(w->motor);
        if (w->dir_lock > 0u) {
            w->dir_lock--;
        } else {
            // 静默期结束，允许重新起步；PID 已在停车时清零
            w->safe_stopped = 0;
        }
        return;
    }

    // ---- 3. 换向静默：功率已断，等待足够拍数再动作 ----
    if (w->dir_lock > 0u) {
        w->dir_lock--;
        Motor_StopPWM(w->motor);
        return;
    }

    // ---- 3b. 堵转自恢复：反向点动重试（电刷接触不良/死点）----
    if (w->kick_ticks > 0u) {
        w->kick_ticks--;
        if (w->kick_ticks >= MOTOR_KICK_PWM_TICKS) {
            Motor_StopPWM(w->motor);                        // 先断电
        } else if (w->kick_ticks > 0u) {
            Motor_SetDirection(w->motor, (int8_t)(-w->dir_state));
            Motor_SetPWM(w->motor, MOTOR_KICK_PWM);         // 短促反向脉冲
        } else {
            Motor_StopPWM(w->motor);
            w->dir_lock = MOTOR_DIR_DEADTIME_TICKS;         // 回正向前静默
        }
        return;
    }

    // ---- 4. PID（位置式，dt 与控制周期一致）----
    // 反馈用滤波值，原始值保留在 w->speed（供上报/反向保护）
    w->pid->setpoint = setpoint;
    out = PID_Update(w->pid, w->speed_filt);

    // ---- 5. 方向意图：只由 setpoint 符号决定 ----
    // 旧实现按 PID 输出符号换向：超调时 out 变负就翻向（停 70ms + 清 PID），
    // → 「超调→反向→再超调」极限环，落地表现为剧烈抖动、速度读数为负。
    // 换向只应在目标真的反向时发生；过冲只把功率降到 0（滑行）吸收。
    if (setpoint > MOTOR_SPEED_EPS) {
        want = 1;
    } else if (setpoint < -MOTOR_SPEED_EPS) {
        want = -1;
    } else {
        // 目标为 0：立刻断功率 + 清 PID。否则积分残值会让车"停稳还在爬"。
        // dir_state 保持不变：同向再次起步无需换向静默，抖振的 0 帧也不会被强制换向。
        PID_Reset(w->pid);
        w->stall_ticks = 0;
        Motor_StopPWM(w->motor);
        return;
    }

    if (want != w->dir_state) {
        // 断功率 -> 方向脚归零 -> 静默；本拍不再输出 PWM。
        // dir_state 记为新的方向意图（不是 0），否则下次 want(±1) 永远 != 0，
        // 会反复进入本分支而永远到不了下面的输出步骤。
        Motor_StopPWM(w->motor);
        Motor_SetDirection(w->motor, 0);
        w->dir_state = want;
        w->dir_lock  = MOTOR_DIR_DEADTIME_TICKS;
        PID_Reset(w->pid);
        return;
    }

    if (w->dir_state == 0) {
        // 无方向意图：保持停止
        Motor_StopPWM(w->motor);
        return;
    }

    // ---- 6. 幅值裁剪 + 静止起步补偿 ----
    // 只允许「朝方向意图」的功率：过冲（PID 输出反向）时只滑行，不给反向 PWM
    {
        const float fwd_out = (w->dir_state > 0) ? out : -out;
        if (fwd_out <= 0.0f) {
            Motor_SetDirection(w->motor, w->dir_state);
            Motor_SetPWM(w->motor, 0);
            return;
        }
        mag = (int32_t)fwd_out;
    }
    if (mag > (int32_t)w->motor->pwm_period) {
        mag = (int32_t)w->motor->pwm_period;
    }

    // ---- 7. 静止起步 / 堵转助推 ----
    // 仅当有速度需求且电机确实未转动时介入；setpoint=0 时绝不给 PWM
    // （否则停稳后仍被抬到 MOTOR_MIN_PWM 造成"目标为 0 仍在爬行"）。
    // 新电机静摩擦比旧电机大：只给 MOTOR_MIN_PWM 顶不动时会「卡住 1.6s 才
    // 慢慢爬起来」（2026-12-23 实测右轮）。故按 100ms 一档逐级抬高，
    // 转起来立刻归零，不参与稳态输出。
    {
        const float spd_abs = (w->speed < 0.0f) ? -w->speed : w->speed;
        const float sp_abs = (setpoint < 0.0f) ? -setpoint : setpoint;
        // 用 MOTOR_STALL_EPS（不是 MOTOR_SPEED_EPS）：后者只有 2mm/s，会被
        // 编码器 1 个计数的抖动（100counts/s）判成"已转"，助推永远不触发。
        // 另需连续 MOTOR_MOTION_CONFIRM_TICKS 拍都判为"在转"才清助推：
        // 电机堵转时 PWM 开关会在编码器上打 ±10mm/s 毛刺，单拍就被骗清零
        // （2026-12-23 实测：右轮因此卡 1.1s 才起转）。
        if (sp_abs >= MOTOR_SPEED_EPS) {
            if (spd_abs >= MOTOR_STALL_EPS) {
                if (w->motion_ticks < 255u) {
                    w->motion_ticks++;
                }
                if (w->motion_ticks >= MOTOR_MOTION_CONFIRM_TICKS) {
                    w->stall_ticks = 0;
                }
            } else {
                w->motion_ticks = 0;
                if (w->stall_ticks < 255u) {
                    w->stall_ticks++;
                }
            }
            if (w->stall_ticks > 0u) {
                int32_t boost = (int32_t)MOTOR_MIN_PWM
                  + (int32_t)(w->stall_ticks / MOTOR_BOOST_STEP_TICKS) * MOTOR_BOOST_STEP_PWM;
                if (boost > MOTOR_BOOST_PWM_MAX) {
                    boost = MOTOR_BOOST_PWM_MAX;
                }
                if (mag < boost) {
                    mag = boost;
                }
            }
        } else {
            w->stall_ticks = 0;
            w->motion_ticks = 0;
        }
    }
    // PWM 硬上限：无论 PID 想要多少都不超过 MOTOR_PWM_MAX（削电流峰值）
    if (mag > MOTOR_PWM_MAX) {
        mag = MOTOR_PWM_MAX;
    }
    if (mag < 5) {
        mag = 0;
    }

    // ---- 7. 堵转自恢复：满占空仍不转 -> 反向点一下再重试 ----
    {
        const float spd_abs = (w->speed  < 0.0f) ? -w->speed  : w->speed;
        const float sp_abs  = (setpoint  < 0.0f) ? -setpoint  : setpoint;
        if (sp_abs >= MOTOR_SPEED_EPS &&
            spd_abs <  MOTOR_SPEED_EPS) {
            if (++w->stall_ticks >= (uint16_t)MOTOR_STALL_TICKS) {
                w->stall_ticks = 0;
                PID_Reset(w->pid);
                w->kick_ticks = (uint16_t)MOTOR_KICK_TICKS;
                Motor_StopPWM(w->motor);
                return;
            }
        } else {
            w->stall_ticks = 0;
        }
    }

    // 先写方向再给 PWM，避免方向脚与占空比瞬间不一致
    Motor_SetDirection(w->motor, w->dir_state);
    Motor_SetPWM(w->motor, mag);
}
