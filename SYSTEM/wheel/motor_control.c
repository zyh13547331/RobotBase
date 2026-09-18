#include "motor_control.h"

void Wheel_Init(WheelCtrl_t *w, Motor_HandleTypeDef *motor, PID_HandleTypeDef *pid) {
    if (w == 0 || motor == 0 || pid == 0) return;

    w->motor        = motor;
    w->pid          = pid;
    w->dir_state    = 0;
    w->dir_lock     = 0;
    w->safe_stopped = 1;        // 上电默认处于安全停车态，由上层放行后才能驱动
    w->speed        = 0.0f;
    w->enc_last     = motor->encoder_count;
    w->stop_count   = 0;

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
    w->stop_count++;
    Motor_SafeStop(w->motor);
}

float Wheel_GetSpeed(const WheelCtrl_t *w) {
    return (w != 0) ? w->speed : 0.0f;
}

uint8_t Wheel_IsSafeStopped(const WheelCtrl_t *w) {
    return (w != 0) ? w->safe_stopped : 1u;
}

// 每控制拍调用（TIM6 中断上下文，必须是有界的短执行时间）
void Wheel_Update(WheelCtrl_t *w, float setpoint) {
    int32_t delta;
    int32_t mag;
    float   out;
    int8_t  want;

    if (w == 0 || w->motor == 0 || w->pid == 0) return;

    // ---- 1. 测速：任何状态都要刷新，避免恢复驱动时出现巨大增量 ----
    Motor_UpdateEncoder(w->motor);
    delta = w->motor->encoder_count - w->enc_last;
    w->enc_last = w->motor->encoder_count;
    w->speed = (float)delta / PID_DT;
    w->motor->speed_rps = w->speed / (float)WHEEL_COUNTS_PER_REV;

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

    // ---- 4. PID（位置式，dt 与控制周期严格一致）----
    w->pid->setpoint = setpoint;
    out = PID_Update(w->pid, w->speed);

    // ---- 5. 滞回换向：仅在输出超过阈值时才改变方向意图 ----
    if (out > (float)MOTOR_DIR_HYST) {
        want = 1;
    } else if (out < -(float)MOTOR_DIR_HYST) {
        want = -1;
    } else {
        want = w->dir_state;
    }

    if (want != w->dir_state) {
        // 断功率 -> 方向脚归零 -> 静默，本拍不再输出 PWM
        Motor_StopPWM(w->motor);
        Motor_SetDirection(w->motor, 0);
        // 记录【新的方向意图】，而不是写成 0。
        // 写成 0 会让下一次进入本函数时 want(±1) 永远 != dir_state(0)，
        // 于是反复走进本分支、反复 Motor_StopPWM + PID_Reset 后 return，
        // 下面"第 6 步"的 SetDirection/SetPWM 永远不可达 —— 电机拿不到任何 PWM。
        // 正确语义：先记下目标方向，静默期结束后由第 6 步按该方向输出。
        w->dir_state = want;
        w->dir_lock  = MOTOR_DIR_DEADTIME_TICKS;
        // 换向必须清积分：否则旧的积分残留会让输出立刻压在反向
        PID_Reset(w->pid);
        return;
    }

    if (w->dir_state == 0) {
        // 无方向意图：保持停止
        Motor_StopPWM(w->motor);
        return;
    }

    // ---- 6. 幅值裁剪 + 静止起步补偿 ----
    mag = (int32_t)((out < 0.0f) ? -out : out);
    if (mag > (int32_t)w->motor->pwm_period) {
        mag = (int32_t)w->motor->pwm_period;
    }

    // 仅当电机确实静止（还没转起来）时才用最小 PWM 强制启动；
    // 一旦转起来就跟随 PID 输出，可平滑降到低值以匹配目标速度。
    //
    // 但必须同时要求"确实存在速度需求"：否则 setpoint=0、车轮已停稳时
    // out≈0，这里会把 mag 抬到 MOTOR_MIN_PWM，让车在"目标速度为 0"的
    // 情况下持续爬行，并把 PID 推向反向而形成爬行/反向振荡。
    // 这正是验收清单 2.11 要消除的"目标置零 ≠ 安全停车"缺陷：
    // 没有速度需求时输出必须为 0，方向意图也交给上面的换向分支处理。
    {
        float spd_abs = (w->speed  < 0.0f) ? -w->speed  : w->speed;
        float sp_abs  = (setpoint  < 0.0f) ? -setpoint  : setpoint;
        if (sp_abs  >= MOTOR_SPEED_EPS &&
            spd_abs <  MOTOR_SPEED_EPS &&
            mag     <  (int32_t)MOTOR_MIN_PWM) {
            mag = MOTOR_MIN_PWM;
        }
    }
    if (mag < 5) {
        mag = 0;
    }

    // 先写方向再给 PWM，避免方向脚与占空比瞬间不一致
    Motor_SetDirection(w->motor, w->dir_state);
    Motor_SetPWM(w->motor, mag);
}
