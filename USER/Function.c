#include "function.h"
#include "delay.h"
#include "usart.h"

Motor_HandleTypeDef motor_left, motor_right;
PID_HandleTypeDef pid_left, pid_right;

void Init(void) {
    delay_init(168);
    uart_init(115200);

    // 1. 调用 timer_config 里的初始化函数
    Timer_PWM_Init();
    Timer_Encoder_Init(ENC_LEFT_TIM, ENC_LEFT_PORT, ENC_LEFT_PIN_CH1, ENC_LEFT_PIN_CH2, ENC_LEFT_AF);
		Timer_Encoder_Init(ENC_RIGHT_TIM, ENC_RIGHT_PORT, ENC_RIGHT_PIN_CH1, ENC_RIGHT_PIN_CH2, ENC_RIGHT_AF);
    Timer_System_Init();

    // 2. 填充电机句柄（参数来自 timer_config.h 的宏）
    motor_left.pwm_tim = PWM_TIM;
    motor_left.pwm_channel = TIM_Channel_1;
    motor_left.pwm_period = PWM_TIM_ARR;
    motor_left.dir1_port = LEFT_DIR1_PORT;
    motor_left.dir1_pin = LEFT_DIR1_PIN;
    motor_left.dir2_port = LEFT_DIR2_PORT;
    motor_left.dir2_pin = LEFT_DIR2_PIN;
    motor_left.encoder_tim = ENC_LEFT_TIM;
    Motor_Init(&motor_left);

    motor_right.pwm_tim = PWM_RIGHT_TIM;   // 右轮独立 PWM 定时器 TIM4
    motor_right.pwm_channel = TIM_Channel_1;
    motor_right.pwm_period = PWM_TIM_ARR;
    motor_right.dir1_port = RIGHT_DIR1_PORT;
    motor_right.dir1_pin = RIGHT_DIR1_PIN;
    motor_right.dir2_port = RIGHT_DIR2_PORT;
    motor_right.dir2_pin = RIGHT_DIR2_PIN;
    motor_right.encoder_tim = ENC_RIGHT_TIM;
    Motor_Init(&motor_right);

    // 3. PID 参数（也来自宏）
    PID_Init(&pid_left);
    pid_left.Kp = PID_LEFT_KP;
    pid_left.Ki = PID_LEFT_KI;
    pid_left.Kd = PID_LEFT_KD;
    pid_left.setpoint = PID_LEFT_SETPOINT;
    pid_left.output_max = PWM_TIM_ARR;
    pid_left.output_min = -PWM_TIM_ARR;
    pid_left.dt = 0.01f;

    PID_Init(&pid_right);
    pid_right.Kp = PID_RIGHT_KP;
    pid_right.Ki = PID_RIGHT_KI;
    pid_right.Kd = PID_RIGHT_KD;
    pid_right.setpoint = PID_RIGHT_SETPOINT;
    pid_right.output_max = PWM_TIM_ARR;
    pid_right.output_min = -PWM_TIM_ARR;
    pid_right.dt = 0.01f;

    printf("System Init Done.\r\n");
}

/**
  * @brief  10ms 周期执行的 PID 闭环控制（在 TIM6 中断中调用）
  *         位置控制：编码器计数达到 setpoint 后停止。
  */
void Motor_Control_Update(void) {
#if !OPEN_LOOP_TEST   // 开环测试模式下禁用 PID 闭环
    float pwm_l, pwm_r;

    // 1. 更新编码器计数值
    Motor_UpdateEncoder(&motor_left);
    Motor_UpdateEncoder(&motor_right);

    // 2. PID 计算（输入为编码器计数值，目标为 PID 设定的 setpoint）
    pwm_l = PID_Update(&pid_left, (float)motor_left.encoder_count);
    pwm_r = PID_Update(&pid_right, (float)motor_right.encoder_count);

    // 3. 输出 PWM 控制电机
    //    位置控制：误差很小（接近目标）时输出 0 让电机停住；
    //    误差较大（需要启动）时用死区补偿保证能克服静摩擦。
    const int32_t MIN_PWM   = 150;   // 最小启动 PWM（克服静摩擦）
    const int32_t STOP_PWM  = 30;    // 停止阈值：PID 输出小于此值则停（避免过冲震荡）

    // 左轮
    if (pwm_l > STOP_PWM) {
        Motor_SetDirection(&motor_left, 1);
        int32_t out = (int32_t)pwm_l;
        if (out < MIN_PWM) out = MIN_PWM;   // 启动死区补偿
        Motor_SetPWM(&motor_left, out);
    } else if (pwm_l < -STOP_PWM) {
        Motor_SetDirection(&motor_left, -1);
        int32_t out = (int32_t)(-pwm_l);
        if (out < MIN_PWM) out = MIN_PWM;   // 启动死区补偿
        Motor_SetPWM(&motor_left, out);
    } else {
        // 接近目标：停机，避免过冲震荡
        Motor_SetDirection(&motor_left, 0);
        Motor_SetPWM(&motor_left, 0);
    }

    // 右轮（与左轮逻辑一致：正 PWM 用正转方向）
    if (pwm_r > STOP_PWM) {
        Motor_SetDirection(&motor_right, 1);
        int32_t out = (int32_t)pwm_r;
        if (out < MIN_PWM) out = MIN_PWM;   // 启动死区补偿
        Motor_SetPWM(&motor_right, out);
    } else if (pwm_r < -STOP_PWM) {
        Motor_SetDirection(&motor_right, -1);
        int32_t out = (int32_t)(-pwm_r);
        if (out < MIN_PWM) out = MIN_PWM;   // 启动死区补偿
        Motor_SetPWM(&motor_right, out);
    } else {
        // 接近目标：停机，避免过冲震荡
        Motor_SetDirection(&motor_right, 0);
        Motor_SetPWM(&motor_right, 0);
    }
#endif
}

void Funcation(void) {
#if OPEN_LOOP_TEST
    // ===== 开环测试模式 =====
    // 电机以固定 PWM 和方向转动，用于验证接线、编码器方向。
    // 观察串口打印的编码器数值：若电机正转时数值增大，则方向正确。
    Motor_SetDirection(&motor_left, OPEN_LOOP_DIR);
    Motor_SetDirection(&motor_right, OPEN_LOOP_DIR);
    Motor_SetPWM(&motor_left, OPEN_LOOP_PWM);
    Motor_SetPWM(&motor_right, OPEN_LOOP_PWM);

    while (1) {
        Motor_UpdateEncoder(&motor_left);
        Motor_UpdateEncoder(&motor_right);
        printf("L:%ld  R:%ld\r\n", (long)motor_left.encoder_count, (long)motor_right.encoder_count);
        delay_ms(500);
    }
#else
    // ===== PID 闭环模式 =====
    while (1) {
        printf("L:%ld  R:%ld\r\n", (long)motor_left.encoder_count, (long)motor_right.encoder_count);
        delay_ms(500);
    }
#endif
}
