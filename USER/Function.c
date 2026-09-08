#include "function.h"
#include "delay.h"
#include "usart.h"
#include "bno085.h"

Motor_HandleTypeDef motor_left, motor_right;
PID_HandleTypeDef pid_left, pid_right;
static BNO085_Data_t imu;

uint32_t time_ms = 0; // 系统运行时间（10毫秒）

void Init(void)
{
    delay_init(168);
    uart_init(115200);

    // 1. 调用 timer_config 里的初始化函数
    Timer_PWM_Init();
    Timer_Encoder_Init(ENC_LEFT_TIM, ENC_LEFT_PORT, ENC_LEFT_PIN_CH1, ENC_LEFT_PIN_CH2, ENC_LEFT_AF);
    Timer_Encoder_Init(ENC_RIGHT_TIM, ENC_RIGHT_PORT, ENC_RIGHT_PIN_CH1, ENC_RIGHT_PIN_CH2, ENC_RIGHT_AF);
    Timer_System_Init();

    Ultrasonic_Init(); // 初始化超声波模块（串口 + 中断）
    BNO085_Init();     // 初始化 BNO085 姿态传感器（串口 + 中断）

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

    motor_right.pwm_tim = PWM_RIGHT_TIM; // 右轮独立 PWM 定时器 TIM4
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
 * @brief  单轮速度闭环驱动（带滞回换向，避免正反转频繁切换导致抽搐）
 * @param  motor  电机句柄
 * @param  pid    PID 句柄
 * @param  speed  当前实际速度 (counts/s)
 * @param  dir_state 指向当前方向状态 (-1/0/1)，跨周期保持以实现滞回
 */
static void DriveMotor(Motor_HandleTypeDef *motor, PID_HandleTypeDef *pid,
                       float speed, int8_t *dir_state)
{
    const int32_t MIN_PWM = 300;   // 最小启动 PWM（仅静止时用于克服静摩擦）
    const int32_t DIR_HYST = 120;  // 换向滞回：PID 输出须反向超过此值才切换方向
    const float SPEED_EPS = 20.0f; // 判定"静止"的速度阈值 (counts/s)

    float pwm = PID_Update(pid, speed);
    int32_t out = (int32_t)pwm;

    // 滞回换向：仅当输出反向且超过滞回阈值时才切换方向
    if (out > DIR_HYST)
    {
        *dir_state = 1;
    }
    else if (out < -DIR_HYST)
    {
        *dir_state = -1;
    }
    // 否则保持 *dir_state 不变（滞回，避免在 0 附近抖动）

    if (*dir_state == 0)
    {
        // 无方向：停止
        Motor_SetDirection(motor, 0);
        Motor_SetPWM(motor, 0);
        return;
    }

    int32_t mag = (out < 0) ? -out : out;
    if (mag > (int32_t)motor->pwm_period)
        mag = (int32_t)motor->pwm_period;

    // 仅当电机静止（还没转起来）时才用 MIN_PWM 强制启动；
    // 一旦转起来，PWM 直接跟随 PID 输出，可平滑降到低值以匹配目标速度，
    // 避免 MIN_PWM 钳制导致速度降不下来而只能靠换向（抽搐）。
    float spd_abs = (speed < 0) ? -speed : speed;
    if (spd_abs < SPEED_EPS && mag < MIN_PWM)
    {
        mag = MIN_PWM; // 静止启动：克服静摩擦
    }
    // 若 PID 输出本身为 0（目标已到），则直接停止
    if (mag < 5)
        mag = 0;

    Motor_SetDirection(motor, *dir_state);
    Motor_SetPWM(motor, mag);
}

/**
 * @brief  10ms 周期执行的速度闭环控制（在 TIM6 中断中调用）
 *         速度控制：PID 输入为实际转速(counts/s)，目标为设定的目标速度。
 */
void Motor_Control_Update(void)
{
#if !OPEN_LOOP_TEST                     // 开环测试模式下禁用 PID 闭环
    static int8_t dir_l = 0, dir_r = 0; // 左右轮当前方向状态（滞回）

    const float DT = 0.01f; // 控制周期 10ms

    // 1. 更新编码器并计算实际速度（counts/s）
    Motor_UpdateEncoder(&motor_left);
    Motor_UpdateEncoder(&motor_right);
    float speed_l = (motor_left.encoder_count - motor_left.last_encoder_count) / DT;
    float speed_r = (motor_right.encoder_count - motor_right.last_encoder_count) / DT;
    motor_left.last_encoder_count = motor_left.encoder_count;
    motor_right.last_encoder_count = motor_right.encoder_count;

    // 2. 单轮驱动（含 PID 计算 + 滞回换向 + PWM 输出）
    DriveMotor(&motor_left, &pid_left, speed_l, &dir_l);
    DriveMotor(&motor_right, &pid_right, speed_r, &dir_r);
#endif
}

void Funcation(void)
{
#if OPEN_LOOP_TEST
    // ===== 开环测试模式 =====
    // 电机以固定 PWM 和方向转动，用于验证接线、编码器方向。
    // 观察串口打印的编码器数值：若电机正转时数值增大，则方向正确。
    Motor_SetDirection(&motor_left, OPEN_LOOP_DIR);
    Motor_SetDirection(&motor_right, OPEN_LOOP_DIR);
    Motor_SetPWM(&motor_left, OPEN_LOOP_PWM);
    Motor_SetPWM(&motor_right, OPEN_LOOP_PWM);

    while (1)
    {
        Motor_UpdateEncoder(&motor_left);
        Motor_UpdateEncoder(&motor_right);
        printf("L:%ld  R:%ld\r\n", (long)motor_left.encoder_count, (long)motor_right.encoder_count);
        delay_ms(500);
    }
#else
    // ===== PID 闭环模式 =====
    while (1)
    {
        uint16_t dist_left;
        uint16_t dist_center;
        uint16_t dist_right;
        if (time_ms > 5)
        {
            dist_left = Ultrasonic_GetDistance(0);
            dist_center = Ultrasonic_GetDistance(1);
            dist_right = Ultrasonic_GetDistance(2);
            if (BNO085_GetData(&imu))
            {
                printf("Yaw: %.2f, Pitch: %.2f, Roll: %.2f\r\n", imu.yaw, imu.pitch, imu.roll);
            }
            time_ms = 0;
        }

        printf("L:%ld  R:%ld\r\n", (long)motor_left.encoder_count, (long)motor_right.encoder_count);
        printf("Left: %d  Center: %d  Right: %d\r\n", dist_left, dist_center, dist_right);
        delay_ms(500);
    }
#endif
}
