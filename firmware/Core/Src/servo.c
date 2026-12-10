#include "servo.h"
#include "main.h"
static TIM_HandleTypeDef htim2;
/* 固件用于补偿舵机自身零位的角度（°）。上位机标定的水平角已经编码进控制帧。 */
static const float X_REF = 5.4f;
static const float Y_REF = -5.4f;

/* 正式演示使用。main 在挂接首字节接收后调用，配置 TIM2 两路高有效 PWM 并启动。
 * TIM2 时钟 64 MHz，PSC=63 得到 1 MHz（1 µs/计数）；ARR=19999 对应 20000 µs，即 50 Hz。
 * 先配置 1500 µs 脉宽，再用两个 SetAngle(0) 按各轴零位写入初始比较值。 */
void Servo_Init(void) {
    TIM_OC_InitTypeDef sConfigOC = {0};
    __HAL_RCC_TIM2_CLK_ENABLE();
    htim2.Instance = TIM2;
    htim2.Init.Prescaler = 63;  /* 预分频系数为 PSC + 1，即 64。64 MHz ÷ 64 = 1 MHz，每 1 µs 计数一次。 */
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = 19999;  /* 从 0 数到 19999 共 20000 拍，因此两路 PWM 的周期都是 20000 µs = 20 ms。 */
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    HAL_TIM_PWM_Init(&htim2);
    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 1500;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1);
    HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);

    Servo_X_SetAngle(0);
    Servo_Y_SetAngle(0);

}

/* 正式演示使用。Servo_Init、IDLE、MANUAL 或 Control_Loop 将 X 舵机指令角（°）传到这里。
 * 先限在 ±35°，再加 X_REF 和 90°。
 * 换算后的脉宽 = 500 µs + 2000 µs × 换算角/180°，转为整数写 CCR1，由 TIM2_CH1 在 PA0 持续输出。 */
void Servo_X_SetAngle(float angle) {
    if (angle < SERVO_MIN_ANGLE) angle = SERVO_MIN_ANGLE;
    if (angle > SERVO_MAX_ANGLE) angle = SERVO_MAX_ANGLE;

    angle += X_REF + 90;
    uint32_t pulse = 500 + (angle / 180.0) * 2000;
    /* HAL 配置 PWM 通道时启用 CCR 预装载。硬件在更新事件装入比较值，CPU 无需逐个翻转脉冲。 */
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pulse);

}

/* 正式演示使用。与 X 同一时机，读 Y 指令角（°），先限幅再加 Y_REF 和 90°。
 * 每个计数为 1 µs，算出的整数脉宽写 CCR2，由 TIM2_CH2 从 PA1 输出。两轴共用周期，各有比较值。 */
void Servo_Y_SetAngle(float angle) {
    if (angle < SERVO_MIN_ANGLE) angle = SERVO_MIN_ANGLE;
    if (angle > SERVO_MAX_ANGLE) angle = SERVO_MAX_ANGLE;

    angle += Y_REF + 90;
    uint32_t pulse = 500 + (angle / 180.0) * 2000;
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pulse);
}
