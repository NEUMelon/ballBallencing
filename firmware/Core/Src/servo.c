#include "stm32f1xx.h"
#include "servo.h"

/* 输入为整机控制器给出的舵角（度）。先限幅，再叠加各舵机的机械零位。 */
static uint32_t pulse_width_us(float angle_deg, float offset_deg) {
    if (angle_deg < SERVO_MIN_ANGLE) angle_deg = SERVO_MIN_ANGLE;
    if (angle_deg > SERVO_MAX_ANGLE) angle_deg = SERVO_MAX_ANGLE;
    angle_deg += offset_deg + 90;
    return (uint32_t)(500 + (angle_deg / 180.0) * 2000);
}

void Servo_X_SetAngle(float angle_deg) {
    TIM2->CCR1 = pulse_width_us(angle_deg, 5.4f);    /* PA0 */
}

void Servo_Y_SetAngle(float angle_deg) {
    TIM2->CCR2 = pulse_width_us(angle_deg, -5.4f);   /* PA1 */
}

void Servo_Init(void) {
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    (void)RCC->APB1ENR;
    /* APB1 分频为 2，TIM2 取两倍的 32 MHz 总线时钟。 */
    TIM2->PSC = 63;            /* 64 MHz / 64，每 1 µs 计数一次。 */
    TIM2->ARR = 19999;         /* 0 到 19999 对应 20 ms，两轴共用。 */
    TIM2->CR1 = TIM_CR1_ARPE;
    /* 两路都设成高有效 PWM 模式 1，比较值在下一周期边界装载。 */
    TIM2->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE
                | TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2PE;
    Servo_X_SetAngle(0);
    Servo_Y_SetAngle(0);
    TIM2->EGR = TIM_EGR_UG;    /* 先装载预分频和两个比较值，再打开引脚输出。 */
    TIM2->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM2->CR1 |= TIM_CR1_CEN;
}
