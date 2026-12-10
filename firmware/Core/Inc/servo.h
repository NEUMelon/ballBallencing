/* 作者 study，创建于 2025 年 3 月 29 日。 */

#ifndef SERVO_H
#define SERVO_H

#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_tim.h"
/* 正式演示使用。SetAngle 入口的限幅单位为 °。脉宽单位为 µs（每计数 1 µs）。 */
#define SERVO_MIN_ANGLE   	-35.0f
#define SERVO_MAX_ANGLE 	35.0f

void Servo_Init(void);
void Servo_X_SetAngle(float angle);
void Servo_Y_SetAngle(float angle);

#endif
