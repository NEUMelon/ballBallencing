/* 作者 biffb，创建于 2024 年 8 月 16 日。 */

#ifndef INC_MPU6050_H_
#define INC_MPU6050_H_

#include "stm32f1xx_hal.h"

#define MPU6050_ADDRESS         (0x68 << 1)  // 左移一位后的传感器总线地址
#define MPU6050_WHO_AM_I        0x75
#define MPU6050_PWR_MGMT_1      0x6B
#define MPU6050_ACCEL_XOUT_H    0x3B
#define MPU6050_GYRO_XOUT_H     0x43
#define MPU6050_ACCEL_CONFIG    0x1C
#define MPU6050_GYRO_CONFIG     0x1B
#define MPU6050_CONFIG			0x1A

typedef struct {
    I2C_HandleTypeDef *hi2c;
} MPU6050_HandleTypeDef;

/* 其他模式使用。这里的加速度/角速度是板上 IMU 量；本版视觉闭环未调用这些接口。 */
HAL_StatusTypeDef MPU6050_Init(MPU6050_HandleTypeDef *mpu);
HAL_StatusTypeDef MPU6050_ReadAccel(MPU6050_HandleTypeDef *mpu, int16_t* accelData);
HAL_StatusTypeDef MPU6050_ReadGyro(int16_t* gyroData);
HAL_StatusTypeDef MPU6050_WriteRegister(MPU6050_HandleTypeDef *mpu, uint8_t reg, uint8_t data);
HAL_StatusTypeDef MPU6050_ReadRegister(MPU6050_HandleTypeDef *mpu, uint8_t reg, uint8_t* data);
void MPU6050_Calibrate(void);
void ComputeAccelAngles(int16_t ax, int16_t ay, int16_t az, float* pitch, float* roll);
void MPU6050_CalculatePitchRoll(float* pitch, float* roll);
void MPU6050_resetPitchRollOffset();

#endif
