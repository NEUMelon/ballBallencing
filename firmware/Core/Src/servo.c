#include "servo.h"
#include "main.h"
#include "MPU6050.h"
#define FLASH_CALIBRATION_ADDRESS  0x0800F800



TIM_HandleTypeDef htim2;
char debug_buf[64];
/* 固件自身的机械零位修正（°）。Servo_Init 会覆盖这里的起始值。
 * 上位机另行测得的台面水平角已经编码进控制帧；讲解时应把这两个量分开。 */
static float X_REF=-12.0f;
static float Y_REF=-21.4f;
static float current_x=0;
static float current_y=0;
static float pitch=0;
static float roll=0;
/* 正式演示使用。main 在挂接首字节接收后调用，配置 TIM2 两路高有效 PWM 并启动。
 * TIM2 时钟 64 MHz，PSC=63 得到 1 MHz（1 µs/计数）；ARR=19999 对应 20000 µs，即 50 Hz。
 * 先配置 1500 µs 脉宽，再设 X_REF=+5.4°、Y_REF=−5.4°，调用两个 SetAngle(0) 写入初始比较值。 */
void Servo_Init(void) {
    TIM_OC_InitTypeDef sConfigOC = {0};
    __HAL_RCC_TIM2_CLK_ENABLE();
    htim2.Instance = TIM2;
    htim2.Init.Prescaler = 63;
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = 19999;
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
    X_REF=5.4f;
    Y_REF=-5.4f;
    //Flash_Read_Calibration();
    Servo_X_SetAngle(0);
    Servo_Y_SetAngle(0);

}



/* 正式演示使用。Servo_Init、IDLE、MANUAL 或 Control_Loop 将 X 舵机指令角（°）传到这里。
 * 先限在 ±35°，再加 X_REF、90° 和 pitch。实机主线未启用 IMU 更新，pitch 为 0。
 * 换算后的脉宽 = 500 µs + 2000 µs × 换算角/180°，转为整数写 CCR1，由 TIM2_CH1 在 PA0 持续输出。 */
void Servo_X_SetAngle(float angle) {
	if (angle < SERVO_MIN_ANGLE) angle =SERVO_MIN_ANGLE ;
	if (angle > SERVO_MAX_ANGLE ) angle = SERVO_MAX_ANGLE ;
	//MPU6050_CalculatePitchRoll(&pitch, &roll);
    angle+=X_REF+90+pitch;
    uint32_t pulse = 500 + (angle / 180.0) * 2000;
    /* HAL 配置 PWM 通道时启用 CCR 预装载。硬件在更新事件装入比较值，CPU 无需逐个翻转脉冲。 */
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pulse);

}

/* 正式演示使用。与 X 同一时机，读 Y 指令角（°），先限幅再加 Y_REF、90° 和 roll（正式路径为 0）。
 * 每个计数为 1 µs，算出的整数脉宽写 CCR2，由 TIM2_CH2 从 PA1 输出。两轴共用周期，各有比较值。 */
void Servo_Y_SetAngle(float angle) {
	if (angle < SERVO_MIN_ANGLE) angle =SERVO_MIN_ANGLE ;
	if (angle > SERVO_MAX_ANGLE ) angle = SERVO_MAX_ANGLE ;
	//MPU6050_CalculatePitchRoll(&pitch, &roll);
    angle+=Y_REF+90+roll;
    uint32_t pulse = 500 + (angle / 180.0) * 2000;
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pulse);
}

/* 其他模式使用。板端 MODE_CALIBRATION/IDLE_CALIB 调用，将试调角（°）限在 ±90°，加旧 X_REF 暂存 current_x，再换算为 µs 写 CCR1。 */
void Servo_X_Calib(float angle) {
    if (angle < SERVO_MIN_CALIB_ANGLE) angle =SERVO_MIN_CALIB_ANGLE ;
    if (angle > SERVO_MAX_CALIB_ANGLE ) angle = SERVO_MAX_CALIB_ANGLE ;
    current_x=angle+X_REF;
    angle=current_x+90;
    uint32_t pulse = 500 + (angle / 180.0) * 2000;
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pulse);
}

/* 其他模式使用。板端校准分支读取试调角（°）和旧 Y_REF，暂存 current_y，再按同一脉宽公式更新 CCR2。 */
void Servo_Y_Calib(float angle) {
	if (angle < SERVO_MIN_CALIB_ANGLE) angle =SERVO_MIN_CALIB_ANGLE ;
	if (angle > SERVO_MAX_CALIB_ANGLE ) angle = SERVO_MAX_CALIB_ANGLE ;
    current_y=angle+Y_REF;
    angle=current_y+90;
    uint32_t pulse = 500 + (angle / 180.0) * 2000;
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pulse);
}


/* 其他模式使用。板端 MODE_SAVE 把上次试调的 current_x 作为 X_REF（°）留在 RAM；Flash 写入调用已注释。 */
void Servo_X_Save_Calib(void){
    X_REF=current_x;
    //Flash_Write_Calibration();
}

/* 其他模式使用。板端 MODE_SAVE 把 current_y 作为 Y_REF（°）留在 RAM，后续 Y 角度命令使用这个零位。 */
void Servo_Y_Save_Calib(void){
    Y_REF=current_y;
    //Flash_Write_Calibration();

}

/* 其他模式使用。板端 MODE_RESET 清零两轴 RAM 零位和试调值；此函数本身未写 CCR。 */
void Servo_Reset_Calib(void){
    X_REF=0;
    Y_REF=0;
    current_x=0;
    current_y=0;
    //Flash_Write_Calibration();
}
/* 用途待核实。擦除指定页再写两轴零位，校准分支当前未启用其调用。 */
void Flash_Write_Calibration() {
    HAL_FLASH_Unlock();
    FLASH_EraseInitTypeDef EraseInitStruct;
    uint32_t PageError;
    EraseInitStruct.TypeErase = FLASH_TYPEERASE_PAGES;
    EraseInitStruct.PageAddress = FLASH_CALIBRATION_ADDRESS;
    EraseInitStruct.NbPages = 1;
    HAL_FLASHEx_Erase(&EraseInitStruct, &PageError);
    HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, FLASH_CALIBRATION_ADDRESS, *(uint32_t*)&X_REF);
    HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, FLASH_CALIBRATION_ADDRESS + 4, *(uint32_t*)&Y_REF);
    HAL_FLASH_Lock();
}
/* 用途待核实。按地址读回 X_REF/Y_REF，遇擦除值则清零；Servo_Init 当前采用代码内的零位常量。 */
void Flash_Read_Calibration() {
    uint32_t storedX = *(uint32_t*)FLASH_CALIBRATION_ADDRESS;
    uint32_t storedY = *(uint32_t*)(FLASH_CALIBRATION_ADDRESS + 4);
    if (storedX == 0xFFFFFFFF || storedY == 0xFFFFFFFF) {
        X_REF = 0.0f;
        Y_REF = 0.0f;
    } else {
        X_REF = *(float*)&storedX;
        Y_REF = *(float*)&storedY;
    }
}

