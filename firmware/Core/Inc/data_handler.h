#ifndef DATA_HANDLER_H
#define DATA_HANDLER_H

#include <stdint.h>
#include <stdbool.h>

/* 正式演示使用。PACKET_SIZE 只计载荷；线上整帧为 2 字节帧头 + 97 字节载荷 + 1 字节 XOR。 */
#define PACKET_SIZE 97
#define START_BYTE_1 0xAA
#define START_BYTE_2 0x55

/* 模式数值由上位机协议规定，自动模式必须保留为 3。 */
typedef enum { MODE_IDLE = 0, MODE_MANUAL = 1, MODE_AUTOMATIC = 3 } OperationMode;
typedef enum { MODE_PID = 0 } ControlMode;
typedef enum { MODE_POINT = 0 } TrajectoryMode;

/* 解包后供主循环读取的字段。线上偏移在 decode_payload 中固定，和此结构的长度无关。 */
typedef struct {
    float tolerance, desiredX, desiredY;           /* 容差、等效参考位置，单位 cm */
    float current_velocity_X, current_velocity_Y; /* 两轴速度反馈，单位 cm/s */
    OperationMode operationMode;
    ControlMode controlMode;
    TrajectoryMode trajectoryMode;
    float manualAngleX, manualAngleY;             /* 手动舵机指令，单位 ° */
    float currentX, currentY;                     /* 两轴位置反馈，单位 cm */
    float PID_KP, PID_KI, PID_KD;                 /* 横轴比例、两轴共用积分、横轴微分 */
    float PV_KP, PV_KV, ALPHA;                    /* 纵轴比例、纵轴微分、平滑系数 */
    float dt;                                     /* 图像帧间隔，单位 s */
    bool ball_detected;
} ControlFrame;

void Protocol_DiscardPartialFrame(void);
void Protocol_ReceiveByte(uint8_t byte);
void Protocol_ReadLatest(ControlFrame *frame);
void Protocol_ResetCommand(void);
#endif
