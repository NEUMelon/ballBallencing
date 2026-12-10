/*
 * data_handler.c
 *
 *  Created on: Mar 30, 2025
 *      Author: study
 */

#include "data_handler.h"
#include <string.h>
#include "main.h"


static void parseDataPacket(DataHandler* handler, uint8_t* data);
static void handleError(DataHandler* handler, ErrorCode error);

/* 正式演示使用。main 在启动等待后传入共享对象，清整块存储并给出待机、PID 等起始值；下一步 DataHandler_Reset 设置运行默认值。 */
void DataHandler_Init(DataHandler* handler) {
    if (handler == NULL) return;
    memset(handler, 0, sizeof(DataHandler));
    handler->operationMode = MODE_IDLE;
    handler->calibrationMode = MODE_IDLE;
    handler->controlMode = MODE_PID;
    handler->lastError = ERROR_NONE;
}

/* 正式演示使用。串口回调在 XOR 正确后传来载荷首地址和长度，本函数仍处在中断内。
 * 长度正确即调用 parseDataPacket，写完置 newDataAvailable。正式 while(1) 直接轮询共享对象。 */
void DataHandler_ProcessUARTData(DataHandler* handler, uint8_t* data, uint16_t size) {
    if (handler == NULL || data == NULL || size != PACKET_SIZE) {
        handleError(handler, ERROR_PACKET_SIZE);
        return;
    }
    parseDataPacket(handler, data);
    handler->newDataAvailable = true;
}

/* 正式演示使用。由上一函数同步调用，ptr 从载荷偏移 0 起按上位机 target_packet 的顺序前进。
 * 浮点字段占 4 字节，小端；模式和球检出标志各占 1 字节。字段有未对齐的可能，逐项 memcpy
 * 也避开了 C 结构体填充和枚举宽度。解析完成后返回，主循环便可读取这些字段。 */
static void parseDataPacket(DataHandler* handler, uint8_t* data) {
    uint8_t* ptr = data;

    /* 偏移 0、4、8：容差与 X/Y 等效参考位置（cm），其中参考位置已含上位机水平偏置。 */
    memcpy(&handler->tolerance, ptr, sizeof(float)); ptr += sizeof(float);
    memcpy(&handler->desiredX, ptr, sizeof(float)); ptr += sizeof(float);
    memcpy(&handler->desiredY, ptr, sizeof(float)); ptr += sizeof(float);

    /* 12..27：实测反馈与期望速度（cm/s，舵机轴坐标）。正式 D 项消费前两项，速度在上位机估计、整形。 */
    memcpy(&handler->current_velocity_X, ptr, sizeof(float)); ptr += sizeof(float);
    memcpy(&handler->current_velocity_Y, ptr, sizeof(float)); ptr += sizeof(float);
    memcpy(&handler->desired_velocity_X, ptr, sizeof(float)); ptr += sizeof(float);
    memcpy(&handler->desired_velocity_Y, ptr, sizeof(float)); ptr += sizeof(float);
    /* 28..35：板端校准模式的两轴角度（°）。 */
    memcpy(&handler->calibAngleX, ptr, sizeof(float)); ptr += sizeof(float);
    memcpy(&handler->calibAngleY, ptr, sizeof(float)); ptr += sizeof(float);

    /* 36..39：运行、校准、控制、轨迹四个单字节选择器。 */
    uint8_t opMode = *ptr++;
    uint8_t calMode = *ptr++;
    uint8_t ctrlMode = *ptr++;
    uint8_t trajMode = *ptr++;

    /* 按收到的数值直接赋值；此处没有逐个检查枚举范围。 */
    handler->operationMode = opMode;
    handler->calibrationMode =calMode;
    handler->controlMode =ctrlMode;
    handler->trajectoryMode =trajMode;


    /* 40..47：MANUAL 两轴舵机指令（°）。 */
    memcpy(&handler->manualAngleX, ptr, sizeof(float)); ptr += sizeof(float);
    memcpy(&handler->manualAngleY, ptr, sizeof(float)); ptr += sizeof(float);

    /* 48..55：舵机轴坐标下的球位置（cm），供 Control_PID 与参考作差。 */
    memcpy(&handler->currentX, ptr, sizeof(float)); ptr += sizeof(float);
    memcpy(&handler->currentY, ptr, sizeof(float)); ptr += sizeof(float);

    /* 56..67：PID_KP、PID_KI、PID_KD；正式帧 KI 为 0。 */
    memcpy(&handler->PID_KP, ptr, sizeof(float)); ptr += sizeof(float);
    memcpy(&handler->PID_KI, ptr, sizeof(float)); ptr += sizeof(float);
    memcpy(&handler->PID_KD, ptr, sizeof(float)); ptr += sizeof(float);

    /* 68..79：PID 模式把 PV_KP、PV_KV 用作 Y 轴 Kp、Kd，ALPHA 为无量纲输出滤波系数。 */
    memcpy(&handler->PV_KP, ptr, sizeof(float)); ptr += sizeof(float);
    memcpy(&handler->PV_KV, ptr, sizeof(float)); ptr += sizeof(float);
    memcpy(&handler->ALPHA, ptr, sizeof(float)); ptr += sizeof(float);

    /* 80..91：板端轨迹参数。92..95：上位机提供的帧间隔（s）。96：球检出标志。 */
    memcpy(&handler->trajectroy_scale, ptr, sizeof(float)); ptr += sizeof(float);
    memcpy(&handler->trajectroy_speed, ptr, sizeof(float)); ptr += sizeof(float);
    memcpy(&handler->trajectroy_base_speed, ptr, sizeof(float));ptr += sizeof(float);
    memcpy(&handler->dt, ptr, sizeof(float));ptr += sizeof(float);
    handler->ball_detected = *ptr;
}

/* 正式演示使用。main 在 Init 之后调用，恢复列出的控制字段、错误和新帧标志；随后 Control_init 保存同一对象的地址。 */
void DataHandler_Reset(DataHandler* handler) {
    if (handler == NULL) return;

    handler->tolerance = 0.0f;
    handler->desiredX = 0.0f;
    handler->desiredY = 0.0f;

    handler->current_velocity_X= 0.0f;
    handler->current_velocity_Y = 0.0f;

    handler->desired_velocity_X= 0.0f;
    handler->desired_velocity_Y = 0.0f;

    handler->calibAngleX = 0.0f;
    handler->calibAngleY = 0.0f;


    handler->operationMode = MODE_IDLE;
    handler->calibrationMode = MODE_IDLE;
    handler->controlMode = MODE_PID;
    handler->trajectoryMode = MODE_POINT;


    handler->manualAngleX = 0.0f;
    handler->manualAngleY = 0.0f;


    handler->currentX = 0.0f;
    handler->currentY = 0.0f;

    handler->PID_KP = 0.0f;
    handler->PID_KI = 0.0f;
    handler->PID_KD = 0.0f;
    handler->PV_KP = 0.0f;
    handler->PV_KV = 0.0f;
    handler->ALPHA = 0.0f;
    handler->dt = 0.0f;
    // Status
    handler->lastError = ERROR_NONE;
    handler->newDataAvailable = false;
}
/* 用途待核实。供诊断时将共享字段格式化为文本，经 UART_sendString 输出；正式回报由 Control_Loop 或 MANUAL 分支构造。 */
void UART_sendDataHandler(DataHandler* data) {
    char buffer[512];

    int len = snprintf(buffer, sizeof(buffer),
        "tolerance=%.2f\n,desiredX=%.2f\n,desiredY=%.2f,\n"
        "current_velocity_X=%.2f\n,current_velocity_Y=%.2f,\n"
        "desired_velocity_X=%.2f\n,desired_velocity_Y=%.2f\n,"
        "calibAngleX=%.2f\n,calibAngleY=%.2f\n,"
        "operationMode=%d\n,calibrationMode=%d\n,controlMode=%d,\n"
        "manualAngleX=%.2f\n,manualAngleY=%.2f\n,"
        "currentX=%.2f\n,currentY=%.2f,\n"
        "PID_KP=%.2f\n,PID_KI=%.2f\n,PID_KD=%.2f,\n"
        "PV_KP=%.2f\n,PV_KV=%.2f\n,"
        "lastError=%d\n,newDataAvailable=%d\n\n",
        data->tolerance,
        data->desiredX,
        data->desiredY,
        data->current_velocity_X,
        data->current_velocity_Y,
        data->desired_velocity_X,
        data->desired_velocity_Y,
        data->calibAngleX,
        data->calibAngleY,
        (int)data->operationMode,
        (int)data->calibrationMode,
        (int)data->controlMode,
        data->manualAngleX,
        data->manualAngleY,
        data->currentX,
        data->currentY,
        data->PID_KP,
        data->PID_KI,
        data->PID_KD,
        data->PV_KP,
        data->PV_KV,
        (int)data->lastError,
        data->newDataAvailable ? 1 : 0
    );

    if (len > 0 && len < sizeof(buffer)) {
        UART_sendString(buffer);
    } else {
        UART_sendString("[ERROR] Data overflow\n");
    }
}

/* 正式演示使用（参数错误分支）。ProcessUARTData 在参数或长度错误时调用；有有效对象才写 lastError。XOR 错帧在上层已丢弃。 */
static void handleError(DataHandler* handler, ErrorCode error) {
    if (handler == NULL) return;
    handler->lastError = error;
}

/* 以下访问器按使用处归类。正式分发调用 GetOperationMode 和手动角度访问器；
 * GetCalibrationMode/GetCalibAngleX/Y 属于板端校准分支。其余大部分访问器为既有外部接口，
 * 如 GetPID_* 供 SendPIDValues 调试使用。自动控制通常直接读字段，详见 Control_update_parameters。 */
/* 用途待核实。以下三个 PID 增益访问器供 SendPIDValues 打印，未见正式跟踪调用该打印入口。 */
float DataHandler_GetPID_KP(const DataHandler* handler) {
    return handler != NULL ? handler->PID_KP : 0.0f;
}

float DataHandler_GetPID_KI(const DataHandler* handler) {
    return handler != NULL ? handler->PID_KI : 0.0f;
}

float DataHandler_GetPID_KD(const DataHandler* handler) {
    return handler != NULL ? handler->PID_KD : 0.0f;
}

/* 用途待核实。此处两项返回 PV 参数槽；正式控制直接读同名字段。 */
float DataHandler_GetPV_KP(const DataHandler* handler) {
    return handler != NULL ? handler->PV_KP : 0.0f;
}

float DataHandler_GetPV_KV(const DataHandler* handler) {
    return handler != NULL ? handler->PV_KV : 0.0f;
}

/* 其他模式使用。板端校准分支按返回的子模式选择试调、保存或复位。 */
CalibrationMode DataHandler_GetCalibrationMode(const DataHandler* handler) {
    return handler != NULL ? handler->calibrationMode : MODE_IDLE;
}

/* 用途待核实。以下控制模式、容差、参考位置和速度访问器对外保留；Control_Loop 直接读 handler。 */
ControlMode DataHandler_GetControlMode(const DataHandler* handler) {
    return handler != NULL ? handler->controlMode : MODE_PID;
}

float DataHandler_GetTolerance(const DataHandler* handler) {
    return handler != NULL ? handler->tolerance : 0.0f;
}

float DataHandler_GetDesiredX(const DataHandler* handler) {
    return handler != NULL ? handler->desiredX : 0.0f;
}

float DataHandler_GetDesiredY(const DataHandler* handler) {
    return handler != NULL ? handler->desiredY : 0.0f;
}
float DataHandler_GetCurrentVelocityX(const DataHandler* handler) {
    return handler != NULL ? handler->current_velocity_X : 0.0f;
}

float DataHandler_GetCurrentVelocityY(const DataHandler* handler) {
    return handler != NULL ? handler->current_velocity_Y : 0.0f;
}

/* 其他模式使用。板端校准分支通过这对 X/Y 访问器取得试调角（°）。 */
float DataHandler_GetCalibAngleX(const DataHandler* handler) {
    return handler != NULL ? handler->calibAngleX : 0.0f;
}

float DataHandler_GetCalibAngleY(const DataHandler* handler) {
    return handler != NULL ? handler->calibAngleY : 0.0f;
}

/* 正式演示使用。主循环每次分发前读取这个枚举，决定待机、手动回平或自动跟踪。 */
OperationMode DataHandler_GetOperationMode(const DataHandler* handler) {
    return handler != NULL ? handler->operationMode : MODE_IDLE;
}

/* 正式演示使用。MANUAL 分支从这对 X/Y 访问器取得指令角（°），直接交给 Servo_*_SetAngle。 */
float DataHandler_GetManualAngleX(const DataHandler* handler) {
    return handler != NULL ? handler->manualAngleX : 0.0f;
}

float DataHandler_GetManualAngleY(const DataHandler* handler) {
    return handler != NULL ? handler->manualAngleY : 0.0f;
}

/* 用途待核实。下列位置/错误读取接口保留；正式 PID 直接从 handler 获取位置。 */
float DataHandler_GetCurrentX(const DataHandler* handler) {
    return handler != NULL ? handler->currentX : 0.0f;
}

float DataHandler_GetCurrentY(const DataHandler* handler) {
    return handler != NULL ? handler->currentY : 0.0f;
}

ErrorCode DataHandler_GetLastError(const DataHandler* handler) {
    return handler != NULL ? handler->lastError : ERROR_NONE;
}

/* 用途待核实。备用 updateController 据此决定是否消费新帧；正式主循环绕过该入口。 */
bool DataHandler_IsNewDataAvailable(const DataHandler* handler) {
    return handler != NULL ? handler->newDataAvailable : false;
}

/* 用途待核实。备用 updateController 消费后清标志，和中断置位配对。 */
void DataHandler_ClearNewDataFlag(DataHandler* handler) {
    if (handler != NULL) {
        handler->newDataAvailable = false;
    }
}
/* 用途待核实。下列期望速度、滤波系数和轨迹模式读取接口保留；正式路径直接读字段。 */
float DataHandler_GetDesiredVelocityX(const DataHandler* handler){
	return handler != NULL ? handler->desired_velocity_X : false;
}
float DataHandler_GetDesiredVelocityY(const DataHandler* handler){
	return handler != NULL ? handler->desired_velocity_Y : false;
}
float DataHandler_GetALPHA(const DataHandler* handler){
	return handler != NULL ? handler->ALPHA: false;
}
TrajectoryMode DataHandler_GetTrajectoryMode(const DataHandler* handler){
	return handler != NULL ? handler->trajectoryMode : false;
}

