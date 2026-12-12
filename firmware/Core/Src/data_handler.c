/*
 * data_handler.c
 *
 *  Created on: Mar 30, 2025
 *      Author: study
 */

#include "data_handler.h"
#include <string.h>
#include "main.h"

static void parseDataPacket(DataHandler *handler, uint8_t *data);
static void handleError(DataHandler *handler, ErrorCode error);

void DataHandler_Init(DataHandler *handler) {
    if (handler == NULL)
        return;
    memset(handler, 0, sizeof(DataHandler));
    handler->operationMode = MODE_IDLE;
    handler->calibrationMode = MODE_IDLE;
    handler->controlMode = MODE_PID;
    handler->lastError = ERROR_NONE;
}

void DataHandler_ProcessUARTData(DataHandler *handler, uint8_t *data, uint16_t size) {
    if (handler == NULL || data == NULL || size != PACKET_SIZE) {
        handleError(handler, ERROR_PACKET_SIZE);
        return;
    }
    parseDataPacket(handler, data);
    handler->newDataAvailable = true;
}

static void parseDataPacket(DataHandler *handler, uint8_t *data) {
    uint8_t *ptr = data;

    // control Parameters
    memcpy(&handler->tolerance, ptr, sizeof(float));
    ptr += sizeof(float);
    memcpy(&handler->desiredX, ptr, sizeof(float));
    ptr += sizeof(float);
    memcpy(&handler->desiredY, ptr, sizeof(float));
    ptr += sizeof(float);

    //velocity
    memcpy(&handler->current_velocity_X, ptr, sizeof(float));
    ptr += sizeof(float);
    memcpy(&handler->current_velocity_Y, ptr, sizeof(float));
    ptr += sizeof(float);
    memcpy(&handler->desired_velocity_X, ptr, sizeof(float));
    ptr += sizeof(float);
    memcpy(&handler->desired_velocity_Y, ptr, sizeof(float));
    ptr += sizeof(float);
    // calibration Data
    memcpy(&handler->calibAngleX, ptr, sizeof(float));
    ptr += sizeof(float);
    memcpy(&handler->calibAngleY, ptr, sizeof(float));
    ptr += sizeof(float);

    // operation Modes
    uint8_t opMode = *ptr++;
    uint8_t calMode = *ptr++;
    uint8_t ctrlMode = *ptr++;
    uint8_t trajMode = *ptr++;

    // Store mode fields
    handler->operationMode = opMode;
    handler->calibrationMode = calMode;
    handler->controlMode = ctrlMode;
    handler->trajectoryMode = trajMode;

    // 载荷偏移 40、44 是手动模式的两轴舵角。自动模式使用前面的参考位置字段。
    memcpy(&handler->manualAngleX, ptr, sizeof(float));
    ptr += sizeof(float);
    memcpy(&handler->manualAngleY, ptr, sizeof(float));
    ptr += sizeof(float);

    // system State
    memcpy(&handler->currentX, ptr, sizeof(float));
    ptr += sizeof(float);
    memcpy(&handler->currentY, ptr, sizeof(float));
    ptr += sizeof(float);

    // pid parameters
    memcpy(&handler->PID_KP, ptr, sizeof(float));
    ptr += sizeof(float);
    memcpy(&handler->PID_KI, ptr, sizeof(float));
    ptr += sizeof(float);
    memcpy(&handler->PID_KD, ptr, sizeof(float));
    ptr += sizeof(float);

    // pv parameters
    memcpy(&handler->PV_KP, ptr, sizeof(float));
    ptr += sizeof(float);
    memcpy(&handler->PV_KV, ptr, sizeof(float));
    ptr += sizeof(float);
    memcpy(&handler->ALPHA, ptr, sizeof(float));
    ptr += sizeof(float);

    memcpy(&handler->trajectroy_scale, ptr, sizeof(float));
    ptr += sizeof(float);
    memcpy(&handler->trajectroy_speed, ptr, sizeof(float));
    ptr += sizeof(float);
    memcpy(&handler->trajectroy_base_speed, ptr, sizeof(float));
    ptr += sizeof(float);
    memcpy(&handler->dt, ptr, sizeof(float));
    ptr += sizeof(float);
    handler->ball_detected = *ptr;
}

void DataHandler_Reset(DataHandler *handler) {
    if (handler == NULL)
        return;

    handler->tolerance = 0.0f;
    handler->desiredX = 0.0f;
    handler->desiredY = 0.0f;

    handler->current_velocity_X = 0.0f;
    handler->current_velocity_Y = 0.0f;

    handler->desired_velocity_X = 0.0f;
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

static void handleError(DataHandler *handler, ErrorCode error) {
    if (handler == NULL)
        return;
    handler->lastError = error;
}

float DataHandler_GetPID_KP(const DataHandler *handler) {
    return handler != NULL ? handler->PID_KP : 0.0f;
}

float DataHandler_GetPID_KI(const DataHandler *handler) {
    return handler != NULL ? handler->PID_KI : 0.0f;
}

float DataHandler_GetPID_KD(const DataHandler *handler) {
    return handler != NULL ? handler->PID_KD : 0.0f;
}

CalibrationMode DataHandler_GetCalibrationMode(const DataHandler *handler) {
    return handler != NULL ? handler->calibrationMode : MODE_IDLE;
}

float DataHandler_GetCalibAngleX(const DataHandler *handler) {
    return handler != NULL ? handler->calibAngleX : 0.0f;
}

float DataHandler_GetCalibAngleY(const DataHandler *handler) {
    return handler != NULL ? handler->calibAngleY : 0.0f;
}

OperationMode DataHandler_GetOperationMode(const DataHandler *handler) {
    return handler != NULL ? handler->operationMode : MODE_IDLE;
}

float DataHandler_GetManualAngleX(const DataHandler *handler) {
    return handler != NULL ? handler->manualAngleX : 0.0f;
}

float DataHandler_GetManualAngleY(const DataHandler *handler) {
    return handler != NULL ? handler->manualAngleY : 0.0f;
}
