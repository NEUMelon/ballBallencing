/* 作者 study，创建于 2025 年 3 月 30 日。 */

#include "data_handler.h"
#include <string.h>

/* main 启动时清共享对象；协议中的待机、PID、点目标枚举都以零表示。 */
void DataHandler_Init(DataHandler *handler) {
    memset(handler, 0, sizeof(*handler));
}

/* 控制帧采用小端单精度数。按字节复制既能处理未对齐地址，也保留原始浮点位模式。 */
static float read_float(const uint8_t *bytes) {
    float value;
    memcpy(&value, bytes, sizeof(value));
    return value;
}

/* 在接收中断中解包。偏移从载荷首字节算起，不能因精简了内存字段而挪动线上位置。
 * 20..35、37、80..91 属于其他模式，仍随整包参加校验。 */
static void parseDataPacket(DataHandler *handler, const uint8_t *data) {
    handler->tolerance = read_float(data);
    handler->desiredX = read_float(data + 4);
    handler->desiredY = read_float(data + 8);
    handler->current_velocity_X = read_float(data + 12);
    handler->current_velocity_Y = read_float(data + 16);
    handler->operationMode = data[36];
    handler->controlMode = data[38];
    handler->trajectoryMode = data[39];
    handler->manualAngleX = read_float(data + 40);
    handler->manualAngleY = read_float(data + 44);
    handler->currentX = read_float(data + 48);
    handler->currentY = read_float(data + 52);
    handler->PID_KP = read_float(data + 56);
    handler->PID_KI = read_float(data + 60);
    handler->PID_KD = read_float(data + 64);
    handler->PV_KP = read_float(data + 68);
    handler->PV_KV = read_float(data + 72);
    handler->ALPHA = read_float(data + 76);
    handler->dt = read_float(data + 92);
    handler->ball_detected = data[96];
}

/* 串口回调校验通过后交来 97 字节载荷。解包写入共享对象，主循环随后能读到新值。 */
void DataHandler_ProcessUARTData(DataHandler *handler, const uint8_t *data, uint16_t size) {
    if (handler && data && size == PACKET_SIZE) {
        parseDataPacket(handler, data);
    }
}
