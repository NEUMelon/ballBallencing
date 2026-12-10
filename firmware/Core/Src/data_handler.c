/* 作者 study，创建于 2025 年 3 月 30 日。 */

#include "data_handler.h"
#include "stm32f1xx.h"
#include <string.h>

/* 控制帧采用小端单精度数。按字节复制既能处理未对齐地址，也保留原始浮点位模式。 */
static float read_float(const uint8_t *bytes) {
    float value;
    memcpy(&value, bytes, sizeof(value));
    return value;
}

/* 在接收中断中解包。偏移从载荷首字节算起，不能因精简了内存字段而挪动线上位置。
 * 20..35、37、80..91 属于其他模式，仍随整包参加校验。 */
static void decode_payload(volatile ControlFrame *frame, const uint8_t *data) {
    frame->tolerance = read_float(data);
    frame->desiredX = read_float(data + 4);
    frame->desiredY = read_float(data + 8);
    frame->current_velocity_X = read_float(data + 12);
    frame->current_velocity_Y = read_float(data + 16);
    frame->operationMode = data[36];
    frame->controlMode = data[38];
    frame->trajectoryMode = data[39];
    frame->manualAngleX = read_float(data + 40);
    frame->manualAngleY = read_float(data + 44);
    frame->currentX = read_float(data + 48);
    frame->currentY = read_float(data + 52);
    frame->PID_KP = read_float(data + 56);
    frame->PID_KI = read_float(data + 60);
    frame->PID_KD = read_float(data + 64);
    frame->PV_KP = read_float(data + 68);
    frame->PV_KV = read_float(data + 72);
    frame->ALPHA = read_float(data + 76);
    frame->dt = read_float(data + 92);
    frame->ball_detected = data[96];
}


/* 只在 USART2 中断里推进状态。等待包头期间，AA AA 55 也能对齐到最后一对 AA 55。 */
typedef enum { WAIT_AA, WAIT_55, READ_PAYLOAD, READ_CHECKSUM } ReceiveState;
static ReceiveState state = WAIT_AA;
static uint8_t payload[PACKET_SIZE];
static uint16_t count;
static uint8_t checksum;
static volatile ControlFrame latest_frame;

/* 硬件报告丢字节或线路错误时，保留上次有效指令，重新找下一帧。 */
void Protocol_DiscardPartialFrame(void) {
    state = WAIT_AA;
}

void Protocol_ReceiveByte(uint8_t byte) {
    switch (state) {
        case WAIT_AA:
            if (byte == START_BYTE_1) state = WAIT_55;
            break;
        case WAIT_55:
            if (byte == START_BYTE_2) {
                count = 0;
                checksum = 0;
                state = READ_PAYLOAD;
            } else if (byte != START_BYTE_1) {
                state = WAIT_AA;
            }
            break;
        case READ_PAYLOAD:
            payload[count++] = byte;
            checksum ^= byte;
            if (count == sizeof(payload)) state = READ_CHECKSUM;
            break;
        case READ_CHECKSUM:
            if (byte == checksum) decode_payload(&latest_frame, payload);
            state = WAIT_AA;
            break;
    }
}

/* 启动等待结束后沿用原版行为，将有效指令清回待机。 */
void Protocol_ResetCommand(void) {
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    latest_frame = (ControlFrame){0};
    __set_PRIMASK(mask);
}

/* 主循环只在复制本帧时短暂屏蔽中断；计算两轴舵角及发送回报期间可以正常收字节。 */
void Protocol_ReadLatest(ControlFrame *frame) {
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *frame = latest_frame;
    __set_PRIMASK(mask);
}
