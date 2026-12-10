/* 演示控制律沿用 SeniorX52 固件（原作者 study），在此按主循环的执行顺序整理。 */
#include "control.h"
#include "board.h"
#include "data_handler.h"
#include "servo.h"
#include <math.h>
#include <stdio.h>

typedef struct {
    float kp, ki, kd;
} Gains;

typedef struct {
    Gains gains;
    float position_term, integral_term, damping_term;  /* 三项对舵角的贡献，单位 °。 */
    float last_angle;
} AxisController;

static AxisController x_axis, y_axis;
static Gains next_x = {0.6f, 0.0001f, 0.02f};
static Gains next_y = {0.75755102f, 0.0001f, 0.09081633f};
static float previous_x, previous_y;
static bool reset_integral_next;

void Control_Init(void) {
    x_axis = (AxisController){.gains = next_x};
    y_axis = x_axis;
}

/* 待机和手动都会清空历史量，下一轮自动控制再装载各轴的有效增益。 */
static void reset_axes(void) {
    x_axis = (AxisController){.gains = x_axis.gains};
    y_axis = x_axis;
}

static float gain_if_valid(float incoming, float previous) {
    return incoming < 0.0f ? previous : incoming;
}

/* 保留正式版的逐轮时序：本轮使用缓存增益，新帧带来的增益在下一轮生效。
 * 协议为 Y 轴复用了 PV_KP、PV_KV 两个槽，两轴共用 Ki。 */
static void load_gains(const ControlFrame *frame) {
    x_axis.gains = next_x;
    y_axis.gains = next_y;
    next_x.kp = gain_if_valid(frame->PID_KP, next_x.kp);
    next_x.ki = gain_if_valid(frame->PID_KI, next_x.ki);
    next_x.kd = gain_if_valid(frame->PID_KD, next_x.kd);
    next_y.kp = gain_if_valid(frame->PV_KP, next_y.kp);
    next_y.ki = next_x.ki;
    next_y.kd = gain_if_valid(frame->PV_KV, next_y.kd);
}

/* 位置误差单位 cm，速度单位 cm/s，输出为已含上位机水平偏置的舵机指令角（°）。 */
static float axis_angle(AxisController *axis, const ControlFrame *frame,
                        float error, float speed) {
    if (!frame->ball_detected) {
        axis->position_term = axis->integral_term = axis->damping_term = 0;
        return 0;
    }
    axis->position_term = axis->gains.kp * error;
    float damping = axis->gains.kd * (-speed);
    if (reset_integral_next) axis->integral_term = 0;
    if (fabs(error) < frame->tolerance) {
        damping *= 0.5f;
    } else {
        axis->integral_term += axis->gains.ki * error * frame->dt;
    }
    if (axis->integral_term > 23.5f) axis->integral_term = 23.5f;
    if (axis->integral_term < -23.5f) axis->integral_term = -23.5f;

    float raw = axis->position_term + axis->integral_term + damping;
    float alpha = frame->ALPHA;
    axis->last_angle = alpha * axis->last_angle + (1 - alpha) * raw;
    /* 回报沿用原版的滤波权重和浮点零符号。线上字段 kd_x/kd_y 存的是阻尼贡献。 */
    axis->damping_term = alpha * 0.0f + (1 - alpha) * damping;
    return axis->last_angle;
}

static void run_automatic(const ControlFrame *frame) {
    load_gains(frame);
    float x = axis_angle(&x_axis, frame, frame->desiredX - frame->currentX, frame->current_velocity_X);
    float y = axis_angle(&y_axis, frame, frame->desiredY - frame->currentY, frame->current_velocity_Y);
    /* 正式版在发现目标变化后的下一轮清积分，保留这一拍延迟。 */
    reset_integral_next = frame->desiredX != previous_x || frame->desiredY != previous_y;
    previous_x = frame->desiredX;
    previous_y = frame->desiredY;

    Servo_X_SetAngle(x);
    Servo_Y_SetAngle(y);
    char reply[256];
    snprintf(reply, sizeof(reply),
        "{\"Servo_X\":%.2f,\"Servo_Y\":%.2f,\"desired_X\":%.2f,\"desired_Y\":%.2f,"
        "\"kp_x\":%.2f,\"kd_x\":%.2f,\"ki_x\":%.2f,"
        "\"kp_y\":%.2f,\"kd_y\":%.2f,\"ki_y\":%.2f}",
        x, y, frame->desiredX, frame->desiredY,
        x_axis.position_term, x_axis.damping_term, x_axis.integral_term,
        y_axis.position_term, y_axis.damping_term, y_axis.integral_term);
    UART_SendText(reply);
    UART_SendText("\r\n");
}

static void run_manual(const ControlFrame *frame) {
    reset_axes();
    Servo_X_SetAngle(frame->manualAngleX);
    Servo_Y_SetAngle(frame->manualAngleY);
    char reply[255];
    snprintf(reply, sizeof(reply),
        "{\"Servo_X\":%.2f,\"Servo_Y\":%.2f,\"desired_X\":%.2f,\"desired_Y\":%.2f}",
        frame->manualAngleX, frame->manualAngleY, 0.0, 0.0);
    UART_SendText(reply);
    UART_SendText("\r\n");
}

/* 每次循环取一份完整指令，两轴使用同一帧；等待新数据期间继续控球。 */
void Control_Step(void) {
    ControlFrame frame;
    Protocol_ReadLatest(&frame);
    switch (frame.operationMode) {
        case MODE_IDLE:
            Servo_X_SetAngle(0);
            Servo_Y_SetAngle(0);
            reset_axes();
            break;
        case MODE_MANUAL:
            run_manual(&frame);
            break;
        case MODE_AUTOMATIC:
            if (frame.controlMode == MODE_PID && frame.trajectoryMode == MODE_POINT)
                run_automatic(&frame);
            break;
        default:
            break;
    }
}
