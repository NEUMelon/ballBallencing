/* 作者 study，创建于 2025 年 4 月 1 日。 */

#include "servo.h"
#include "control.h"
#include "main.h"
#include <stdio.h>
#include <math.h>
static float KP = 0.6f;
static float KI = 0.0001f;
static float KD = 0.02f;
static float PV_KP = 0.75755102f;
static float PV_KV = 0.09081633f;
static float ALPHA = 0.5;

/* 每轴各自保存积分和上次输出。单位：速度为 cm/s，比例项、积分项、微分项和输出均为度。 */
typedef struct {
    float kp, ki, kd;
    float current_V, prop, integral, derivative, prev_output;
} PIDController;

static PIDController PID_X, PID_Y;
static DataHandler *handler;
static float desired_X, desired_Y, current_X, current_Y;
static float prev_setpoint_x, prev_setpoint_y, tolerance;
static bool newsetpoint;

/* main 在启动时把中断和主循环共用的对象交给控制器，两个轴从相同的初始增益起步。 */
void Control_init(DataHandler *dataHandler) {
    handler = dataHandler;
    PID_X = (PIDController){.kp = KP, .ki = KI, .kd = KD};
    PID_Y = PID_X;
}

/* 待机和手动回平调用。原版用横轴当前增益初始化两轴，清积分、速度和历史输出；
 * 下一轮自动控制再分别装载两轴增益。 */
void Control_Reset(void) {
    PID_X = (PIDController){.kp = PID_X.kp, .ki = PID_X.ki, .kd = PID_X.kd};
    PID_Y = PID_X;
}

/* 正式演示使用。Control_Loop 每轮从共享 handler 读取位置、两轴速度及参数。
 * 所有正式演示任务均从上位机收取等效目标。
 * 换点检测先比较上轮缓存，再取本轮目标；PID_X/Y 先取缓存的增益，新包里的增益留给下一轮迭代。 */
static void Control_update_parameters(void) {
    newsetpoint = desired_X != prev_setpoint_x || desired_Y != prev_setpoint_y;
    prev_setpoint_x = desired_X;
    prev_setpoint_y = desired_Y;
    desired_X = handler->desiredX;
    desired_Y = handler->desiredY;
    tolerance = handler->tolerance;
    current_X = handler->currentX;
    current_Y = handler->currentY;

    /* PID 模式下，X 从 PID_KP/KD 槽取增益，Y 借用 PV_KP/KV，Ki 共用。
     * 负增益代表沿用缓存。球速及 ALPHA 则在本轮直接更新。 */
    PID_X.kp = KP;
    PID_X.ki = KI;
    PID_X.kd = KD;
    PID_Y.kp = PV_KP;
    PID_Y.ki = KI;
    PID_Y.kd = PV_KV;
    PV_KP = (handler->PV_KP < 0.0f) ? PV_KP : handler->PV_KP;
    PV_KV = (handler->PV_KV < 0.0f) ? PV_KV : handler->PV_KV;
    KP = (handler->PID_KP < 0.0f) ? KP : handler->PID_KP;
    KI = (handler->PID_KI < 0.0f) ? KI : handler->PID_KI;
    KD = (handler->PID_KD < 0.0f) ? KD : handler->PID_KD;
    PID_X.current_V = handler->current_velocity_X;
    PID_Y.current_V = handler->current_velocity_Y;
    ALPHA = handler->ALPHA;
}

/* 正式演示使用。每次 Control_Loop 分别以 PID_X、PID_Y 调用，输入为该轴等效参考与测量位置（cm），
 * 速度来自包内的轴向反馈（cm/s），时间来自上位机 dt（s）。误差 e = 参考 − 测量。
 * P、I、D 都换算为角度（°）；最终输出是送往 Servo_*_SetAngle 的舵机指令角，已含上位机编码的水平项。 */
static void Control_PID(PIDController *pid, float setpoint, float measurement, float *output) {

    /* ball_detected 为 0 时清三项并返回零指令。正式上位机回到已调的水平角另用 MANUAL 帧。 */
    if (!handler->ball_detected) {
        pid->derivative = 0;
        pid->integral = 0;
        pid->prop = 0;
        *output = 0;
        return;
    }
    float dt = handler->dt;
    float error = setpoint - measurement;

    /* Kp [°/cm]。正式上位机令 reference = measured + (水平角 + 相对水平的驱动角) / Kp，
     * 故仅 P 项就能复原这两项的和。reference 的数值通常与屏幕准星坐标不同。 */
    float prop = pid->kp * error;
    pid->prop = prop;
    /* Kd [°/(cm/s)]，D = −Kd × 速度反馈。此处直接阻尼球速，不对相邻误差做差分。 */
    float derivative = pid->kd * (-pid->current_V);
    if (newsetpoint) {
        pid->integral = 0;
    }
    /* 容差内保留 P 与已有 I，将 D 减半；容差外按 Ki [°/(cm·s)] × e × dt 积分。
     * 正式 target_packet 发送 Ki = 0。若启用非零 Ki，注意 dt 是帧间隔，而调用频率是主循环频率。 */
    if (fabs(error) < tolerance) {
        derivative *= 0.5f;
    } else {
        pid->integral += pid->ki * error * dt;
    }
    float integral_limit = 23.5f;
    if (pid->integral > integral_limit) pid->integral = integral_limit;
    if (pid->integral < -integral_limit) pid->integral = -integral_limit;
    pid->derivative = derivative;

    float output_raw = prop + pid->integral + derivative;
    /* 输出角 = α × 上次输出角 + (1−α) × 本轮 P+I+D；α 无量纲。回报中的 D 单独乘以 (1−α)，原版的上次 D 字段始终为 0。 */
    *output = ALPHA * pid->prev_output + (1 - ALPHA) * output_raw;
    pid->prev_output = *output;
    pid->derivative = ALPHA * 0.0f + (1 - ALPHA) * pid->derivative;
}

/* 正式演示使用。自动模式的 POINT 分支在主循环调用；先刷新参数和球状态，
 * 然后分别计算两个输出角（°），分别交给 Servo_X_SetAngle/Y_SetAngle 写 PWM。
 * 发回的 Servo_X/Y 是限幅和机械零位换算之前的计算值；kp_x、kd_x、ki_x 等字段装的是各项贡献而非增益。 */
void Control_Loop(void) {
    float servo_X_output, servo_Y_output;
    Control_update_parameters();
    Control_PID(&PID_X, desired_X, current_X, &servo_X_output);
    Control_PID(&PID_Y, desired_Y, current_Y, &servo_Y_output);
    Servo_X_SetAngle(servo_X_output);
    Servo_Y_SetAngle(servo_Y_output);
    char debug_buf2[256];
    snprintf(debug_buf2, sizeof(debug_buf2),
        "{\"Servo_X\":%.2f,\"Servo_Y\":%.2f,\"desired_X\":%.2f,\"desired_Y\":%.2f,"
        "\"kp_x\":%.2f,\"kd_x\":%.2f,\"ki_x\":%.2f,"
        "\"kp_y\":%.2f,\"kd_y\":%.2f,\"ki_y\":%.2f}",
        servo_X_output, servo_Y_output,
        desired_X, desired_Y,
        PID_X.prop, PID_X.derivative, PID_X.integral,
        PID_Y.prop, PID_Y.derivative, PID_Y.integral);

    UART_sendString(debug_buf2);
    UART_sendString("\r\n");
}
