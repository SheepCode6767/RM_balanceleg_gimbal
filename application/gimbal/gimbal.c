#include "gimbal.h"
#include "robot_def.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "DMmotor.h"
#include "bsp_dwt.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

#define YAW_DM_TORQUE_LIMIT 3.0f

static DMMotorInstance *yaw_motor, *pitch_motor;
static attitude_t *gimbal_IMU_data;
static Publisher_t *gimbal_pub;
static Subscriber_t *gimbal_sub;
static Gimbal_Upload_Data_s gimbal_feedback_data;
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;
static float pitch_torque_ff, pitch_speed_ff;
float pitchtorff = 1.2f;
float pitchgyroff = 1.2f;
// 绕 Yaw 轴的等效转动惯量 (kg·m²)，待实测，可在线调整。
volatile float yaw_vision_inertia_kg_m2 = 0.0323f;

static float GimbalCalcYawVisionTorque(const Gimbal_Ctrl_Cmd_s *cmd, float yaw, float yaw_rate)
{
    const float inertia = yaw_vision_inertia_kg_m2;
    const float angle_error = remainderf(cmd->yaw - yaw, 2.0f * PI);
    const float rate_error = cmd->yaw_gyro_feedforward - yaw_rate;
    const float wn = 40.0f;
    const float zeta = 0.707f;
    const float kp = inertia * wn * wn;
    const float kd = 2.0f * zeta * wn * inertia;
    const float torque = inertia * cmd->yaw_acc_feedforward + kp * angle_error + kd * rate_error;
    if (inertia <= 0.0f || !isfinite(torque)) return 0.0f;
    return fminf(YAW_DM_TORQUE_LIMIT, fmaxf(-YAW_DM_TORQUE_LIMIT, torque));
}

static void GimbalRestoreYawPID(void)
{
    // 自瞄期间两环暂停，恢复前同步微分历史、输出滤波和计时。
    PIDInstance *angle = &yaw_motor->motor_controller.angle_PID;
    PIDInstance *speed = &yaw_motor->motor_controller.speed_PID;
    angle->Iout = angle->ITerm = angle->Last_ITerm = angle->Last_Err = 0.0f;
    speed->Iout = speed->ITerm = speed->Last_ITerm = speed->Last_Err = speed->Last_Output = 0.0f;
    angle->Last_Measure = gimbal_IMU_data->Yaw;
    speed->Last_Measure = gimbal_IMU_data->Gyro[2];
    DWT_GetDeltaT(&angle->DWT_CNT);
    DWT_GetDeltaT(&speed->DWT_CNT);
}

void GimbalInit(void)
{
    gimbal_IMU_data = INS_Init();
    Motor_Init_Config_s pitch_config = {
        .can_init_config = {.can_handle = &hcan1, .tx_id = 0x1, .rx_id = 0x11},
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 12.5f,
                .IntegralLimit = 0.5f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 10.0f,
            },
            .speed_PID = {
                .Kp = 0.91f,
                .Ki = 9.91f,
                .IntegralLimit = 1.5f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 10.0f,
            },
            .other_angle_feedback_ptr = &gimbal_IMU_data->Roll,
            .other_speed_feedback_ptr = &gimbal_IMU_data->Gyro[1],
            .current_feedforward_ptr = &pitch_torque_ff,
            .speed_feedforward_ptr = &pitch_speed_ff,
        },
        .controller_setting_init_config = {
            .feedforward_flag = CURRENT_AND_SPEED_FEEDFORWARD,
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .control_range = {.P_max = 6.283f, .V_max = 30.0f, .T_max = 10.0f},
        },
        .motor_type = DM_MOTOR,
    };
    pitch_motor = DMMotorInit(&pitch_config);

    Motor_Init_Config_s yaw_config = {
        .can_init_config = {.can_handle = &hcan2, .tx_id = 0x5, .rx_id = 0x15},
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 12.27f,
                .Ki = 2.282f,
                .IntegralLimit = 10.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 10.0f,
            },
            .speed_PID = {
                .Kp = 0.75221124f,
                .Ki = 0.81353057f,
                .Kd = 0.00001875f,
                .Derivative_LPF_RC = 0.1f,
                .Output_LPF_RC = 0.001f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement | PID_OutputFilter,
                .IntegralLimit = 1.875f,
                .MaxOut = 1.875f,
            },
            .other_angle_feedback_ptr = &gimbal_IMU_data->Yaw,
            .other_speed_feedback_ptr = &gimbal_IMU_data->Gyro[2],
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .control_range = {.P_max = 3.14159f, .V_max = 30.0f, .T_max = 10.0f},
        },
        .motor_type = DM_MOTOR,
    };
    yaw_motor = DMMotorInit(&yaw_config);
    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

static void GimbalSetTargets(uint8_t vision)
{
    const Gimbal_Ctrl_Cmd_s *cmd = &gimbal_cmd_recv;
    float yaw_ref = cmd->yaw;
    float torque = 0.0f;
    if (vision) {
        yaw_ref = GimbalCalcYawVisionTorque(cmd, gimbal_IMU_data->Yaw, gimbal_IMU_data->Gyro[2]);
        torque = 0.0306f * cmd->for_pitchaccel * pitchtorff + 0.276f * cmd->for_pitchgryo * pitchgyroff
                 + 0.773f * arm_sin_f32(gimbal_IMU_data->Roll) + 0.278f;
    }

    // 参考值与外环类型一起提交，防止切换时把角度当作力矩。
    taskENTER_CRITICAL();
    if (!vision && yaw_motor->motor_settings.outer_loop_type == OPEN_LOOP) GimbalRestoreYawPID();
    yaw_motor->motor_settings.outer_loop_type = vision ? OPEN_LOOP : ANGLE_LOOP;
    DMMotorSetRef(yaw_motor, yaw_ref);
    // DMMotorEnable1(yaw_motor);
    DMMotorStop(yaw_motor);
    // 机械下限回推优先于视觉前馈，退出保护后恢复正常闭环。
    uint8_t recovering = pitch_motor->measure.pos < -0.2f;
    pitch_motor->motor_controller.speed_PID.MaxOut = recovering ? 0.0f : 10.0f;
    pitch_torque_ff = recovering ? 2.0f : torque;
    pitch_speed_ff = vision && !recovering ? cmd->for_pitchgryo : 0.0f;
    DMMotorSetRef(pitch_motor, cmd->pitch);
    // DMMotorEnable1(pitch_motor);
    DMMotorStop(pitch_motor);
    taskEXIT_CRITICAL();
}

void GimbalTask(void)
{
    if (!pitch_motor || !yaw_motor) return;
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
    switch (gimbal_cmd_recv.gimbal_mode) {
        case GIMBAL_GYRO_MODE:
            GimbalSetTargets(0);
            break;
        case GIMBAL_VISION_MODE:
            GimbalSetTargets(1);
            break;
        case GIMBAL_ZERO_FORCE:
        default:
            DMMotorStop(pitch_motor);
            DMMotorStop(yaw_motor);
            pitch_speed_ff = pitch_torque_ff = 0.0f;
            break;
    }

    float yaw_deg = fmodf(yaw_motor->measure.pos * RAD_2_DEGREE, 360.0f);
    if (yaw_deg < 0.0f) yaw_deg += 360.0f;
    gimbal_feedback_data.gimbal_imu_data = gimbal_IMU_data;
    gimbal_feedback_data.pitchecd = pitch_motor->measure.pos;
    gimbal_feedback_data.pitchtor = pitch_motor->measure.tor;
    gimbal_feedback_data.yaw_motor_single_round_angle = (uint16_t)yaw_deg;
    gimbal_feedback_data.yaw_ecd = (uint16_t)(yaw_deg * 8192.0f / 360.0f) & 0x1fffu;
    PubPushMessage(gimbal_pub, &gimbal_feedback_data);
}
