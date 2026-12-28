#include "stdio.h"
#include <math.h>
#include "dmbim088.h"
#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "DMMotor.h"
#include "bmi088.h"
#include "referee_UI.h"
#include "robot_test.h"
#include "bsp_dwt.h"

static float yaw_speed_feedforward   = 0.0f; // 速度前馈值
static float yaw_current_feedforward = 0.0f; // 电流(扭矩)前馈值
float target_speed                   = 0.0f;
float friction_ff                    = 0.0f;
float forcurrentff                   = 0.95f;
float pitchtorff                     = 1.2f;
float pitchgyroff                    = 1.2f;
float forspeedff                     = 3.20f;
DMMotorInstance *yaw_motor;
#define YAW_FRICTION_POS_CURRENT 430.0f
#define YAW_FRICTION_NEG_CURRENT 650.0f
#define SPEED_DEADBAND           0.3f
#define GIMBAL_LOG_DIV           20u

// GM6020 控制输出约为 ±16000 电流单位, DM4310 使用力矩单位(N·m).
// 先按全量程映射到安全的 3 N·m, 保持原有 Yaw 模糊 PID/LQI 控制结构不变.
#define YAW_DM_TORQUE_LIMIT           3.0f
#define YAW_LEGACY_CURRENT_FULL_SCALE 16000.0f
#define YAW_LEGACY_TO_DM_TORQUE       (YAW_DM_TORQUE_LIMIT / YAW_LEGACY_CURRENT_FULL_SCALE)

#define FUZZY_LEVEL_LIMIT        3.0f
#define YAW_ANGLE_KP_BASE        12.27f
#define YAW_ANGLE_KD_BASE        0.0f
#define YAW_ANGLE_KP_DELTA_SCALE 0.8f
#define YAW_ANGLE_KD_DELTA_SCALE 0.15f
#define YAW_ANGLE_KP_MIN         6.0f
#define YAW_ANGLE_KP_MAX         30.0f
#define YAW_ANGLE_KD_MIN         0.0f
#define YAW_ANGLE_KD_MAX         2.5f
// rad / rad/s 归一化范围: 误差约20deg, 角速度约4rad/s对应模糊全集[-3,3]
#define YAW_ERR_MAX_FOR_FUZZY  0.349066f
#define YAW_RATE_MAX_FOR_FUZZY 4.0f
#define FUZZY_HYSTERESIS_BAND  0.35f
#define YAW_RATE_LPF_ALPHA     0.20f
#define YAW_GAIN_LPF_ALPHA     0.20f

static const float delta_Kp_table[7][7] = {
    {2.500f, 2.200f, 1.800f, 1.500f, 1.800f, 2.200f, 2.500f},
    {2.200f, 1.800f, 1.200f, 0.800f, 1.200f, 1.800f, 2.200f},
    {1.800f, 1.200f, 0.400f, 0.000f, 0.400f, 1.200f, 1.800f},
    {1.500f, 0.800f, 0.000f, -1.000f, 0.000f, 0.800f, 1.500f},
    {1.800f, 1.200f, 0.400f, 0.000f, 0.400f, 1.200f, 1.800f},
    {2.200f, 1.800f, 1.200f, 0.800f, 1.200f, 1.800f, 2.200f},
    {2.500f, 2.200f, 1.800f, 1.500f, 1.800f, 2.200f, 2.500f}};

static const float delta_Kd_table[7][7] = {
    {2.000f, 1.800f, 1.400f, 1.000f, 1.400f, 1.800f, 2.000f},
    {1.800f, 1.600f, 1.200f, 0.800f, 1.200f, 1.600f, 1.800f},
    {1.400f, 1.200f, 0.800f, 0.400f, 0.800f, 1.200f, 1.400f},
    {1.000f, 0.800f, 0.400f, 0.000f, 0.400f, 0.800f, 1.000f},
    {1.400f, 1.200f, 0.800f, 0.400f, 0.800f, 1.200f, 1.400f},
    {1.800f, 1.600f, 1.200f, 0.800f, 1.200f, 1.600f, 1.800f},
    {2.000f, 1.800f, 1.400f, 1.000f, 1.400f, 1.800f, 2.000f}};

static float yaw_rate_lpf             = 0.0f;
static float yaw_kp_lpf               = YAW_ANGLE_KP_BASE;
static float yaw_kd_lpf               = YAW_ANGLE_KD_BASE;
static uint8_t last_e_idx             = 3u;
static uint8_t last_ec_idx            = 3u;
static gimbal_mode_e last_gimbal_mode = GIMBAL_ZERO_FORCE;
float yaw_adrc_angle_kp               = 56.0f;
float yaw_adrc_angle_kd               = 0.0f;
float yaw_adrc_max_speed_ref          = 8.0f;
float yaw_adrc_speed_b0               = 0.0058f;
float yaw_adrc_speed_beta1            = 80.0f;
float yaw_adrc_speed_beta2            = 1200.0f;
float yaw_adrc_speed_kp               = 102.0f;
float yaw_adrc_speed_max_out          = 16000.0f;
float yaw_adrc_current_limit          = 16000.0f;
float yaw_adrc_ctrl_alpha             = 1.0f;
float yaw_adrc_ctrl_delta             = 0.02f;
float yaw_adrc_eso_alpha              = 0.5f;
float yaw_adrc_eso_delta              = 0.02f;
float yaw_adrc_deadband               = 0.0f;
float yaw_adrc_target_slope           = 120.0f;
float yaw_adrc_pos_err                = 0.0f;
float yaw_adrc_speed_ref              = 0.0f;
float yaw_adrc_speed_output           = 0.0f;
float yaw_adrc_ff_current             = 0.0f;
float yaw_adrc_output                 = 0.0f;
float yaw_lqi_inertia_ff              = 172.2550f;
float yaw_lqi_viscous_ff              = 125.9302f;
float yaw_lqi_kp                      = 126000.0f;
float yaw_lqi_kd                      = 17500.0f;
float yaw_lqi_ki                      = 80.0f;
float yaw_lqi_integral_limit          = 2.0f;
float yaw_lqi_fb_limit                = 15500.0f;
float yaw_lqi_current_limit           = 16000.0f;
float yaw_eso_b0                      = 0.00588235f;
float yaw_eso_wo                      = 18.0f;
float yaw_eso_disturbance_limit       = 2000.0f;
float yaw_lqi_pos_err                 = 0.0f;
float yaw_lqi_vel_err                 = 0.0f;
float yaw_lqi_integral                = 0.0f;
float yaw_lqi_ff_current              = 0.0f;
float yaw_lqi_fb_current              = 0.0f;
float yaw_eso_disturbance_acc         = 0.0f;
float yaw_eso_disturbance_current     = 0.0f;
float yaw_lqi_output                  = 0.0f;
static uint32_t yaw_lqi_dwt_cnt       = 0;
static float yaw_eso_z1               = 0.0f;
static float yaw_eso_z2               = 0.0f;
static float yaw_lqi_last_output      = 0.0f;

static float clampf_local(float x, float min_val, float max_val)
{
    if (x < min_val)
        return min_val;
    if (x > max_val)
        return max_val;
    return x;
}

static uint8_t fuzzy_index_from_norm(float normalized_value)
{
    float limited = clampf_local(normalized_value, -FUZZY_LEVEL_LIMIT, FUZZY_LEVEL_LIMIT);
    int idx       = (int)(limited + (limited >= 0.0f ? 0.5f : -0.5f)) + 3;

    if (idx < 0)
        idx = 0;
    if (idx > 6)
        idx = 6;
    return (uint8_t)idx;
}

static uint8_t fuzzy_index_with_hysteresis(float normalized_value, uint8_t last_idx)
{
    float limited    = clampf_local(normalized_value, -FUZZY_LEVEL_LIMIT, FUZZY_LEVEL_LIMIT);
    float last_level = (float)last_idx - 3.0f;
    float diff       = limited - last_level;
    if (diff < 0.0f)
        diff = -diff;

    if (diff < FUZZY_HYSTERESIS_BAND)
        return last_idx;

    return fuzzy_index_from_norm(limited);
}

static float wrap_to_pi(float angle)
{
    while (angle > PI)
        angle -= 2.0f * PI;
    while (angle < -PI)
        angle += 2.0f * PI;
    return angle;
}

static float GimbalYawLegacyCurrentToDMTorque(float legacy_current)
{
    float torque = legacy_current * YAW_LEGACY_TO_DM_TORQUE;
    return clampf_local(torque, -YAW_DM_TORQUE_LIMIT, YAW_DM_TORQUE_LIMIT);
}

static float GimbalYawDMPositionToDegree(const DMMotorInstance *motor)
{
    float yaw_pos_deg = motor->measure.pos * RAD_2_DEGREE;
    while (yaw_pos_deg >= 360.0f)
        yaw_pos_deg -= 360.0f;
    while (yaw_pos_deg < 0.0f)
        yaw_pos_deg += 360.0f;
    return yaw_pos_deg;
}

static void GimbalUpdateYawAngleFuzzyPID(float yaw_ref, float yaw_measure, float yaw_rate)
{
    float e = wrap_to_pi(yaw_ref - yaw_measure);
    // 视觉模式下角速度噪声较大,先低通再作为ec近似
    yaw_rate_lpf += YAW_RATE_LPF_ALPHA * (yaw_rate - yaw_rate_lpf);
    float ec = -yaw_rate_lpf;

    float e_norm  = (e / YAW_ERR_MAX_FOR_FUZZY) * FUZZY_LEVEL_LIMIT;
    float ec_norm = (ec / YAW_RATE_MAX_FOR_FUZZY) * FUZZY_LEVEL_LIMIT;

    uint8_t e_idx  = fuzzy_index_with_hysteresis(e_norm, last_e_idx);
    uint8_t ec_idx = fuzzy_index_with_hysteresis(ec_norm, last_ec_idx);
    last_e_idx     = e_idx;
    last_ec_idx    = ec_idx;

    float kp_delta = delta_Kp_table[e_idx][ec_idx];
    float kd_delta = delta_Kd_table[e_idx][ec_idx];

    float kp_target = YAW_ANGLE_KP_BASE + YAW_ANGLE_KP_DELTA_SCALE * kp_delta;
    float kd_target = YAW_ANGLE_KD_BASE + YAW_ANGLE_KD_DELTA_SCALE * kd_delta;
    kp_target       = clampf_local(kp_target, YAW_ANGLE_KP_MIN, YAW_ANGLE_KP_MAX);
    kd_target       = clampf_local(kd_target, YAW_ANGLE_KD_MIN, YAW_ANGLE_KD_MAX);

    yaw_kp_lpf += YAW_GAIN_LPF_ALPHA * (kp_target - yaw_kp_lpf);
    yaw_kd_lpf += YAW_GAIN_LPF_ALPHA * (kd_target - yaw_kd_lpf);

    yaw_motor->motor_controller.angle_PID.Kp = clampf_local(yaw_kp_lpf, YAW_ANGLE_KP_MIN, YAW_ANGLE_KP_MAX);
    yaw_motor->motor_controller.angle_PID.Kd = clampf_local(yaw_kd_lpf, YAW_ANGLE_KD_MIN, YAW_ANGLE_KD_MAX);
}

float pitch_angle = -0.033, current_value;

DMMotorInstance *pitch_motor;
static attitude_t *gimbal_IMU_data;               // 云台IMU数据
static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息
// uint32_t ts = 0;
// float sinresult, forwardtor = 0.0f;
float pitch;
float tor = 0.0f;
float for_pitchgryo;
float for_pitchaccel;

static float GimbalCalcYawFriction(float ref_speed)
{
    if (ref_speed > SPEED_DEADBAND) {
        return YAW_FRICTION_POS_CURRENT;
    } else if (ref_speed < -SPEED_DEADBAND) {
        return -YAW_FRICTION_NEG_CURRENT;
    } else if (ref_speed >= 0.0f) {
        return (ref_speed / SPEED_DEADBAND) * YAW_FRICTION_POS_CURRENT;
    } else {
        return (ref_speed / SPEED_DEADBAND) * YAW_FRICTION_NEG_CURRENT;
    }
}

static void GimbalResetYawLQIESO(void)
{
    yaw_lqi_integral            = 0.0f;
    yaw_eso_z1                  = gimbal_IMU_data->Gyro[2];
    yaw_eso_z2                  = 0.0f;
    yaw_eso_disturbance_acc     = 0.0f;
    yaw_eso_disturbance_current = 0.0f;
    yaw_lqi_last_output         = 0.0f;
    DWT_GetDeltaT(&yaw_lqi_dwt_cnt);
}

static float GimbalCalcYawLQIESOCurrent(const Gimbal_Ctrl_Cmd_s *cmd)
{
    float dt    = DWT_GetDeltaT(&yaw_lqi_dwt_cnt);
    float b0    = fabsf(yaw_eso_b0) > 1e-6f ? yaw_eso_b0 : 0.00588235f;
    float beta1 = 2.0f * yaw_eso_wo;
    float beta2 = yaw_eso_wo * yaw_eso_wo;

    if (dt < 0.0001f) {
        dt = 0.0001f;
    } else if (dt > 0.02f) {
        dt = 0.02f;
    }

    yaw_lqi_pos_err = wrap_to_pi(cmd->yaw - gimbal_IMU_data->Yaw);
    yaw_lqi_vel_err = cmd->yaw_gyro_feedforward - gimbal_IMU_data->Gyro[2];

    yaw_lqi_integral += yaw_lqi_pos_err * dt;
    yaw_lqi_integral = clampf_local(yaw_lqi_integral,
                                    -yaw_lqi_integral_limit,
                                    yaw_lqi_integral_limit);

    friction_ff        = GimbalCalcYawFriction(cmd->yaw_gyro_feedforward);
    yaw_lqi_ff_current = forcurrentff * yaw_lqi_inertia_ff * cmd->yaw_acc_feedforward +
                         forspeedff * yaw_lqi_viscous_ff * cmd->yaw_gyro_feedforward +
                         friction_ff;

    yaw_lqi_fb_current = yaw_lqi_kp * yaw_lqi_pos_err +
                         yaw_lqi_kd * yaw_lqi_vel_err +
                         yaw_lqi_ki * yaw_lqi_integral;
    yaw_lqi_fb_current = clampf_local(yaw_lqi_fb_current, -yaw_lqi_fb_limit, yaw_lqi_fb_limit);

    float eso_err = yaw_eso_z1 - gimbal_IMU_data->Gyro[2];
    yaw_eso_z1 += dt * (yaw_eso_z2 + b0 * yaw_lqi_last_output - beta1 * eso_err);
    yaw_eso_z2 += dt * (-beta2 * eso_err);
    yaw_eso_disturbance_acc     = yaw_eso_z2;
    yaw_eso_disturbance_current = clampf_local(yaw_eso_z2 / b0,
                                               -yaw_eso_disturbance_limit,
                                               yaw_eso_disturbance_limit);

    yaw_lqi_output      = clampf_local(yaw_lqi_ff_current +
                                           yaw_lqi_fb_current -
                                           yaw_eso_disturbance_current,
                                       -yaw_lqi_current_limit,
                                       yaw_lqi_current_limit);
    yaw_lqi_last_output = yaw_lqi_output;

    yaw_adrc_pos_err      = yaw_lqi_pos_err;
    yaw_adrc_speed_ref    = cmd->yaw_gyro_feedforward;
    yaw_adrc_speed_output = yaw_lqi_fb_current - yaw_eso_disturbance_current;
    yaw_adrc_ff_current   = yaw_lqi_ff_current;
    yaw_adrc_output       = yaw_lqi_output;

    return yaw_lqi_output;
}

void GimbalInit()
{

    gimbal_IMU_data = INS_Init(); // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源
    // PITCH
    Motor_Init_Config_s pitch_config = {
        .can_init_config = {
            .can_handle = &hcan1,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp            = 12.5, // 4.5
                .Ki            = 0.0,  // 0
                .Kd            = 0,    // 0
                .IntegralLimit = 0.5,
                .Improve       = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut        = 10.0f,
            },
            .speed_PID = {
                .Kp            = 0.91, // 4.5
                .Ki            = 9.91, // 0
                .Kd            = 0,    // 0
                .IntegralLimit = 1.5f,
                .Improve       = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut        = 10.0f,
            },
            .other_angle_feedback_ptr = &gimbal_IMU_data->Roll,
            .other_speed_feedback_ptr = &gimbal_IMU_data->Gyro[1],
            .current_feedforward_ptr  = &tor,
            // .speed_feedforward_ptr    = &for_pitchgryo,
        },
        .controller_setting_init_config = {
            .feedforward_flag      = CURRENT_AND_SPEED_FEEDFORWARD,
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type       = ANGLE_LOOP,
            .close_loop_type       = SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag    = 0,
        },
        .motor_set = {
            .PosMXSet = 6.283,
            .VelMXSet = 30.0,
            .KpMXSet  = 500.0,
            .KdMXSet  = 5.0,
            .TorMXSet = 10.0,
            .flag     = 1,
        },
        .motor_contro_type     = TORQUE_LOOP_CONTRO,
        .motor_type            = DM_4310,
        .can_init_config.tx_id = 0x1,
        .can_init_config.rx_id = 0x11,
    };
    pitch_motor = DMMotorInit(&pitch_config);

    // YAW
    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id      = 0x1,
            .rx_id      = 0x11,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp            = YAW_ANGLE_KP_BASE, // 0.24, // 0.31, // 0.45
                .Ki            = 2.282,
                .Kd            = YAW_ANGLE_KD_BASE,
                .Improve       = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 10,
                .MaxOut        = 10,
            },
            .speed_PID = {
                .Kp                = 4011.7933f * YAW_LEGACY_TO_DM_TORQUE,
                .Ki                = 4338.8297f * YAW_LEGACY_TO_DM_TORQUE,
                .Kd                = 0.1f * YAW_LEGACY_TO_DM_TORQUE,
                .CoefA             = 0.0f,
                .CoefB             = 0.0f,
                .Derivative_LPF_RC = 0.1f,
                .Output_LPF_RC     = 0.001f,
                .Improve           = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement | PID_OutputFilter,
                .IntegralLimit     = 10000.0f * YAW_LEGACY_TO_DM_TORQUE,
                .MaxOut            = 13000.0f * YAW_LEGACY_TO_DM_TORQUE,
            },
            .other_angle_feedback_ptr = &gimbal_IMU_data->Yaw, // yaw反馈角度值
            // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            .other_speed_feedback_ptr = &gimbal_IMU_data->Gyro[2], // yaw反馈角速度值,注意方向
            .current_feedforward_ptr  = &yaw_current_feedforward,  // 电流前馈值指针
            .speed_feedforward_ptr    = &yaw_speed_feedforward,    // 速度前馈值指针
        },
        .controller_setting_init_config = {
            .feedforward_flag      = CURRENT_AND_SPEED_FEEDFORWARD,
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type       = ANGLE_LOOP,
            .close_loop_type       = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag    = MOTOR_DIRECTION_NORMAL,
        },
        .motor_set = {
            .PosMXSet = 6.283f,
            .VelMXSet = 30.0f,
            .KpMXSet  = 500.0f,
            .KdMXSet  = 5.0f,
            .TorMXSet = 10.0f,
            .flag     = 1,
        },
        .motor_contro_type = TORQUE_LOOP_CONTRO,
        .motor_type        = DM_4310,
    };

    // 电机对total_angle闭环,上电时为零,会保持静止,收到遥控器数据再动
    yaw_motor = DMMotorInit(&yaw_config);

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{
    // if (gimbal_IMU_data == NULL) {
    //     return;
    // }
    // sinresult = sinf(2 * PI / 5000 * ts);
    // if (sinresult > 0.3)
    //     forwardtor = 7.9f * (200000 - ts) / 200000 + 4.4f;
    // else
    //     forwardtor = 0.0f;
    // if (sinresult < -0.3)
    //     forwardtor = -7.9f * (200000 - ts) / 200000 + 4.4f;
    // else
    //     forwardtor = 0.0f;
    // if (gimbal_IMU_data->Roll > 25.0f)
    //     forwardtor = -1.7f;
    // if (gimbal_IMU_data->Roll < -35.0f)
    //     forwardtor = 2.8f;
    // if (ts > 100000) forwardtor = 0.0f;

    // @todo:现在已不再需要电机反馈,实际上可以始终使用IMU的姿态数据来作为云台的反馈,yaw电机的offset只是用来跟随底盘
    // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref
    // tor = -0.866f * arm_sin_f32(gimbal_IMU_data->Roll * 0.0174533f);//重力补偿需要重新标定
    if (pitch_motor->measure.pos < -0.2) {
        tor                                            = 2.0f;
        pitch_motor->motor_controller.speed_PID.MaxOut = 0.0;
    } else {
        pitch_motor->motor_controller.speed_PID.MaxOut = 10.0;
    }
    if (pitch_motor->measure.pos < -0.15) {
        pitch_motor->motor_controller.angle_PID.Kp = 6.0f;
    } else {
        pitch_motor->motor_controller.angle_PID.Kp = 12.5f;
    }
    // 动力学部分
    // 辨识出的动力学参数 (对应电机 yaw 电流单位):

    // 转动惯量 J (Inertia):      172.2550

    // 粘性摩擦 B (Viscous):      125.9302

    // 库仑摩擦 Tc (Coulomb/Static): 1280.9914

    // ====================================

    // 模型拟合优度 R^2: 0.9109
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
    switch (gimbal_cmd_recv.gimbal_mode) {
        // 停止
        case GIMBAL_ZERO_FORCE:
            DMMotorStop(pitch_motor);
            DMMotorSetTorque(pitch_motor, 0.0f);
            for_pitchgryo = 0.0f;

            DMMotorStop(yaw_motor);
            DMMotorSetTorque(yaw_motor, 0.0f);
            yaw_speed_feedforward                      = 0.0f;
            yaw_current_feedforward                    = 0.0f;
            yaw_rate_lpf                               = 0.0f;
            yaw_kp_lpf                                 = YAW_ANGLE_KP_BASE;
            yaw_kd_lpf                                 = YAW_ANGLE_KD_BASE;
            last_e_idx                                 = 3u;
            last_ec_idx                                = 3u;
            yaw_motor->motor_controller.angle_PID.Kp   = YAW_ANGLE_KP_BASE;
            yaw_motor->motor_controller.angle_PID.Kd   = YAW_ANGLE_KD_BASE;
            yaw_motor->motor_controller.angle_PID.Iout = 0;
            yaw_motor->motor_controller.speed_PID.Iout = 0;
            GimbalResetYawLQIESO();
            break;
        // 使用陀螺仪的反馈,底盘根据yaw电机的offset跟随云台或视觉模式采用
        case GIMBAL_GYRO_MODE: // 后续只保留此模式
            DMMotorEnable1(pitch_motor);
            DMMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch);
            // ts++;
            // tor = (0.0306f * gimbal_cmd_recv.for_pitchaccel * pitchtorff + 0.276f * gimbal_cmd_recv.for_pitchgryo * pitchgyroff + 0.773f * arm_sin_f32(gimbal_IMU_data->Roll) + 0.056f * signf_local(gimbal_IMU_data->Gyro[1]) + 0.278f);
            DMMotorSetTorque(pitch_motor, tor);
            // for_pitchgryo = gimbal_cmd_recv.for_pitchgryo;

            DMMotorEnable1(yaw_motor);
            yaw_motor->motor_controller.speed_PID.MaxOut = 10000.0f * YAW_LEGACY_TO_DM_TORQUE;
            GimbalUpdateYawAngleFuzzyPID(gimbal_cmd_recv.yaw, gimbal_IMU_data->Yaw, gimbal_IMU_data->Gyro[2]);
            DMMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw); // yaw和pitch会在robot_cmd中处理好多圈和单圈=
            DMMotorSetTorque(yaw_motor, 0.0f);
            yaw_current_feedforward = 0.0;
            yaw_speed_feedforward   = 0.0f;
            // forwardtor                                          = -forwardtor;
            // yaw_motor->motor_controller.current_feedforward_ptr = &forwardtor;
            // yaw_speed_feedforward   = gimbal_cmd_recv.yaw_gyro_feedforward;
            // yaw_current_feedforward = forcurrentff * gimbal_cmd_recv.yaw_acc_feedforward * 172.2550 + friction_ff + forspeedff * 125.9302 * gimbal_cmd_recv.yaw_gyro_feedforward;
            break;
        case GIMBAL_VISION_MODE:
            DMMotorEnable1(pitch_motor);
            tor = (0.0306f * gimbal_cmd_recv.for_pitchaccel * pitchtorff + 0.276f * gimbal_cmd_recv.for_pitchgryo * pitchgyroff + 0.773f * arm_sin_f32(gimbal_IMU_data->Roll) + 0.278f);
            DMMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch);
            DMMotorEnable1(yaw_motor);
            DMMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw);
            yaw_motor->motor_controller.speed_PID.MaxOut = 0.0f; // 视觉模式不使用速度环,只用角度环,通过调整角度环的输出限制来实现
            yaw_motor->motor_controller.speed_PID.Iout   = 0.0f; // 进入视觉模式后清除速度环积分,避免积分风up
            yaw_motor->motor_controller.angle_PID.Iout   = 0.0f; // 清除角度环积分,视觉模式下误差可能较大,先不积累积分
            if (last_gimbal_mode != GIMBAL_VISION_MODE) {
                GimbalResetYawLQIESO();
            }
            yaw_current_feedforward = GimbalCalcYawLQIESOCurrent(&gimbal_cmd_recv);
            DMMotorSetTorque(yaw_motor, GimbalYawLegacyCurrentToDMTorque(yaw_current_feedforward));
            yaw_speed_feedforward   = 0.0f;
            break;

        default:
            break;
    }
    last_gimbal_mode                                    = gimbal_cmd_recv.gimbal_mode;
    pitch_motor->motor_controller.speed_feedforward_ptr = &for_pitchgryo; // 直接将前馈指针指向控制命令中的前馈值,在控制函数中会自动加到pid_ref上
    // 本工程 DM 驱动不会读取 current_feedforward_ptr, 视觉模式 LQI 输出已通过 DMMotorSetTorque 写入力矩前馈
    yaw_motor->motor_controller.current_feedforward_ptr = &yaw_current_feedforward;
    yaw_motor->motor_controller.speed_feedforward_ptr   = &yaw_speed_feedforward;
    // 在合适的地方添加pitch重力补偿前馈力矩
    // 根据IMU姿态/pitch电机角度反馈计算出当前配重下的重力矩
    // ...

    // 设置反馈数据,主要是imu和yaw的ecd
    gimbal_feedback_data.gimbal_imu_data              = gimbal_IMU_data;
    gimbal_feedback_data.pitchecd                     = pitch_motor->measure.pos;
    gimbal_feedback_data.pitchtor                     = pitch_motor->measure.tor;
    float yaw_pos_deg                                 = GimbalYawDMPositionToDegree(yaw_motor);
    gimbal_feedback_data.yaw_motor_single_round_angle = (uint16_t)yaw_pos_deg; // 推送消息
    gimbal_feedback_data.yaw_ecd                      = (uint16_t)(yaw_pos_deg * 8192.0f / 360.0f) & 0x1fffu;
    // 推送消息
    memcpy(gimbal_feedback_data.gimbal_imu_data->q, gimbal_IMU_data->q, sizeof(float) * 4);
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}
