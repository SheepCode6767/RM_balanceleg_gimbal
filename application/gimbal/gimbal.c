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
#include "FreeRTOS.h"
#include "task.h"

static float yaw_speed_feedforward   = 0.0f; // 速度前馈值
static float yaw_current_feedforward = 0.0f; // 电流(扭矩)前馈值
float target_speed                   = 0.0f;
float pitchtorff                     = 1.2f;
float pitchgyroff                    = 1.2f;
DMMotorInstance *yaw_motor;
#define GIMBAL_LOG_DIV           20u

// 手动模式沿用 GM6020 电流到 DM4310 力矩的换算，自瞄直接计算 N·m。
#define YAW_DM_TORQUE_LIMIT           3.0f
#define YAW_LEGACY_CURRENT_FULL_SCALE 16000.0f
#define YAW_LEGACY_TO_DM_TORQUE       (YAW_DM_TORQUE_LIMIT / YAW_LEGACY_CURRENT_FULL_SCALE)

// Yaw 自瞄只需替换这一项，填入绕 Yaw 轴的等效转动惯量 (kg·m²)。
// 初值按旧控制器的 172.255 × 3 / 16000 估算，待实测。可在调试器中在线修改。
volatile float yaw_vision_inertia_kg_m2 = 0.0323f;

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

static float GimbalCalcYawVisionTorque(const Gimbal_Ctrl_Cmd_s *cmd, float yaw, float yaw_rate)
{
    const float inertia     = yaw_vision_inertia_kg_m2;
    const float angle_error = remainderf(cmd->yaw - yaw, 2.0f * PI); // rad，取最短转向
    const float rate_error  = cmd->yaw_gyro_feedforward - yaw_rate;  // rad/s

    // 按二阶误差模型配置增益，每帧用同一个实测惯量计算前馈和反馈。
    const float wn     = 40.0f;                       // 自然频率，rad/s
    const float zeta   = 0.707f;                      // 阻尼比
    const float kp     = inertia * wn * wn;           // 1600 J，N·m/rad
    const float kd     = 2.0f * zeta * wn * inertia;  // 56.56 J，N·m·s/rad
    const float torque = inertia * cmd->yaw_acc_feedforward + kp * angle_error + kd * rate_error;
    if (inertia <= 0.0f || !isfinite(torque))
        return 0.0f;

    return clampf_local(torque, -YAW_DM_TORQUE_LIMIT, YAW_DM_TORQUE_LIMIT);
}

static void GimbalSetYawVisionTorque(float torque)
{
    // DM 驱动在 OPEN_LOOP 下输出 pid_ref + 力矩前馈，切换时必须同时撤掉角度指令。
    taskENTER_CRITICAL();
    DMMotorSetRef(yaw_motor, 0.0f);
    yaw_motor->motor_settings.outer_loop_type = OPEN_LOOP;
    DMMotorSetTorque(yaw_motor, torque);
    DMMotorEnable1(yaw_motor);
    taskEXIT_CRITICAL();
}

static void GimbalRestoreYawPID(void)
{
    // 自瞄期间串级 PID 暂停。用当前反馈重置微分和计时，避免切回时带入旧状态。
    PIDInstance *angle = &yaw_motor->motor_controller.angle_PID;
    PIDInstance *speed = &yaw_motor->motor_controller.speed_PID;
    angle->Iout = angle->Last_Err = 0.0f;
    speed->Iout = speed->Last_Err = speed->Last_Output = 0.0f;
    angle->Last_Measure = gimbal_IMU_data->Yaw;
    speed->Last_Measure = gimbal_IMU_data->Gyro[2];
    DWT_GetDeltaT(&angle->DWT_CNT);
    DWT_GetDeltaT(&speed->DWT_CNT);

    taskENTER_CRITICAL();
    DMMotorSetTorque(yaw_motor, 0.0f);
    DMMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw);
    yaw_motor->motor_settings.outer_loop_type = ANGLE_LOOP;
    taskEXIT_CRITICAL();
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
            break;
        // 使用陀螺仪的反馈,底盘根据yaw电机的offset跟随云台或视觉模式采用
        case GIMBAL_GYRO_MODE: // 后续只保留此模式
            DMMotorEnable1(pitch_motor);
            DMMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch);
            // ts++;
            // tor = (0.0306f * gimbal_cmd_recv.for_pitchaccel * pitchtorff + 0.276f * gimbal_cmd_recv.for_pitchgryo * pitchgyroff + 0.773f * arm_sin_f32(gimbal_IMU_data->Roll) + 0.056f * signf_local(gimbal_IMU_data->Gyro[1]) + 0.278f);
            DMMotorSetTorque(pitch_motor, tor);
            // for_pitchgryo = gimbal_cmd_recv.for_pitchgryo;

            if (yaw_motor->motor_settings.outer_loop_type == OPEN_LOOP)
                GimbalRestoreYawPID();
            DMMotorEnable1(yaw_motor);
            yaw_motor->motor_controller.speed_PID.MaxOut = 10000.0f * YAW_LEGACY_TO_DM_TORQUE;
            GimbalUpdateYawAngleFuzzyPID(gimbal_cmd_recv.yaw, gimbal_IMU_data->Yaw, gimbal_IMU_data->Gyro[2]);
            DMMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw); // yaw和pitch会在robot_cmd中处理好多圈和单圈=
            DMMotorSetTorque(yaw_motor, 0.0f);
            yaw_current_feedforward = 0.0;
            yaw_speed_feedforward   = 0.0f;
            break;
        case GIMBAL_VISION_MODE:
            DMMotorEnable1(pitch_motor);
            tor = (0.0306f * gimbal_cmd_recv.for_pitchaccel * pitchtorff + 0.276f * gimbal_cmd_recv.for_pitchgryo * pitchgyroff + 0.773f * arm_sin_f32(gimbal_IMU_data->Roll) + 0.278f);
            DMMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch);
            GimbalSetYawVisionTorque(GimbalCalcYawVisionTorque(&gimbal_cmd_recv, gimbal_IMU_data->Yaw,
                                                              gimbal_IMU_data->Gyro[2]));
            break;

        default:
            break;
    }
    pitch_motor->motor_controller.speed_feedforward_ptr = &for_pitchgryo; // 直接将前馈指针指向控制命令中的前馈值,在控制函数中会自动加到pid_ref上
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
