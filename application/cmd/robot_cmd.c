// app
#include "robot_def.h"
#include "robot_cmd.h"
#include "shoot.h"
#include "chassis_can_link.h"
// #include "omni_UI.h"
// module
#include "remote_control.h"
#include "vtm_remote_control.h"
#include "ins_task.h"
#include "master_process.h"
#include "message_center.h"
#include "general_def.h"
#include "dji_motor.h"
#include "referee_UI.h"
#include "referee_init.h"
#include "tool.h"
#include "super_cap.h"
#include "AHRS_middleware.h"
#include "commite.h"
#include "crc_ref.h"
// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"

// vision
#include "robot_test.h"

#define RC_LOST                  (rc_data[TEMP].rc.switch_left == 0 && rc_data[TEMP].rc.switch_right == 0)

#define CHASSIS_CAN_TX_FREQ_HZ   400.0f
#define CHASSIS_CAN_TX_PERIOD_MS (1000.0f / CHASSIS_CAN_TX_FREQ_HZ)

#define CHASSIS_VX_LPF_ALPHA     0.04f // 底盘前进速度低通滤波系数

// 私有宏,自动将编码器转换成角度值
#define YAW_ALIGN_ANGLE (YAW_CHASSIS_ALIGN_ECD * ECD_ANGLE_COEF_DJI) // 对齐时的角度,0-360
#if PITCH_FEED_TYPE                                                  // Pitch电机反馈数据源为陀螺仪
#define PTICH_HORIZON_ANGLE 0                                        // PITCH水平时电机的角度
#if PITCH_ECD_UP_ADD
#define PITCH_LIMIT_ANGLE_UP   (((PITCH_POS_UP_LIMIT_ECD > PITCH_HORIZON_ECD) ? (PITCH_POS_UP_LIMIT_ECD - PITCH_HORIZON_ECD) : (PITCH_POS_UP_LIMIT_ECD + 8192 - PITCH_HORIZON_ECD)) * ECD_ANGLE_COEF_DJI)       // 云台竖直方向最大角度 0-360
#define PITCH_LIMIT_ANGLE_DOWN (((PITCH_POS_DOWN_LIMIT_ECD < PITCH_HORIZON_ECD) ? (PITCH_POS_DOWN_LIMIT_ECD - PITCH_HORIZON_ECD) : (PITCH_POS_DOWN_LIMIT_ECD - 8192 - PITCH_HORIZON_ECD)) * ECD_ANGLE_COEF_DJI) // 云台竖直方向最小角度 0-360
#else
#define PITCH_LIMIT_ANGLE_UP   (((PITCH_POS_UP_LIMIT_ECD < PITCH_HORIZON_ECD) ? (PITCH_POS_UP_LIMIT_ECD - PITCH_HORIZON_ECD) : (PITCH_POS_UP_LIMIT_ECD - 8192 - PITCH_HORIZON_ECD)) * ECD_ANGLE_COEF_DJI)       // 云台竖直方向最大角度 0-360
#define PITCH_LIMIT_ANGLE_DOWN (((PITCH_POS_DOWN_LIMIT_ECD > PITCH_HORIZON_ECD) ? (PITCH_POS_DOWN_LIMIT_ECD - PITCH_HORIZON_ECD) : (PITCH_POS_DOWN_LIMIT_ECD + 8192 - PITCH_HORIZON_ECD)) * ECD_ANGLE_COEF_DJI) // 云台竖直方向最小角度 0-360
#endif
#else                                                                   // PITCH电机反馈数据源为编码器
#define PTICH_HORIZON_ANGLE    (PITCH_HORIZON_ECD * ECD_ANGLE_COEF_DJI) // PITCH水平时电机的角度,0-360
#define PITCH_LIMIT_ANGLE_UP   (PITCH_POS_MAX_ECD * ECD_ANGLE_COEF_DJI) // 云台竖直方向最大角度 0-360
#define PITCH_LIMIT_ANGLE_DOWN (PITCH_POS_MIN_ECD * ECD_ANGLE_COEF_DJI) // 云台竖直方向最小角度 0-360
#endif

static Chassis_Ctrl_Cmd_s chassis_cmd_send;      // 发送给底盘应用的信息,包括控制信息和UI绘制相关
static Chassis_Upload_Data_s chassis_fetch_data; // 从底盘应用接收的反馈信息信息,底盘功率枪口热量与底盘运动状态等
static CANInstance *chassis_can;
static ChassisCanUploadRxCtx chassis_upload_rx_ctx;
static RC_ctrl_t *rc_data;        // 遥控器数据,初始化时返回
static RC_ctrl_t *rc_vision_data; // Vt03
static RC_ctrl_t *rc_dbus_data;   // DBUS remote source
// HostInstance *host_instance; // 上位机接口

// 这里的四元数以wxyz的顺序

static Publisher_t *gimbal_cmd_pub;            // 云台控制消息发布者
static Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息
static Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息

static Publisher_t *shoot_cmd_pub;           // 发射控制消息发布者
static Subscriber_t *shoot_feed_sub;         // 发射反馈信息订阅者
static Shoot_Ctrl_Cmd_s shoot_cmd_send;      // 传递给发射的控制信息
static Shoot_Upload_Data_s shoot_fetch_data; // 从发射获取的反馈信息

static Robot_Status_e robot_state; // 机器人整体工作状态

static referee_info_t *referee_data; // 用于获取裁判系统的数据
HostInstanceConf host_conf;
uint8_t UI_SendFlag = 1; // UI发送标志位
static MasterInstance *master_instance;
uint8_t auto_rune; // 自瞄打符标志位
float predict_ecd;
float rec_yaw, rec_pitch;
uint8_t i                       = 0;
uint8_t SuperCap_flag_from_user = 0; // 超电标志位
int32_t last_shoot_count        = 0; // 已发弹量

void RobotCMDInit()
{
    rc_data                      = RemoteControlInit(&huart3); // 修改为对应串口,注意如果是自研板dbus协议串口需选用添加了反相器的那个
    rc_dbus_data                 = rc_data;
    rc_vision_data               = VTMRemoteControlInit(&huart6);
    CAN_Init_Config_s can_config = {
        .can_handle          = &hcan2,
        .tx_id               = 0x22,
        .rx_id               = 0x11,
        .can_module_callback = ChassisCanUploadRxCallback,
        .id                  = &chassis_upload_rx_ctx,
    };

    chassis_upload_rx_ctx.upload_dst = &chassis_fetch_data;
    chassis_can                      = CANRegister(&can_config);
    CANSetDLC(chassis_can, sizeof(Chassis_Ctrl_Cmd_CAN_s));
    // referee_data    = RefereeHardwareInit(&huart6); // 裁判系统初始化,会同时初始化UI
    master_instance = MasterRegister(); // 上位机通信初始化
    gimbal_cmd_pub  = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub   = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub  = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    i               = 1;

#if PITCH_FEED_TYPE
    gimbal_cmd_send.pitch = 0;
#else
    gimbal_cmd_send.pitch = PTICH_HORIZON_ANGLE;
#endif

    robot_state = ROBOT_READY; // 启动时机器人进入工作模式,后续加入所有应用初始化完成之后再进入
}

/**
 * @brief  判断各种ID，选择客户端ID
 * @param  referee_info_t *referee_info
 * @retval none
 * @attention
 */
static void DeterminRobotID()
{
    if (referee_data == NULL) {
        return;
    }

    // id小于7是红色,大于7是蓝色,0为红色，1为蓝色   #define Robot_Red 0    #define Robot_Blue 1
    referee_data->referee_id.Robot_Color       = referee_data->GameRobotState.robot_id > 7 ? Robot_Blue : Robot_Red;
    referee_data->referee_id.Cilent_ID         = 0x0100 + referee_data->GameRobotState.robot_id; // 计算客户端ID
    referee_data->referee_id.Robot_ID          = referee_data->GameRobotState.robot_id;          // 计算机器人ID
    referee_data->referee_id.Receiver_Robot_ID = 0;
}

float yaw_control;   // 遥控器YAW自由度输入值
float pitch_control; // 遥控器PITCH自由度输入值

/**
 * @brief 根据gimbal app传回的当前电机角度计算和零位的误差
 *        单圈绝对角度的范围是0~360,说明文档中有图示
 * @todo  将单圈角度修改为-180~180
 *
 */
static void CalcOffsetAngle()
{
    // 别名angle提高可读性,不然太长了不好看,虽然基本不会动这个函数
    static float angle;
    static float gimbal_yaw_current_angle;                                                // 云台yaw轴当前角度
    static float gimbal_yaw_set_angle;                                                    // 云台yaw轴目标角度
    angle                               = gimbal_fetch_data.yaw_motor_single_round_angle; // 从云台获取的当前yaw电机单圈角度
    gimbal_yaw_current_angle            = gimbal_fetch_data.gimbal_imu_data->Yaw;         // 从云台获取的当前yaw电机陀螺仪角度
    gimbal_yaw_set_angle                = yaw_control;
    chassis_cmd_send.gimbal_error_angle = (gimbal_fetch_data.yaw_motor_single_round_angle - 50u) * DEGREE_2_RAD; // 云台误差角

#if YAW_ECD_GREATER_THAN_4096 // 如果大于180度
    if (angle < 180.0f + YAW_ALIGN_ANGLE && angle >= YAW_ALIGN_ANGLE - 180.0f)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE + 360.0f;
#else // 小于180度
    if (angle >= YAW_ALIGN_ANGLE - 180.0f && angle <= YAW_ALIGN_ANGLE + 180.0f) {
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    } else {
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE - 360.0f;
    }
#endif
}

/**
 * @brief 对Pitch轴角度变化进行限位
 *
 */
static void PitchAngleLimit()
{
    // 设定大喵电机的物理软限位值（需要根据实际位置进行修改）
    float max_ecd = 0.86f;  // 举例：电机最大位置(上仰限位)
    float min_ecd = -0.10f; // 举例：电机最小位置(下俯限位)

    // 预测目标对应的编码器位置：目标IMU - 当前IMU + 当前编码器
    // 这种方法排除了底盘运动或倾斜造成的车体坐标系到世界坐标系偏差
    predict_ecd = pitch_control - gimbal_fetch_data.gimbal_imu_data->Roll + gimbal_fetch_data.pitchecd;

    // 将预测位置限制在机械死区内，并相应地反推回限位时的IMU目标角度
    if (predict_ecd > max_ecd) {
        pitch_control = max_ecd - gimbal_fetch_data.pitchecd + gimbal_fetch_data.gimbal_imu_data->Roll;
    } else if (predict_ecd < min_ecd) {
        pitch_control = min_ecd - gimbal_fetch_data.pitchecd + gimbal_fetch_data.gimbal_imu_data->Roll;
    }

    gimbal_cmd_send.pitch = pitch_control;
}

/**
 * @brief 云台Yaw轴反馈值改单圈角度后过圈处理
 *
 */
static void YawControlProcess()
{
    const float pi     = 3.1415926f;
    const float two_pi = 6.2831852f;

    while (yaw_control - gimbal_fetch_data.gimbal_imu_data->Yaw > pi) {
        yaw_control -= two_pi;
    }
    while (yaw_control - gimbal_fetch_data.gimbal_imu_data->Yaw < -pi) {
        yaw_control += two_pi;
    }
}

static float heat_coef;

static void HeatControl()
{
    const float heat_stop_reserve = 15.0f;
    const float heat_coef_bonus   = 25.0f;
    float referee_heat;
    float effective_heat;
    float cooling_limit;
    float cooling_rate;
    if (shoot_cmd_send.friction_mode == FRICTION_OFF) {
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
    if (chassis_upload_rx_ctx.upload_dst->shooter_id1_17mm_cooling_limit == 0) {
        shoot_cmd_send.load_mode = LOAD_STOP;
        return;
    }
    referee_heat  = chassis_upload_rx_ctx.upload_dst->shooter_17mm_heat0;
    cooling_limit = chassis_upload_rx_ctx.upload_dst->shooter_id1_17mm_cooling_limit;
    cooling_rate  = chassis_upload_rx_ctx.upload_dst->shooter_id1_17mm_cooling_rate;
    static float rate_coef;
    if (heat_coef == 1)
        rate_coef = 1;
    else if (heat_coef >= 0.8 && heat_coef < 1)
        rate_coef = 0.8;
    else if (heat_coef >= 0.6 && heat_coef < 0.8)
        rate_coef = 0.6;
    else if (heat_coef < 0.6)
        rate_coef = 0.4;
    heat_coef = (cooling_limit - referee_heat + rate_coef * cooling_rate) / cooling_limit;
    if (heat_coef > 1.0f) {
        heat_coef = 1.0f;
    } else if (heat_coef < 0.0f) {
        heat_coef = 0.0f;
    }
    effective_heat = shoot_fetch_data.shooter_local_heat;
    if (referee_heat > effective_heat) {
        effective_heat = referee_heat;
    }
    // 新热量管理
    if (cooling_limit - heat_stop_reserve + heat_coef_bonus * heat_coef - effective_heat <= shoot_fetch_data.shooter_heat_control) {
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
};
//  底盘模式
static uint8_t rc_mode[5];
#define CHASSIS_FREE     0
#define CHASSIS_ROTATION 1
#define CHASSIS_FOLLOW   2
#define SHOOT_FRICTION   3
#define SHOOT_LOAD       4

/**
 * @brief  紧急停止,包括遥控器左上侧拨轮打满/重要模块离线/双板通信失效等
 *
 *
 * @todo   后续修改为遥控器离线则电机停止(关闭遥控器急停),通过给遥控器模块添加daemon实现
 *
 */
static void EmergencyHandler()
{
    gimbal_cmd_send.gimbal_mode   = GIMBAL_ZERO_FORCE;
    chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
    shoot_cmd_send.friction_mode  = FRICTION_OFF;
    shoot_cmd_send.load_mode      = LOAD_STOP;
    shoot_cmd_send.shoot_mode     = SHOOT_OFF;
    SuperCap_flag_from_user       = SUPER_USER_CLOSE;
    memset(rc_mode, 1, sizeof(uint8_t));
    memset(rc_mode + 1, 0, sizeof(uint8_t) * 4);
    LOGERROR("[CMD] emergency stop!");
}
/**
 * @brief 控制输入为遥控器(调试时)的模式和控制量设置
 *
 */
static void RemoteControlSet()
{

    shoot_cmd_send.shoot_mode   = SHOOT_ON; // 发射机构常开
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    shoot_cmd_send.shoot_rate   = 20; // 射频默认30Hz

    if (rc_data[TEMP].rc.dial > 400) {
        SuperCap_flag_from_user = SUPER_USER_OPEN;
    } else {
        SuperCap_flag_from_user = SUPER_USER_CLOSE; // 默认关闭超电
    }
    switch (rc_data[TEMP].rc.switch_right) {
        case RC_SW_MID:
            rc_mode[CHASSIS_FOLLOW] = 1;
            rc_mode[CHASSIS_FREE]   = 0;
            break;
        case RC_SW_DOWN:
            rc_mode[CHASSIS_FOLLOW] = 0;
            rc_mode[CHASSIS_FREE]   = 0;
            break;
        case RC_SW_UP:
            rc_mode[CHASSIS_FREE]       = 1;
            rc_mode[CHASSIS_FOLLOW]     = 0;
            gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
            break;
        default:
            rc_mode[CHASSIS_FOLLOW] = 0;
            rc_mode[CHASSIS_FREE]   = 0;
            break;
    }

    switch (rc_data[TEMP].rc.switch_left) {
        case RC_SW_MID:
            if (rc_data[TEMP].rc.switch_right == RC_SW_MID) {
                // 摩擦轮
                if (rc_mode[SHOOT_FRICTION] == 0 && shoot_cmd_send.friction_mode == FRICTION_OFF) {
                    rc_mode[SHOOT_FRICTION] = 1;
                }
                shoot_cmd_send.load_mode = LOAD_STOP;
            }
            if (shoot_cmd_send.friction_mode == FRICTION_ON) {
                rc_mode[SHOOT_FRICTION] = 0;
            }
            if (rc_mode[CHASSIS_FOLLOW] == 1) {
                chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
            } else if (rc_mode[CHASSIS_FREE] == 1) {
                chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
            } else {
                chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
            }
            break;
        case RC_SW_UP:
            if (rc_mode[SHOOT_FRICTION] == 1) {
                shoot_cmd_send.friction_mode = FRICTION_ON;

            } else {
                shoot_cmd_send.friction_mode = FRICTION_OFF;
            }
            break;
        case RC_SW_DOWN:
            if (rc_data[TEMP].rc.dial < -400) {
                shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
            } else {
                shoot_cmd_send.load_mode = LOAD_1_BULLET;
            }
            if (rc_mode[CHASSIS_FREE] == 0 && rc_mode[CHASSIS_FOLLOW] == 0) {
                chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
            }
            if (rc_mode[CHASSIS_FREE] == 1 && rc_mode[CHASSIS_FOLLOW] == 0) {
                chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
            }
            break;
        default:
            break;
    }
    if (rc_data[TEMP].rc.switch_left == RC_SW_MID && rc_data[TEMP].rc.switch_right == RC_SW_UP && rc_data[TEMP].rc.dial < -400) {
        chassis_cmd_send.changeL = -2;
    } else if (rc_data[TEMP].rc.switch_left == RC_SW_MID && rc_data[TEMP].rc.switch_right == RC_SW_UP) {
        chassis_cmd_send.changeL = 2;
    } else {
        if (rc_data[TEMP].rc.dial < -200) {
            chassis_cmd_send.changeL = 1;
        } else if (rc_data[TEMP].rc.dial > 200) {
            chassis_cmd_send.changeL = -1;
        } else {
            chassis_cmd_send.changeL = 0;
        }
    } // 左下右上，切拨轮

    // 底盘参数
    chassis_cmd_send.vx = (float)rc_data[TEMP].rc.rocker_r1; // 水平方向
    // chassis_cmd_send.vy = (float)rc_data[TEMP].rc.rocker_r1;  // 竖直方向
    chassis_cmd_send.wz = -(float)rc_data[TEMP].rc.rocker_r_; // 旋转方向
    yaw_control -= YAW_K * (float)rc_data[TEMP].rc.rocker_l_;
    pitch_control -= PITCH_K * (float)rc_data[TEMP].rc.rocker_l1;
    if (rc_data[TEMP].rc.switch_left == RC_SW_UP && rc_data[TEMP].rc.switch_right == RC_SW_UP) {
        shoot_cmd_send.friction_mode = FRICTION_ON;
        shoot_cmd_send.shoot_mode    = SHOOT_ON;
    }
    if (rc_data[TEMP].rc.switch_left == RC_SW_UP && rc_data[TEMP].rc.switch_right == RC_SW_UP && master_instance->host_cmd.mod) { // if (rc_data[TEMP].rc.switch_left == RC_SW_UP && rc_data[TEMP].rc.switch_right == RC_SW_UP && master_instance->host_cmd.nsec) {
        yaw_control                  = master_instance->host_cmd.yaw;
        pitch_control                = master_instance->host_cmd.pitch;
        shoot_cmd_send.friction_mode = FRICTION_ON;
        shoot_cmd_send.shoot_mode    = SHOOT_ON;
        if (master_instance->host_cmd.mod) {
            gimbal_cmd_send.gimbal_mode = GIMBAL_VISION_MODE;
        } else {
            gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
        }
        if (master_instance->host_cmd.mod == 2 &&
            (sqrt((master_instance->host_cmd.yaw - gimbal_fetch_data.gimbal_imu_data->Yaw) * (master_instance->host_cmd.yaw - gimbal_fetch_data.gimbal_imu_data->Yaw) + (master_instance->host_cmd.pitch - gimbal_fetch_data.gimbal_imu_data->Roll) * (master_instance->host_cmd.pitch - gimbal_fetch_data.gimbal_imu_data->Roll)) < 0.007f)) // if (master_instance->host_cmd.shootmod == 1)
            shoot_cmd_send.load_mode = LOAD_1_BULLET;
        else {

            shoot_cmd_send.load_mode = LOAD_STOP;
        }
        last_shoot_count = shoot_fetch_data.shoot_count;
    }

    if (chassis_upload_rx_ctx.upload_dst->standup_flag) {
        yaw_control = gimbal_fetch_data.gimbal_imu_data->Yaw - gimbal_fetch_data.yaw_motor_single_round_angle * DEGREE_2_RAD + 320.0f * DEGREE_2_RAD;
    }
    HeatControl();
    YawControlProcess();
    gimbal_cmd_send.yaw   = yaw_control;
    gimbal_cmd_send.pitch = pitch_control;
    // 云台软件限位
    PitchAngleLimit(); // PITCH限位
}

ramp_t fb_ramp;
ramp_t lr_ramp;
ramp_t slow_ramp;

/**
 * @brief 键盘设定速度
 *
 */
static void ChassisSet()
{
    static float vx_target = 0.0f;
    static float vx_output = 0.0f;
    const float vx_max     = 660.0f;
    if (chassis_cmd_send.chassis_mode == CHASSIS_ROTATE) {
        // vx_target = 0.0f;
    } else {
        if (rc_data[TEMP].key[KEY_PRESS].w && !rc_data[TEMP].key[KEY_PRESS].s) {
            vx_target = vx_max;
        } else if (rc_data[TEMP].key[KEY_PRESS].s && !rc_data[TEMP].key[KEY_PRESS].w) {
            vx_target = -vx_max;
        } else {
            vx_target = 0.0f;
        }

        // 低通滤波缓启动:输出平滑逼近目标速度
        vx_output += CHASSIS_VX_LPF_ALPHA * (vx_target - vx_output);

        // 避免目标接近零时长期残留极小值
        if (vx_output < 0.01f && vx_output > -0.01f) {
            vx_output = 0.0f;
        }
    }
    chassis_cmd_send.vx = vx_output;
}

static uint8_t mouse_key_mode_active;
static uint8_t mouse_key_manual_aim_need_sync = 1;
static uint8_t last_mouse_key_auto_aim_active;

static uint8_t MouseKeyAutoAimActive()
{
    return (uint8_t)(rc_data[TEMP].mouse.press_r && master_instance->host_cmd.mod);
}

static void SyncMouseKeyAimReference(void)
{
    yaw_control   = gimbal_fetch_data.gimbal_imu_data->Yaw;
    pitch_control = gimbal_fetch_data.gimbal_imu_data->Roll;
}

static void UpdateMouseKeyGimbalMode()
{
    if (MouseKeyAutoAimActive()) {
        gimbal_cmd_send.gimbal_mode = GIMBAL_VISION_MODE;
        // chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
    } else {
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }
}

/**
 * @brief 鼠标移动云台
 *
 */
static void GimbalSet()
{

    if (rc_data[TEMP].mouse.x > 5.0f) rc_data[TEMP].mouse.x = 5.0f;
    if (rc_data[TEMP].mouse.x < -5.0f) rc_data[TEMP].mouse.x = -5.0f;
    yaw_control -= (float)rc_data[TEMP].mouse.x / 2375.0f;
    pitch_control -= (float)rc_data[TEMP].mouse.y / 3800.0f;
    if (MouseKeyAutoAimActive()) {
        yaw_control                  = master_instance->host_cmd.yaw;
        pitch_control                = master_instance->host_cmd.pitch;
        shoot_cmd_send.friction_mode = FRICTION_ON;
        shoot_cmd_send.shoot_mode    = SHOOT_ON;
    }

    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_X] % 2) {
        case 1:
            if (chassis_upload_rx_ctx.upload_dst->standup_flag) {
                yaw_control = gimbal_fetch_data.gimbal_imu_data->Yaw - gimbal_fetch_data.yaw_motor_single_round_angle * DEGREE_2_RAD + 320.0f * DEGREE_2_RAD;
            }
            break;
        case 0:
            break;
    }

    YawControlProcess();
    gimbal_cmd_send.yaw   = yaw_control;
    gimbal_cmd_send.pitch = pitch_control;
    // 云台软件限位
    PitchAngleLimit(); // PITCH限位
}

/**
 * @brief 键鼠设定机器人发射模式
 *
 */
static void ShootSet()
{
    shoot_cmd_send.shoot_mode = SHOOT_ON;
    shoot_cmd_send.shoot_rate = 10; // 射频默认30Hz

    // 仅在摩擦轮开启时有效
    if (shoot_cmd_send.friction_mode == FRICTION_ON) {
        // 打弹，单击左键单发，长按连发
        if (rc_data[TEMP].mouse.press_l) {
            shoot_cmd_send.load_mode = LOAD_1_BULLET;
        }

        else {
            shoot_cmd_send.load_mode = LOAD_STOP;
        }
        HeatControl();
    } else {
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
    if (MouseKeyAutoAimActive()) {
        shoot_cmd_send.friction_mode = FRICTION_ON;
        if (master_instance->host_cmd.mod == 2 &&
            (sqrt((master_instance->host_cmd.yaw - gimbal_fetch_data.gimbal_imu_data->Yaw) * (master_instance->host_cmd.yaw - gimbal_fetch_data.gimbal_imu_data->Yaw) + (master_instance->host_cmd.pitch - gimbal_fetch_data.gimbal_imu_data->Roll) * (master_instance->host_cmd.pitch - gimbal_fetch_data.gimbal_imu_data->Roll)) < 0.007f)) // if (master_instance->host_cmd.shootmod == 1)
            shoot_cmd_send.load_mode = LOAD_1_BULLET;
        else {
            if ((shoot_fetch_data.shoot_count - last_shoot_count) > 0) {
                shoot_cmd_send.load_mode = LOAD_STOP;
            }
        }
        last_shoot_count = shoot_fetch_data.shoot_count;
    }
}
/**
 * @brief 键盘处理模式标志位
 *
 */

static void KeyGetMode()
{
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_C] % 2) {
        case 1:
            gimbal_cmd_send.gimbal_mode   = GIMBAL_GYRO_MODE;
            chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
            break;

        case 0:
            chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
            gimbal_cmd_send.gimbal_mode   = GIMBAL_GYRO_MODE;
            break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_V] % 2) {
        case 1:
            if (shoot_cmd_send.friction_mode != FRICTION_ON)
                shoot_cmd_send.friction_mode = FRICTION_ON;
            break;
        case 0:
            shoot_cmd_send.friction_mode = FRICTION_OFF;
            shoot_cmd_send.load_mode     = LOAD_STOP;
            break;
    }
    if (chassis_upload_rx_ctx.upload_dst->standup_flag) {
        // chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
    } else {
        switch (rc_data[TEMP].key_count[KEY_PRESS][Key_R] % 2) {
            case 1:

                chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
                gimbal_cmd_send.gimbal_mode   = GIMBAL_GYRO_MODE;
                break;
            case 0:

                gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
                break;
        }
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_Q] % 2) {
        case 0:
            if (rc_data[TEMP].key[KEY_PRESS_WITH_CTRL].x) {
                chassis_cmd_send.changeL = 1;
            } else if (rc_data[TEMP].key[KEY_PRESS_WITH_CTRL].c) {
                chassis_cmd_send.changeL = -1;
            } else if (rc_data[TEMP].key[KEY_PRESS].z) {
                chassis_cmd_send.changeL = 3;
            } else {
                chassis_cmd_send.changeL = 0;
            }
            break;
        case 1:
            chassis_cmd_send.changeL = 2;
            break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_B] % 2) {
        case 1:
            chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
            break;
        case 0:
            break;
    }
}

/**
 * @brief 机器人复位函数，按下Ctrl+Shift+r
 *
 *
 */
static void RobotReset()
{
    if (rc_data[TEMP].key[KEY_PRESS].shift && rc_data[TEMP].key[KEY_PRESS].ctrl && rc_data[TEMP].key[KEY_PRESS].r) {
        osDelay(1000);
        __set_FAULTMASK(1);
        NVIC_SystemReset(); // 软件复位
    }
}

/**
 * @brief 输入为键鼠时模式和控制量设置
 *
 */
static void MouseKeySet()
{
    ChassisSet();
    GimbalSet();
    ShootSet();
    KeyGetMode();
    HeatControl();
    UpdateMouseKeyGimbalMode();
    PitchAngleLimit();
    RobotReset(); // 机器人复位处理
}

/* 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率) */
// Limit chassis CAN transmission to 400 Hz.
static void ChassisCanTransmit400Hz(void)
{
    static uint32_t chassis_can_tx_time;
    static float chassis_can_tx_accum_ms;
    float delta_ms = 1000.0f * DWT_GetDeltaT(&chassis_can_tx_time);

    chassis_can_tx_accum_ms += delta_ms;
    if (chassis_can_tx_accum_ms < CHASSIS_CAN_TX_PERIOD_MS) {
        return;
    }

    chassis_can_tx_accum_ms -= CHASSIS_CAN_TX_PERIOD_MS;

    Chassis_Ctrl_Cmd_CAN_s tx_data;
    ChassisCanPackCtrl(&tx_data, &chassis_cmd_send);
    memcpy(chassis_can->tx_buff, &tx_data, sizeof(tx_data));
    CANTransmit(chassis_can, 0.01f);
}

void RobotCMDTask()
{
    // Ozone 拨弹盘调试模式: 只允许拨弹盘动作,其余执行机构全部保持停机
    if (test) {
        chassis_cmd_send.vx           = 0.0f;
        chassis_cmd_send.vy           = 0.0f;
        chassis_cmd_send.wz           = 0.0f;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        gimbal_cmd_send.gimbal_mode   = GIMBAL_ZERO_FORCE;
        shoot_cmd_send.shoot_mode     = SHOOT_OFF;
        shoot_cmd_send.load_mode      = LOAD_STOP;
        shoot_cmd_send.friction_mode  = FRICTION_OFF;
        ChassisCanTransmit400Hz();
        PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
        PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);
        return;
    }

    if (RemoteControlIsOnline() && rc_dbus_data != NULL) {
        rc_data = rc_dbus_data;
    } else if (VTMRemoteControlIsOnline() && rc_vision_data != NULL) {
        rc_data = rc_vision_data;
    } else {
        rc_data = rc_dbus_data;
    }

    DeterminRobotID();
    // 从其他应用获取回传数据
#ifdef GIMBAL_BOARD
    chassis_fetch_data = *(Chassis_Upload_Data_s *)CANCommGet(cmd_can_comm);
#endif // GIMBAL_BOARD
    SubGetMessage(shoot_feed_sub, &shoot_fetch_data);
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);
    // SubGetMessage(ui_feed_sub, &ui_fetch_data);

    // 云台反馈未就绪时，不解引用 gimbal_imu_data，直接进入安全模式并下发停机指令
    if (gimbal_fetch_data.gimbal_imu_data == NULL) {
        EmergencyHandler();
        ChassisCanTransmit400Hz();
        PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
        PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);
        return;
    }

    // 根据gimbal的反馈值计算云台和底盘正方向的夹角,不需要传参,通过static私有变量完成
    CalcOffsetAngle();
    // 根据遥控器左侧开关,确定当前使用的控制模式为遥控器调试还是键鼠
    if (switch_is_up(rc_data[TEMP].rc.switch_left) && (switch_is_down(rc_data[TEMP].rc.switch_right))) // 遥控器拨杆右[下]左[上],键鼠控制
        MouseKeySet();
    else if ((switch_is_down(rc_data[TEMP].rc.switch_left) && switch_is_down(rc_data[TEMP].rc.switch_right))) { // else if (RC_LOST || (switch_is_down(rc_data[TEMP].rc.switch_left) && switch_is_down(rc_data[TEMP].rc.switch_right))) {
        EmergencyHandler();                                                                                     // 调试/疯车时急停
    } else {
        RemoteControlSet();
    }

    // // 设置视觉发送数据,还需增加加速度和角速度数据
    master_instance->device_state.mode        = 1.0f;
    master_instance->device_state.yaw_rad     = gimbal_fetch_data.gimbal_imu_data->Yaw;
    master_instance->device_state.yaw_gyro    = gimbal_fetch_data.gimbal_imu_data->Gyro[2];
    master_instance->device_state.pitch_rad   = gimbal_fetch_data.gimbal_imu_data->Roll;
    master_instance->device_state.pitch_gyro  = gimbal_fetch_data.gimbal_imu_data->Gyro[1];
    master_instance->device_state.shoot_count = (uint16_t)(shoot_fetch_data.shoot_count);
    master_instance->device_state.shoot_rate  = chassis_upload_rx_ctx.upload_dst->bullet_speed;
    memcpy(master_instance->device_state.q, gimbal_fetch_data.gimbal_imu_data->q, sizeof(float) * 4);
    gimbal_cmd_send.yaw_acc_feedforward  = master_instance->host_cmd.yaw_acc;
    gimbal_cmd_send.yaw_gyro_feedforward = master_instance->host_cmd.yaw_gyro;
    gimbal_cmd_send.for_pitchaccel       = master_instance->host_cmd.pitch_acc;
    gimbal_cmd_send.for_pitchgryo        = master_instance->host_cmd.pitch_gyro;

    // master_instance->device_state.enemy_color = 1;
    // master_instance->device_state.yaw         = gimbal_fetch_data.gimbal_imu_data->Yaw * DEGREE_2_RAD;
    // master_instance->device_state.pitch       = gimbal_fetch_data.gimbal_imu_data->Roll;
    mastersend();
    // 推送消息,双板通信,视觉通信等
    // 其他应用所需的控制数据在remotecontrolsetmode和mousekeysetmode中完成设置
    // chassis
    // chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
    ChassisCanTransmit400Hz();
    // shoot
    shoot_cmd_send.shooter_heat_cooling_rate = chassis_upload_rx_ctx.upload_dst->shooter_id1_17mm_cooling_rate;
    shoot_cmd_send.shooter_referee_heat      = chassis_upload_rx_ctx.upload_dst->shooter_17mm_heat0;
    shoot_cmd_send.shooter_cooling_limit     = chassis_upload_rx_ctx.upload_dst->shooter_id1_17mm_cooling_limit;
    shoot_cmd_send.bullet_speed              = (float)chassis_upload_rx_ctx.upload_dst->bullet_speed;
    PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);
}
