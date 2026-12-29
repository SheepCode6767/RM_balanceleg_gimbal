#include "shoot.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "message_center.h"
#include "tool.h"
#include <math.h>
#include <string.h>

#define SINGLE_INTERVAL_MS  150u
#define BLOCK_CONFIRM_MS    200u
#define REVERSE_MAX_MS      300u
#define LOADER_TIMEOUT_MS   600u
#define FEEDBACK_TIMEOUT_MS 10u

typedef enum {
    LOAD_UNINIT,
    LOAD_REINIT,
    LOAD_INFRARED_INIT,
} loader_state_e;

static DJIMotorInstance *friction_l, *friction_r, *loader;
static ramp_t fric_on_ramp;
static ramp_t fric_off_ramp;

static Publisher_t *shoot_pub;
static Subscriber_t *shoot_sub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv;         // 来自cmd的发射控制信息
static Shoot_Upload_Data_s shoot_feedback_data; // 回传给cmd的发射反馈信息
static GPIO_PinState infraredSensor, lastInfraredSensor;

void ShootInit(void)
{
    // CubeMX 将 PE11 配为 TIM1_CH2，板级初始化完成后改作红外输入
    __HAL_RCC_GPIOE_CLK_ENABLE();
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin              = GPIO_PIN_11;
    GPIO_InitStruct.Mode             = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull             = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);
    lastInfraredSensor = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_11);

    // 左右摩擦轮
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = &hcan1,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp            = 1.0f,
                .Ki            = 0,
                .Kd            = 0,
                .Improve       = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut        = 9000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type       = SPEED_LOOP,
            .close_loop_type       = SPEED_LOOP,
        },
        .motor_type = M3508,
    };
    friction_config.can_init_config.tx_id                             = 3;
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    friction_l                                                        = DJIMotorInit(&friction_config);

    friction_config.can_init_config.tx_id                             = 4;
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    friction_r                                                        = DJIMotorInit(&friction_config);

    // 拨盘电机
    Motor_Init_Config_s loader_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id      = 3,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp            = 120.0f,
                .Ki            = 0,
                .Kd            = 3.0f,
                .Improve       = PID_Integral_Limit,
                .IntegralLimit = 5000,
                .MaxOut        = 150000,
            },
            .speed_PID = {
                .Kp            = 1.0f,
                .Ki            = 0,
                .Kd            = 0,
                .Improve       = PID_Integral_Limit,
                .IntegralLimit = 3000,
                .MaxOut        = 10000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type       = ANGLE_LOOP,
            .close_loop_type       = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag    = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = M2006,
    };
    loader = DJIMotorInit(&loader_config);

    ramp_init(&fric_on_ramp, 300);
    ramp_init(&fric_off_ramp, 300);
    shoot_feedback_data.shooter_heat_control = 25;
    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
}

static uint32_t block_start_ms, reverse_start_ms;
static int16_t current_record[5];
static uint8_t blocked, reversing, feed_pending;
static float reverse_target;
static loader_mode_e last_load_mode = LOAD_STOP;

// 拨盘堵转检测，退弹目标只在进入反转时计算一次
static void Load_Reverse(uint32_t now, float angle)
{
    static uint8_t current_index;
    int32_t sum = 0;

    if (reversing)
        return;

    uint8_t manual_reverse = shoot_cmd_recv.load_mode == LOAD_REVERSE && last_load_mode != LOAD_REVERSE;
    if (!manual_reverse) {
        current_record[current_index] = loader->measure.real_current;
        current_index                 = (current_index + 1) % 5;
        for (uint8_t i = 0; i < 5; ++i)
            sum += current_record[i];

        if (!feed_pending || sum <= 5 * 7000) {
            blocked = 0;
            return;
        }
        if (!blocked) {
            block_start_ms = now;
            blocked        = 1;
        }
        if (now - block_start_ms < BLOCK_CONFIRM_MS)
            return;
    }

    reversing        = 1;
    reverse_start_ms = now;
    reverse_target   = angle - LOADER_ANGLE_PER_BULLET;
}

static float fric_speed        = 0.0f;
static float target_fric_speed = 37000.0f;
static loader_state_e loader_state = LOAD_UNINIT;
static float loader_initial_offset;
static float loader_pitch_offset;
static float loader_offset;
static int32_t load_count; // 当前基准下的分度数，重新标定时归零
static uint32_t load_time_ms;

static void BulletSpeedStabilizer(void)
{
    static float last_bullet_speed;
    float bullet_speed = shoot_cmd_recv.bullet_speed;

    if (!isfinite(bullet_speed) || bullet_speed <= 10.0f || bullet_speed == last_bullet_speed)
        return;

    last_bullet_speed = bullet_speed;
    if (bullet_speed > 24.0f) {
        target_fric_speed -= 10.0f;
    } else if (bullet_speed < 20.0f) {
        target_fric_speed += 10.0f;
    }
    LIMIT_MIN_MAX(target_fric_speed, 35000.0f, 39000.0f);
}

/* 机器人发射机构控制核心任务 */
void ShootTask(void)
{
    static uint32_t last_ms, last_feed_cnt, last_feedback_ms;
    static uint8_t loader_online;
    uint32_t now = HAL_GetTick();
    SubGetMessage(shoot_sub, &shoot_cmd_recv);

    // 在同一任务中累计和冷却，避免定时器中断与新目标同时写入热量
    float cooled = shoot_cmd_recv.shooter_heat_cooling_rate * ((now - last_ms) * 0.001f);
    last_ms = now;
    shoot_feedback_data.shooter_local_heat = fmaxf(0.0f, shoot_feedback_data.shooter_local_heat - cooled);
    if (shoot_cmd_recv.shooter_referee_heat >= shoot_cmd_recv.shooter_cooling_limit + 15) {
        shoot_feedback_data.shooter_local_heat = fmaxf(shoot_feedback_data.shooter_local_heat, shoot_cmd_recv.shooter_referee_heat);
    }

    // 摩擦轮启停及弹速反馈
    if (shoot_cmd_recv.shoot_mode != SHOOT_ON) {
        DJIMotorStop(friction_l);
        DJIMotorStop(friction_r);
        fric_speed = 0.0f;
        ramp_init(&fric_on_ramp, 300);
        ramp_init(&fric_off_ramp, 300);
    } else if (shoot_cmd_recv.friction_mode == FRICTION_ON) {
        BulletSpeedStabilizer();
        fric_speed += (target_fric_speed - fric_speed) * ramp_calc(&fric_on_ramp);
        ramp_init(&fric_off_ramp, 300);
    } else {
        fric_speed -= fric_speed * ramp_calc(&fric_off_ramp);
        ramp_init(&fric_on_ramp, 300);
    }
    DJIMotorSetRef(friction_l, fric_speed);
    DJIMotorSetRef(friction_r, fric_speed);
    if (shoot_cmd_recv.shoot_mode == SHOOT_ON) {
        DJIMotorEnable(friction_l);
        DJIMotorEnable(friction_r);
    }

    // feed_cnt 在 CAN 接收时更新，编码器读数为零也是有效位置
    infraredSensor = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_11);
    uint32_t feed_cnt = loader->feed_cnt;
    if (feed_cnt != last_feed_cnt) {
        last_feed_cnt    = feed_cnt;
        last_feedback_ms = now;
        loader_online    = 1;
    }
    if (now - last_feedback_ms > FEEDBACK_TIMEOUT_MS)
        loader_online = 0;

    float angle = loader->measure.total_angle;
    if (!loader_online || shoot_cmd_recv.shoot_mode != SHOOT_ON || shoot_cmd_recv.friction_mode != FRICTION_ON) {
        DJIMotorStop(loader);
        DJIMotorSetRef(loader, angle);
        loader_state = LOAD_UNINIT;
    } else {
        // 编码器建立临时基准，首次红外上升沿重新校准
        uint8_t rising = infraredSensor && !lastInfraredSensor;
        if (loader_state == LOAD_UNINIT || (loader_state == LOAD_REINIT && !reversing && rising)) {
            loader_initial_offset = angle;
            loader_state          = rising ? LOAD_INFRARED_INIT : LOAD_REINIT;
            load_count            = 0;
            feed_pending          = 0;
            reversing             = 0;
            blocked               = 0;
            memset(current_record, 0, sizeof(current_record));
        }

        float target          = loader_initial_offset + load_count * LOADER_ANGLE_PER_BULLET + loader_offset + loader_pitch_offset;
        const float tolerance = LOADER_ANGLE_PER_BULLET * 0.05f;
        if (feed_pending && fabsf(target - angle) <= tolerance)
            feed_pending = 0;

        Load_Reverse(now, angle);
        loader_mode_e mode     = reversing ? LOAD_REVERSE : shoot_cmd_recv.load_mode;
        uint8_t advance        = 0;
        uint8_t reset_position = 0;
        if (reversing) {
            reset_position = now - reverse_start_ms >= REVERSE_MAX_MS || loader->measure.real_current < -2000 ||
                             angle <= reverse_target + tolerance;
        } else if (feed_pending && now - load_time_ms >= LOADER_TIMEOUT_MS) {
            reset_position = 1;
        }

        if (reset_position) {
            loader_initial_offset = angle;
            load_count            = 0;
            feed_pending          = 0;
            reversing             = 0;
            blocked               = 0;
            memset(current_record, 0, sizeof(current_record));
        } else {
            switch (mode) {
                case LOAD_STOP:
                    // 保持当前分度目标
                    break;
                case LOAD_1_BULLET:
                    if (last_load_mode == LOAD_STOP && !feed_pending &&
                        (!shoot_feedback_data.shoot_count || now - load_time_ms >= SINGLE_INTERVAL_MS))
                        advance = 1;
                    break;
                case LOAD_BURSTFIRE:
                    if (isfinite(shoot_cmd_recv.shoot_rate) && shoot_cmd_recv.shoot_rate > 0.0f &&
                        (!shoot_feedback_data.shoot_count || now - load_time_ms >= 1000.0f / shoot_cmd_recv.shoot_rate) &&
                        target - angle < LOADER_ANGLE_PER_BULLET)
                        advance = 1;
                    break;
                case LOAD_REVERSE:
                    if (reversing)
                        target = reverse_target;
                    break;
                default:
                    break;
            }
        }

        // 仅新增正向分度时记账，红外校准和退弹不改变累计目标数
        if (advance) {
            load_count++;
            shoot_feedback_data.shoot_count++;
            shoot_feedback_data.shooter_local_heat += SHOOT_ONE_BULLET_HEAT;
            load_time_ms = now;
            feed_pending = 1;
        }
        if (advance || reset_position)
            target = loader_initial_offset + load_count * LOADER_ANGLE_PER_BULLET + loader_offset + loader_pitch_offset;
        DJIMotorSetRef(loader, target);
        DJIMotorEnable(loader);
    }
    lastInfraredSensor = infraredSensor;
    last_load_mode     = shoot_cmd_recv.load_mode;

    PubPushMessage(shoot_pub, &shoot_feedback_data);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM14) {
        HAL_IncTick();
    }
}
