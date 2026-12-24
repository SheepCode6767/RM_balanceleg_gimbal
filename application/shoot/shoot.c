#include "shoot.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include "tool.h"
#include "referee_UI.h"

/* 对于双发射机构的机器人,将下面的数据封装成结构体即可,生成两份shoot应用实例 */
static DJIMotorInstance *friction_l, *friction_r; //
static DJIMotorInstance *loader;                  // 拨盘电机
static Publisher_t *shoot_pub;
static Subscriber_t *shoot_sub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv;         // 来自cmd的发射控制信息
static Shoot_Upload_Data_s shoot_feedback_data; // 发送给cmd的发射控制信息

#define LOADER_FIRE_SPEED_REF               (10.0f * 360.0f * REDUCTION_RATIO_LOADER / 8.0f)
#define LOADER_REVERSE_SPEED_REF            (-20000.0f)
#define SINGLE_BULLET_DEAD_TIME_MS          1.0f
#define SINGLE_BULLET_FEED_ANGLE_DEG        (360.0f * REDUCTION_RATIO_LOADER / 8.0f)
#define SINGLE_BULLET_TIMEOUT_MS            600.0f
#define SINGLE_BULLET_REFIRE_CHECK_DELAY_MS 0.0f
#define BLOCK_CURRENT_THRESHOLD             7000.0f
#define BLOCK_CONFIRM_COUNT                 12.0f
#define REVERSE_CURRENT_THRESHOLD           (-2000.0f)
#define REVERSE_TIME_MAX                    200.0f
#define FRICTION_SPEED_REF_28MPS            42500.0f
#define TARGET_BULLET_SPEED_MPS             22.7f
#define FRICTION_SPEED_REF                  (FRICTION_SPEED_REF_28MPS * TARGET_BULLET_SPEED_MPS / 28.0f)
#define BULLET_DROP_DERIV_THRESHOLD         (-180.0f)
#define BULLET_RECOVER_DERIV_THRESHOLD      35.0f
#define TEST_LOADER_SPEED_DEFAULT           1800.0f

volatile uint8_t test              = 0; // 0:正常模式, 1:仅拨弹盘测试模式
volatile float test_loader_speed   = TEST_LOADER_SPEED_DEFAULT;
volatile uint8_t test_loader_bus   = 0; // 0:自动, 1:CAN2, 2:CAN1
volatile test_status_t test_status;
volatile float test_debug[TEST_DBG_COUNT];

// dwt定时,计算冷却用
static float hibernate_time = 0, dead_time = 0;

float d_watch;
void ShootInit()
{
    // 左摩擦轮
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = &hcan1,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp            = 1,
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

            .outer_loop_type    = SPEED_LOOP,
            .close_loop_type    = SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
        },
        .motor_type = M3508};
    friction_config.can_init_config.tx_id                             = 3; // 左摩擦轮,改txid和方向就行
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;

    friction_l = DJIMotorInit(&friction_config);

    friction_config.can_init_config.tx_id                             = 4; // 右摩擦轮,改txid和方向就行
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    friction_r                                                        = DJIMotorInit(&friction_config);

    // 拨盘电机
    Motor_Init_Config_s loader_config =
        {
            .can_init_config = {
                .can_handle = &hcan2,
                .tx_id      = 3,
            },
            .controller_param_init_config = {
                .speed_PID = {
                    .Kp            = 4, // 10
                    .Ki            = 0, // 1
                    .Kd            = 0,
                    .Improve       = PID_Integral_Limit,
                    .IntegralLimit = 5000,
                    .MaxOut        = 8000,
                },
            },
            .controller_setting_init_config = {
                .angle_feedback_source = MOTOR_FEED,
                .speed_feedback_source = MOTOR_FEED,
                .outer_loop_type       = SPEED_LOOP, // 初始化成SPEED_LOOP,让拨盘停在原地,防止拨盘上电时乱转
                .close_loop_type       = SPEED_LOOP,
                .motor_reverse_flag    = MOTOR_DIRECTION_NORMAL, // 注意方向设置为拨盘的拨出的击发方向
            },
            .motor_type = M2006 // 英雄使用m3508
        };
    loader = DJIMotorInit(&loader_config);

    shoot_cmd_recv.shoot_mode = SHOOT_ON; // 初始化后摩擦轮进入准备模式,也可将右拨杆拨至上一次来手动开启

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));

    DJIMotorStop(friction_l);
    DJIMotorStop(friction_r);
}

float Block_Time;        // 堵转时间
float Reverse_Time;      // 反转时间
float current_record[6]; // 第五个为最近的射速 第六个为平均射速
float Block_Status;      // 拨弹盘状态
/**
 * @brief 堵转，弹速检测
 *
 */
static void Load_Reverse()
{
    // 获取拨弹盘转速
    current_record[0] = current_record[1];
    current_record[1] = current_record[2];
    current_record[2] = current_record[3];
    current_record[3] = current_record[4];
    current_record[4] = loader->measure.real_current; // 第五个为最近的拨弹盘電流
    current_record[5] = (current_record[0] + current_record[1] + current_record[2] + current_record[3] + current_record[4]) / 5.0;

    if (current_record[5] > BLOCK_CURRENT_THRESHOLD) {
        Block_Time++;
    } else if (Block_Time > 0) {
        Block_Time--;
    }

    // 反转
    if (Reverse_Time >= 1) {
        shoot_cmd_recv.load_mode = LOAD_REVERSE;
        Reverse_Time++;

        // 反转时间
        if (Reverse_Time >= REVERSE_TIME_MAX) {
            Reverse_Time = 0;
            Block_Time   = 0;
        }
    }

    // 电流较大恢复正转
    if (loader->measure.real_current < REVERSE_CURRENT_THRESHOLD) {
        Reverse_Time = 0;
        Block_Time   = 0;
    }

    else {
        // 堵转时间5*发射任务周期（5ms）= 25ms
        if (Block_Time > BLOCK_CONFIRM_COUNT) {
            Reverse_Time = 1;
        }
    }
}
static int one_bullet;
static uint8_t single_bullet_empty_latched;

float shoot_fire_interval_ms;   // 相邻两次确认出弹的间隔
float single_bullet_elapsed_ms; // 当前单发从起转到结束/判空的耗时
static float last_fire_time_ms;
static float one_bullet_start_time_ms;
static float one_bullet_start_angle;
static float single_bullet_refire_check_time_ms;
static uint8_t single_bullet_waiting_refire_check;

int heat_control    = 25; // 热量控制
float local_heat    = 0;  // 本地热量
int One_bullet_heat = 10; // 打一发消耗热量
int32_t shoot_count;      // 已发弹量
// 热量控制算法
static void Shoot_Fric_data_process(void)
{
    /*----------------------------------变量常量------------------------------------------*/
    static bool bullet_waiting_confirm = false; // 等待比较器确认
    float data;                                 // 获取摩擦轮平均转速
    float friction_l_speed = friction_l->measure.speed_aps;
    float friction_r_speed = friction_r->measure.speed_aps;
    static uint16_t data_histroy[MAX_HISTROY]; // 做循环队列
    static uint8_t head = 0, rear = 0;         // 队列下标
    float moving_average[2];                   // 移动平均滤波
    uint8_t data_num;                          // 循环队列元素个数
    float derivative;                          // 微分
    /*-----------------------------------逻辑控制-----------------------------------------*/
    if (shoot_cmd_recv.friction_mode != FRICTION_ON ||
        (!one_bullet && shoot_cmd_recv.load_mode != LOAD_1_BULLET && shoot_cmd_recv.load_mode != LOAD_BURSTFIRE) ||
        loader->motor_controller.pid_ref <= 0.0f) {
        bullet_waiting_confirm = false;
        return;
    }

    if (friction_l_speed < 0.0f) {
        friction_l_speed = -friction_l_speed;
    }
    if (friction_r_speed < 0.0f) {
        friction_r_speed = -friction_r_speed;
    }
    data = (friction_l_speed + friction_r_speed) * 0.5f;
    /*入队*/
    data_histroy[head] = data;
    head++;
    head %= MAX_HISTROY;
    /*判断队列数据量*/
    data_num = (head - rear + MAX_HISTROY) % MAX_HISTROY;
    if (data_num >= Fliter_windowSize + 1) // 队列数据量满足要求
    {
        moving_average[0] = 0;
        moving_average[1] = 0;
        /*同时计算两个滤波*/
        for (uint8_t i = rear, j = rear + 1, index = rear; index < rear + Fliter_windowSize; i++, j++, index++) {
            i %= MAX_HISTROY;
            j %= MAX_HISTROY;
            moving_average[0] += data_histroy[i];
            moving_average[1] += data_histroy[j];
        }
        moving_average[0] /= Fliter_windowSize;
        moving_average[1] /= Fliter_windowSize;
        /*滤波求导*/
        derivative = moving_average[1] - moving_average[0];
        d_watch    = derivative;
        /*导数比较*/
        if (derivative < BULLET_DROP_DERIV_THRESHOLD) {
            bullet_waiting_confirm = true;
        } else if (derivative > BULLET_RECOVER_DERIV_THRESHOLD) {
            if (bullet_waiting_confirm == true) {
                shoot_fire_interval_ms = DWT_GetTimeline_ms() - last_fire_time_ms;
                last_fire_time_ms      = DWT_GetTimeline_ms();
                local_heat += One_bullet_heat; // 确认打出
                shoot_count++;
                bullet_waiting_confirm = false;
            }
        }
        rear++;
        rear %= MAX_HISTROY;
    }
}

static ramp_t fric_on_ramp;
static ramp_t fric_off_ramp;
float fric_speed = 0; // 摩擦轮转速参考值

static void ClearOneBulletState(void)
{
    one_bullet               = 0;
    single_bullet_elapsed_ms = 0.0f;
}

static void ResetSingleBulletEmptyLatch(void)
{
    single_bullet_empty_latched = 0;
}

static void ClearSingleBulletRefireDelay(void)
{
    single_bullet_waiting_refire_check = 0;
    single_bullet_refire_check_time_ms = 0.0f;
}

static float GetSingleBulletAngleDelta(float start_angle)
{
    float angle_delta = loader->measure.total_angle - start_angle;

    if (angle_delta < 0.0f) {
        angle_delta = -angle_delta;
    }

    return angle_delta;
}

static void StartSingleBulletRefireDelay(void)
{
    single_bullet_waiting_refire_check = 1;
    single_bullet_refire_check_time_ms = DWT_GetTimeline_ms() + SINGLE_BULLET_REFIRE_CHECK_DELAY_MS;
}

static uint8_t SingleBulletRefireDelayReady(void)
{
    return !single_bullet_waiting_refire_check ||
           DWT_GetTimeline_ms() >= single_bullet_refire_check_time_ms;
}

static void StartOneBullet(void)
{
    hibernate_time              = DWT_GetTimeline_ms();
    dead_time                   = SINGLE_BULLET_DEAD_TIME_MS;
    one_bullet                  = 1;
    one_bullet_start_time_ms    = hibernate_time;
    one_bullet_start_angle      = loader->measure.total_angle;
    single_bullet_elapsed_ms    = 0.0f;
    single_bullet_empty_latched = 0;

    ClearSingleBulletRefireDelay();
}

static void UpdateOneBulletState(void)
{
    float one_bullet_angle_delta;

    if (!one_bullet)
        return;

    single_bullet_elapsed_ms = DWT_GetTimeline_ms() - one_bullet_start_time_ms;
    one_bullet_angle_delta   = GetSingleBulletAngleDelta(one_bullet_start_angle);

    if (one_bullet_angle_delta >= SINGLE_BULLET_FEED_ANGLE_DEG) {
        ClearOneBulletState();
        StartSingleBulletRefireDelay();
    } else if (single_bullet_elapsed_ms >= SINGLE_BULLET_TIMEOUT_MS) {
        ClearOneBulletState();
        single_bullet_empty_latched = 1;
    }
}

static uint8_t InSingleBulletDeadTime(void)
{
    return hibernate_time + dead_time > DWT_GetTimeline_ms();
}

static void UpdateFrictionRef(float *shoot_speed)
{
    if (shoot_cmd_recv.friction_mode == FRICTION_ON) {
        // 根据收到的弹速设置设定摩擦轮电机参考值,需实测后填入
        fric_speed = (*shoot_speed + (FRICTION_SPEED_REF - *shoot_speed) * ramp_calc(&fric_on_ramp));
        ramp_init(&fric_off_ramp, 300);
    } else if (shoot_cmd_recv.friction_mode == FRICTION_OFF) {
        fric_speed = (*shoot_speed + (0 - *shoot_speed) * ramp_calc(&fric_off_ramp));
        ramp_init(&fric_on_ramp, 300);
    }

    DJIMotorSetRef(friction_l, fric_speed);
    DJIMotorSetRef(friction_r, fric_speed);
    *shoot_speed = fric_speed;
}

static void PushShootFeedback(void)
{
    memcpy(&shoot_feedback_data.shooter_local_heat, &local_heat, sizeof(float));
    memcpy(&shoot_feedback_data.shooter_heat_control, &heat_control, sizeof(int));
    memcpy(&shoot_feedback_data.shoot_count, &shoot_count, sizeof(int32_t));

    PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
}

/* 机器人发射机构控制核心任务 */
void ShootTask()
{
    static float shoot_speed;
    static uint32_t last_can2_rx;
    static uint32_t last_can1_rx;
    static uint32_t can2_silent_ms = UINT32_MAX;
    static uint32_t can1_silent_ms = UINT32_MAX;
    static uint8_t test_started;
    static uint32_t test_cycle_ms;

    // Ozone 调试模式: 摩擦轮保持停机,直接给拨弹盘下发测试转速,不经过裁判/热量/摩擦轮联锁
    if (test) {
        DJIMotorInstance *active_motor = NULL;
        uint8_t active_bus             = 0;
        uint32_t esr2                  = hcan2.Instance->ESR;
        uint32_t esr1                  = hcan1.Instance->ESR;
        uint8_t can2_rx_level          = (uint8_t)((GPIOB->IDR >> 5u) & 0x1u);
        uint8_t can1_rx_level          = (uint8_t)((GPIOD->IDR >> 0u) & 0x1u);
        uint8_t can2_lec               = (uint8_t)((esr2 >> 4) & 0x7u);
        uint8_t can1_lec               = (uint8_t)((esr1 >> 4) & 0x7u);
        uint8_t can2_bus_off           = (uint8_t)((esr2 >> 2) & 0x1u);
        uint8_t can1_bus_off           = (uint8_t)((esr1 >> 2) & 0x1u);
        uint8_t diag;

        if (!test_started) {
            test_started      = 1;
            test_cycle_ms     = 0;
            last_can2_rx      = loader->measure.rx_count;
            last_can1_rx      = friction_l->measure.rx_count;
            can2_silent_ms    = UINT32_MAX;
            can1_silent_ms    = UINT32_MAX;
            can_tx_suspend    = 1;
            CANResetAll();
        }
        test_cycle_ms++;
        if (loader->measure.rx_count != last_can2_rx) {
            last_can2_rx   = loader->measure.rx_count;
            can2_silent_ms = 0;
        } else if (can2_silent_ms < UINT32_MAX) {
            can2_silent_ms++;
        }
        if (friction_l->measure.rx_count != last_can1_rx) {
            last_can1_rx   = friction_l->measure.rx_count;
            can1_silent_ms = 0;
        } else if (can1_silent_ms < UINT32_MAX) {
            can1_silent_ms++;
        }

        // 自动选择总线: 收到 ID3 反馈才认为该总线有拨盘; CAN2 优先
        if (test_loader_bus == 1) {
            active_bus = 1;
        } else if (test_loader_bus == 2) {
            active_bus = 2;
        } else if (can2_silent_ms < 50) {
            active_bus = 1;
        } else if (can1_silent_ms < 50) {
            active_bus = 2;
        }

        if (active_bus == 0) {
            // 先静默监听300ms,再允许发送30ms零指令探测,随后再次静默监听
            uint32_t phase  = test_cycle_ms % 630u;
            uint8_t tx_slot = (phase >= 300u && phase < 330u);
            if (tx_slot) {
                can_tx_suspend = 0;
            } else {
                if (can_tx_suspend == 0) {
                    CANAbortAllTx();
                }
                can_tx_suspend = 1;
            }
        } else {
            can_tx_suspend = 0;
        }

        DJIMotorStop(friction_r);
        if (active_bus == 1) {
            active_motor                                     = loader;
            friction_l->motor_settings.motor_reverse_flag   = MOTOR_DIRECTION_REVERSE;
            DJIMotorStop(friction_l);
            DJIMotorEnable(loader);
            DJIMotorSetRef(loader, test_loader_speed);
        } else if (active_bus == 2) {
            active_motor                                   = friction_l;
            friction_l->motor_settings.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
            DJIMotorStop(loader);
            DJIMotorEnable(friction_l);
            DJIMotorSetRef(friction_l, test_loader_speed);
        } else {
            // 两条总线都没有 ID3 反馈时全部停机,避免长期输出大电流
            DJIMotorStop(friction_l);
            DJIMotorStop(loader);
        }

        if (active_bus == 1) {
            diag = TEST_DIAG_OK_CAN2;
        } else if (active_bus == 2) {
            diag = TEST_DIAG_OK_CAN1;
        } else if (can2_rx_level == 0) {
            diag = TEST_DIAG_CAN2_RX_STUCK_LOW;
        } else if (can2_bus_off || can2_lec == 5) {
            diag = TEST_DIAG_CAN2_BIT_FAULT;
        } else if (can2_lec == 3) {
            diag = TEST_DIAG_CAN2_NO_ACK;
        } else if (can1_bus_off || can1_lec == 5) {
            diag = TEST_DIAG_CAN1_BIT_FAULT;
        } else if (can1_lec == 3) {
            diag = TEST_DIAG_CAN1_NO_ACK;
        } else {
            diag = TEST_DIAG_NO_C610_FEEDBACK;
        }

        test_status.diag          = diag;
        test_status.active_bus    = active_bus;
        test_status.can2_rx_level = can2_rx_level;
        test_status.can1_rx_level = can1_rx_level;
        test_status.can2_tec      = (uint16_t)((esr2 >> 16) & 0xFFu);
        test_status.can1_tec      = (uint16_t)((esr1 >> 16) & 0xFFu);
        test_status.can2_rec      = (uint8_t)((esr2 >> 24) & 0xFFu);
        test_status.can1_rec      = (uint8_t)((esr1 >> 24) & 0xFFu);
        test_status.can2_lec      = can2_lec;
        test_status.can1_lec      = can1_lec;
        test_status.can2_bus_off  = can2_bus_off;
        test_status.can1_bus_off  = can1_bus_off;

        test_debug[TEST_DBG_RUN_COUNT]++;
        test_debug[TEST_DBG_DIAG]           = (float)diag;
        test_debug[TEST_DBG_ACTIVE_BUS]     = (float)active_bus;
        test_debug[TEST_DBG_TARGET_SPEED]   = test_loader_speed;
        test_debug[TEST_DBG_CAN2_RX_COUNT]  = (float)loader->measure.rx_count;
        test_debug[TEST_DBG_CAN1_RX_COUNT]  = (float)friction_l->measure.rx_count;
        if (active_motor != NULL) {
            test_debug[TEST_DBG_FEEDBACK_SPEED] = active_motor->measure.speed_aps;
            test_debug[TEST_DBG_CURRENT]        = active_motor->measure.real_current;
            test_debug[TEST_DBG_PID_OUTPUT]     = active_motor->motor_controller.speed_PID.Output;
        } else {
            test_debug[TEST_DBG_FEEDBACK_SPEED] = 0.0f;
            test_debug[TEST_DBG_CURRENT]        = 0.0f;
            test_debug[TEST_DBG_PID_OUTPUT]     = 0.0f;
        }
        ClearOneBulletState();
        ResetSingleBulletEmptyLatch();
        ClearSingleBulletRefireDelay();
        PushShootFeedback();
        return;
    }

    if (test_started) {
        // 退出测试模式时恢复 CAN1 左摩擦轮原有方向配置
        can_tx_suspend                                 = 0;
        friction_l->motor_settings.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
        last_can2_rx                                 = 0;
        last_can1_rx                                 = 0;
        can2_silent_ms                               = UINT32_MAX;
        can1_silent_ms                               = UINT32_MAX;
        test_cycle_ms                                = 0;
        test_started                                 = 0;
    }

    // 从cmd获取控制数据
    SubGetMessage(shoot_sub, &shoot_cmd_recv);

    // 对shoot mode等于SHOOT_STOP的情况特殊处理,直接停止所有电机(紧急停止)
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF) {
        DJIMotorStop(friction_l);
        DJIMotorStop(friction_r);
        DJIMotorStop(loader);
        ClearOneBulletState();
        ResetSingleBulletEmptyLatch();
        ClearSingleBulletRefireDelay();
    } else // 恢复运行
    {
        DJIMotorEnable(friction_l);
        DJIMotorEnable(friction_r);
        DJIMotorEnable(loader);
    }

    // 如果上一次触发单发或3发指令的时间加上不应期仍然大于当前时间(尚未休眠完毕),直接返回即可
    // 单发模式主要提供给能量机关激活使用(以及英雄的射击大部分处于单发)
    // 若不在休眠状态,根据robotCMD传来的控制模式进行拨盘电机参考值设定和模式切换
    if (!InSingleBulletDeadTime()) {
        Load_Reverse();
    }
    UpdateOneBulletState();
    // 摩擦轮未开启时禁止拨盘动作,避免未加速直接送弹
    if (shoot_cmd_recv.friction_mode != FRICTION_ON) {
        ClearOneBulletState();
        ResetSingleBulletEmptyLatch();
        ClearSingleBulletRefireDelay();
        DJIMotorSetRef(loader, 0);
    } else if (!InSingleBulletDeadTime()) {
        // 若不在休眠状态,根据robotCMD传来的控制模式进行拨盘电机参考值设定和模式切换
        switch (shoot_cmd_recv.load_mode) {
            // 停止拨盘
            case LOAD_STOP:
                if (one_bullet) {
                    // 已经开始的一发先打完，打完后下一轮检测到LOAD_STOP再停
                    DJIMotorSetRef(loader, LOADER_FIRE_SPEED_REF);
                } else {
                    DJIMotorSetRef(loader, 0); // 同时设定参考值为0,这样停止的速度最快
                    ResetSingleBulletEmptyLatch();
                    ClearSingleBulletRefireDelay();
                }
                break;
            // 激活能量机关
            case LOAD_1_BULLET:
                if (!one_bullet && !single_bullet_empty_latched && SingleBulletRefireDelayReady()) {
                    // 每次确认上一发完成后，再根据当前LOAD_1_BULLET命令启动下一发
                    StartOneBullet();
                }

                DJIMotorSetRef(loader, (single_bullet_empty_latched || !SingleBulletRefireDelayReady()) ? 0 : LOADER_FIRE_SPEED_REF);
                break;
            // 连发模式
            case LOAD_BURSTFIRE:
                ClearOneBulletState();
                ResetSingleBulletEmptyLatch();
                ClearSingleBulletRefireDelay();
                DJIMotorSetRef(loader, shoot_cmd_recv.shoot_rate * 360 * REDUCTION_RATIO_LOADER / 8);
                // x颗/秒换算成速度: 已知一圈的载弹量,由此计算出1s需要转的角度,注意换算角速度(DJIMotor的速度单位是angle per second)
                break;
            case LOAD_REVERSE:
                ClearOneBulletState();
                ResetSingleBulletEmptyLatch();
                ClearSingleBulletRefireDelay();
                DJIMotorSetRef(loader, LOADER_REVERSE_SPEED_REF);
                // x颗/秒换算成速度: 已知一圈的载弹量,由此计算出1s需要转的角度,注意换算角速度(DJIMotor的速度单位是angle per second)
                break;
            default:
                while (1); // 未知模式,停止运行,检查指针越界,内存溢出等问题
        }
    }
    // 确定是否开启摩擦轮,后续可能修改为键鼠模式下始终开启摩擦轮(上场时建议一直开启)
    UpdateFrictionRef(&shoot_speed);

    // 反馈数据
    PushShootFeedback();
}

/**
 * @brief  Period elapsed callback in non blocking mode
 * @note   This function is called  when TIM14 interrupt took place, inside
 * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
 * a global variable "uwTick" used as application time base.
 * @param  htim : TIM handle
 * @retval None
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    /* USER CODE BEGIN Callback 0 */

    /* USER CODE END Callback 0 */
    if (htim->Instance == TIM14) {
        HAL_IncTick();
    }
    /* USER CODE BEGIN Callback 1 */
    if (htim->Instance == TIM6) {
        /*-------------------------------------------热量控制部分---------------------------------------------*/
        local_heat -= (shoot_cmd_recv.shooter_heat_cooling_rate / 1000.0f); // 1000Hz冷却
        if (local_heat < 0) {
            local_heat = 0;
        }
        if (shoot_cmd_recv.shooter_referee_heat - shoot_cmd_recv.shooter_cooling_limit >= 15) // 裁判系统判断已经超了热量
        {
            local_heat = shoot_cmd_recv.shooter_referee_heat;
        }
        Shoot_Fric_data_process();
    }
    /* USER CODE END Callback 1 */
}
