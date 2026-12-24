#ifndef SHOOT_H
#define SHOOT_H

#include <stdint.h>

#define MAX_HISTROY 10
#define Fliter_windowSize 5.0f
#define BLOCK_CURRENT 10000
#define REVERSE_CURRENT 4000

/* Ozone 调试变量: 0=正常模式, 1=仅拨弹盘测试模式 */
extern volatile uint8_t test;
/* 拨弹盘测试转速, 单位: 电机侧 deg/s, 可在 Ozone 中在线修改 */
extern volatile float test_loader_speed;
/* 测试总线: 0=自动(CAN2优先,无反馈自动切CAN1), 1=CAN2, 2=CAN1 */
extern volatile uint8_t test_loader_bus;

/* 高层诊断结果,只需看这个值 */
typedef enum {
    TEST_DIAG_WAIT = 0,              // 尚未进入有效监听阶段
    TEST_DIAG_OK_CAN2,               // 已收到 CAN2 反馈并驱动
    TEST_DIAG_OK_CAN1,               // 已收到 CAN1 反馈并驱动
    TEST_DIAG_CAN2_RX_STUCK_LOW,     // CAN2_RX 空闲为低,线路反接或常显性
    TEST_DIAG_CAN2_BIT_FAULT,        // CAN2 位错误/Bus-Off
    TEST_DIAG_CAN2_NO_ACK,           // CAN2 发送无节点应答
    TEST_DIAG_CAN1_BIT_FAULT,        // CAN1 位错误/Bus-Off
    TEST_DIAG_CAN1_NO_ACK,           // CAN1 发送无节点应答
    TEST_DIAG_NO_C610_FEEDBACK,      // 两条总线均未收到 0x203
    TEST_DIAG_COUNT
} test_diag_e;

/* 需要细节时在 Ozone 里添加 test_status 并展开,字段都有名字 */
typedef struct {
    uint8_t diag;
    uint8_t active_bus;          // 0=无, 1=CAN2, 2=CAN1
    uint8_t can2_rx_level;       // 空闲正常应为 1
    uint8_t can1_rx_level;       // 空闲正常应为 1
    uint16_t can2_tec;
    uint16_t can1_tec;
    uint8_t can2_rec;
    uint8_t can1_rec;
    uint8_t can2_lec;
    uint8_t can1_lec;
    uint8_t can2_bus_off;
    uint8_t can1_bus_off;
} test_status_t;

extern volatile test_status_t test_status;

/* Ozone 常用数组,添加 test_debug 后只需要看 0~8 */
typedef enum {
    TEST_DBG_DIAG = 0,
    TEST_DBG_ACTIVE_BUS,
    TEST_DBG_RUN_COUNT,
    TEST_DBG_CAN2_RX_COUNT,
    TEST_DBG_CAN1_RX_COUNT,
    TEST_DBG_TARGET_SPEED,
    TEST_DBG_FEEDBACK_SPEED,
    TEST_DBG_PID_OUTPUT,
    TEST_DBG_CURRENT,
    TEST_DBG_COUNT
} test_debug_index_e;

extern volatile float test_debug[TEST_DBG_COUNT];

/**
 * @brief 发射初始化,会被RobotInit()调用
 * 
 */
void ShootInit();

/**
 * @brief 发射任务
 * 
 */
void ShootTask();

#endif // SHOOT_H
