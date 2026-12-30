#ifndef SHOOT_H
#define SHOOT_H

typedef enum {
    LOAD_UNINIT = 0,     // 未初始化
    LOAD_REINIT,         // 预初始化
    LOAD_INFRARED_INIT,  // 对射式红外传感器初始化
} loader_state_e;

/**
 * @brief 发射初始化,会被RobotInit()调用
 * 
 */
void ShootInit(void);

/**
 * @brief 发射任务
 * 
 */
void ShootTask(void);

#endif // SHOOT_H
