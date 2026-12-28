#ifndef DM_MOTOR_H
#define DM_MOTOR_H

#include "motor_def.h"

#define DM_MOTOR_MX_CNT 4

typedef struct
{
    float pos_set, vel_set, kp_set, kd_set, tor_set;
} motor_ctrl_t;

typedef struct
{
    uint8_t id, state;
    uint16_t p_int, v_int, t_int;
    float pos, vel, tor, Tmos, Tcoil;
    float last_pos, total_pos;
    int32_t total_round; // 完整反馈区间的回绕次数
} motor_fbpara_t;

typedef struct
{
    Motor_Type_e motor_type;
    Motor_Control_Setting_s motor_settings;
    Motor_Controller_s motor_controller;
    CANInstance *motor_can_instance;
    motor_ctrl_t ctrl;
    motor_fbpara_t measure;
    Motor_Working_Type_e stop_flag;
    uint32_t feed_cnt;
    float dt;
    volatile uint32_t last_feedback_us;
    volatile uint32_t feedback_count;
    uint32_t offline_feedback_count;
    volatile uint8_t feedback_valid;
    uint8_t offline_log_flag;
    uint32_t last_probe_us, probe_send_count;
} DMMotorInstance;

DMMotorInstance *DMMotorInit(Motor_Init_Config_s *config);
void DMMotorControl(void);
// ANGLE_LOOP: rad，SPEED_LOOP: rad/s，OPEN_LOOP: N·m。
void DMMotorSetRef(DMMotorInstance *motor, float ref);
void DMMotorStop(DMMotorInstance *motor);
void DMMotorEnable1(DMMotorInstance *motor);

#endif
