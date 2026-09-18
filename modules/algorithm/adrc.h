#ifndef _ADRC_H
#define _ADRC_H

#include <stdint.h>

typedef struct {
    float b0;             /* 对象增益估计值，不能为0；单位约为 角加速度 / 输出 */
    float beta1;          /* ESO速度估计增益 */
    float beta2;          /* ESO总扰动估计增益 */
    float kp;             /* 速度误差反馈增益 */
    float ctrl_alpha;     /* 速度误差 fal() 非线性指数，常用0.5f~1.0f */
    float ctrl_delta;     /* 速度误差 fal() 线性区宽度 */
    float eso_alpha;      /* ESO误差 fal() 非线性指数，常用0.5f */
    float eso_delta;      /* ESO误差 fal() 线性区宽度 */
    float max_out;        /* 速度环ADRC输出限幅，按电机最终输出单位设置 */
    float deadband;       /* 速度误差死区，单位 rad/s */
    float target_slope;   /* 目标速度斜坡限幅，单位 rad/s^2；为0则不限制 */
    float dt_min;         /* 最小有效控制周期，单位 s；为0默认0.0001s */
    float dt_max;         /* 最大有效控制周期，单位 s；为0默认0.02s */
} ADRC_Init_Config_s;

typedef struct {
    /* 初始化参数 */
    float b0;
    float beta1;
    float beta2;
    float kp;
    float ctrl_alpha;
    float ctrl_delta;
    float eso_alpha;
    float eso_delta;
    float max_out;
    float deadband;
    float target_slope;
    float dt_min;
    float dt_max;

    /* 当前输入和误差状态 */
    float ref;
    float target;
    float measure;
    float error;
    float eso_error;

    float z1;        /* ESO估计速度，单位 rad/s */
    float z2;        /* ESO估计总扰动，等效到速度微分通道 */
    float u0;        /* 扰动补偿前的反馈输出 */
    float output;    /* 最终速度环控制输出 */
    float last_out;

    uint32_t DWT_CNT;
    float dt;        /* 本次控制周期，单位 s */
} ADRCInstance;

typedef struct {
    float angle_kp;          /* yaw角度外环比例，rad -> rad/s */
    float angle_kd;          /* yaw角速度阻尼，输入单位 rad/s */
    float max_speed_ref;     /* yaw目标角速度限幅，单位 rad/s */
    float angle_deadband;    /* yaw角度误差死区，单位 rad */

    /* 内层速度ADRC参数，反馈量是 yaw_speed_measure，单位 rad/s */
    ADRC_Init_Config_s speed_adrc_config;

    float inertia_ff;        /* yaw加速度前馈系数，输出单位 / (rad/s^2) */
    float friction_current;  /* 库仑摩擦补偿，按最终输出单位设置 */
    float friction_deadband; /* 摩擦补偿线性过渡死区，单位 rad/s */
    float max_out;           /* 叠加前馈后的最终输出限幅 */
} YawADRC_Init_Config_s;

typedef struct {
    /* yaw角度外环和前馈参数 */
    float angle_kp;
    float angle_kd;
    float max_speed_ref;
    float angle_deadband;
    float inertia_ff;
    float friction_current;
    float friction_deadband;
    float max_out;

    ADRCInstance speed_adrc;

    float yaw_ref;           /* yaw目标角度，单位 rad */
    float yaw_measure;       /* yaw测量角度，单位 rad */
    float yaw_speed_measure; /* yaw测量角速度，单位 rad/s */
    float yaw_speed_ref;     /* 外环生成的目标角速度，单位 rad/s */
    float yaw_speed_ff;      /* 上位机/视觉给的yaw角速度前馈，单位 rad/s */
    float yaw_acc_ff;        /* 上位机/视觉给的yaw角加速度前馈，单位 rad/s^2 */
    float angle_error;       /* 包角后的yaw角度误差，范围[-pi, pi] */
    float speed_output;      /* 内层速度ADRC输出 */
    float friction_output;   /* 摩擦补偿输出 */
    float accel_output;      /* 加速度前馈输出 */
    float output;            /* 最终输出，可直接作为yaw电机电流/力矩指令 */
} YawADRCInstance;

void ADRCInit(ADRCInstance *adrc, const ADRC_Init_Config_s *config);
ADRCInstance *ADRCRegister(const ADRC_Init_Config_s *config);
void ADRCReset(ADRCInstance *adrc, float measure);
float ADRCCalculate(ADRCInstance *adrc, float measure, float ref);

void YawADRCInit(YawADRCInstance *yaw_adrc, const YawADRC_Init_Config_s *config);
YawADRCInstance *YawADRCRegister(const YawADRC_Init_Config_s *config);
void YawADRCReset(YawADRCInstance *yaw_adrc, float yaw_measure, float yaw_speed_measure);
float YawADRCCalculate(YawADRCInstance *yaw_adrc,
                       float yaw_measure,       /* yaw测量角度，rad */
                       float yaw_speed_measure, /* yaw测量角速度，rad/s */
                       float yaw_ref,           /* yaw目标角度，rad */
                       float yaw_speed_ff,      /* yaw角速度前馈，rad/s */
                       float yaw_acc_ff);       /* yaw角加速度前馈，rad/s^2 */

#endif
