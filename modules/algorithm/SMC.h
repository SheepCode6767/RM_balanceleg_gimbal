#ifndef _SMC_H_
#define _SMC_H_

#include <stdint.h>
#include "arm_math.h"  // 引入 ARM 数学库
#include <math.h>
#include "bsp_dwt.h"
// 定义SMC控制器结构体
typedef struct {
    float C;          // SMC控制器参数C
    float K;          // SMC控制器参数K
    float ref;        // 期望参考值
    float error_eps;  // 错误容忍阈值
    float u_max;      // 最大控制输入值
    float J;          // 转动惯量kg*m^2
    float angle;      // 当前角度 (单位：弧度)
    float ang_vel;    // 当前角速度 (单位：弧度/秒)
    float epsilon;    // SMC控制器参数epsilon
    float u;          // 控制输出

    float error;      // 当前误差
    float error_last; // 上一时刻的误差
    float dref;       // 参考信号的一阶差分
    float ddref;      // 参考信号的二阶差分
    float refl;       // 上一时刻的参考值
    float refl2;      // 上上次的参考值
    float s;          // 滑模面
    uint32_t DWT_CNT;
    float dt;
} SMC_t;
typedef struct {
    float C;
    float K;
    float ref;
    float error_eps;
    float u_max;
    float J;
    float32_t epsilon;
} SMC_Init_Config_t;

// 函数声明
SMC_t *SMC_Init(SMC_t* smc, SMC_Init_Config_t* config);
void SMC_Tick(SMC_t* smc, float angle_now, float angle_vel);
int8_t Signal(float y);

#endif // _SMC_H_

