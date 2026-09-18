#include "SMC.h"
#include "memory.h"
// SMC YawSMC(20, 120, 0, 0.001, 25000, 0.8, 0.5); 这是一个yaw轴参考电机参数
// 初始化SMC控制器
float Sat(float y);
SMC_t *SMC_Init(SMC_t* smc, SMC_Init_Config_t* config){
    smc->C = config->C;                  // 初始化控制器参数C
    smc->K = config->K;                  // 初始化控制器参数K
    smc->ref = config->ref;              // 初始化参考值
    smc->error_eps = config->error_eps;  // 初始化误差阈值
    smc->u_max = config->u_max;          // 初始化最大控制输入值
    smc->J = config->J;                  // 初始化转动惯量
    smc->epsilon = config->epsilon;      // 初始化epsilon值                // 设置采样周期控制频率为1000hz但是任务明显达不到这么快的执行取约数0.002s
    smc->refl = config->ref;             // 设置上一次参考值
    smc->refl2 = config->ref;
    smc->error = 0.0f;              // 初始化误差为0
    smc->error_last = 0.0f;         // 初始化上一时刻误差为0
    smc->dref = 0.0f;               // 初始化参考信号的一阶差分为0
    smc->ddref = 0.0f;              // 初始化参考信号的二阶差分为0
    smc->s = 0.0f;                  // 初始化滑模面为0
    smc->u = 0.0f;                  // 初始化控制输出为0
    DWT_GetDeltaT(&smc->DWT_CNT);
    return smc;
}

// SMC控制算法主函数
void SMC_Tick(SMC_t* smc, float angle_now, float angle_vel) {
    // 更新当前角度和角速度
    smc->angle = angle_now;
    smc->ang_vel = angle_vel;

    // 计算当前误差
    smc->error = smc->angle - smc->ref;

    smc->dt = DWT_GetDeltaT(&smc->DWT_CNT); // 获取两次pid计算的时间间隔/s
// 防止除零错误
    if (smc->dt < 1e-6f) {
        smc->dt = 0.001f; // 默认1ms
    }

    // 更新参考信号的一阶和二阶差分（利用有限差分法）
     smc->dref = (smc->ref - smc->refl) / smc->dt;  // 一阶差分（参考速度）
    smc->ddref = (smc->ref - 2*smc->refl + smc->refl2) / (smc->dt * smc->dt);  // 二阶差分（参考加速度）
    

    // 如果误差小于设定的容忍值，则不进行控制
    if (fabs(smc->error) < smc->error_eps) {
        smc->u = 0;
        return;
    }

    // 计算滑模面s
    smc->s = smc->C * smc->error + (smc->ang_vel - smc->dref);

    // 根据滑模控制律计算控制输入u
    smc->u = smc->J * (smc->ddref - smc->C * (smc->ang_vel - smc->dref) - smc->epsilon * Sat(smc->s) - smc->K * smc->s);
    //  smc->u = smc->J * (smc->ddref - smc->C * (smc->ang_vel - smc->dref) - smc->epsilon * tanh(smc->s/smc->epsilon) - smc->K * smc->s);
    // 限制控制输入u在[-u_max, u_max]之间
    if (smc->u > smc->u_max) {
        smc->u = smc->u_max;
    } else if (smc->u < -smc->u_max) {
        smc->u = -smc->u_max;
    }

    // 更新参考值为当前参考值，为下一次计算做准备
    smc->refl2 = smc->refl;   // 保存上上次的参考值，用于计算二阶差分
    smc->refl = smc->ref;     // 保存当前参考值，为下一次计算一阶差分做准备
}


// 饱和函数：确保控制输入在[-1, 1]范围内
float Sat(float y) {
    if (fabs(y) <= 1.0f) {  // 使用 arm_fabs 代替标准的 fabs
        return y/1.0f;
    } else {
        return Signal(y); // 超过1则返回y的符号
    }
}

// 符号函数：根据y的符号返回1、0或-1
int8_t Signal(float y) {
    if (y > 0) {
        return 1;
    } else if (y == 0) {
        return 0;
    } else {
        return -1;
    }
}



