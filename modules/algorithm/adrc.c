#include "adrc.h"

#include "bsp_dwt.h"
#include "user_lib.h"
#include <math.h>
#include <string.h>

static float ADRCAbsLimit(float value, float limit)
{
    if (limit <= 0.0f) {
        return value;
    }

    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

/* yaw角度误差包到[-pi, pi]，避免跨正负pi时输出突跳 */
static float ADRCWrapRad(float angle)
{
    while (angle > PI) {
        angle -= 2.0f * PI;
    }
    while (angle < -PI) {
        angle += 2.0f * PI;
    }
    return angle;
}

/* 静摩擦/库仑摩擦补偿：低速区线性过渡，高速区给固定符号补偿 */
static float ADRCFrictionFF(float speed_ref, float deadband, float friction_current)
{
    float abs_speed = fabsf(speed_ref);

    if (friction_current <= 0.0f) {
        return 0.0f;
    }
    if (deadband <= 0.0f) {
        deadband = 0.001f;
    }

    if (abs_speed >= deadband) {
        return friction_current * ((speed_ref > 0.0f) - (speed_ref < 0.0f));
    }

    return friction_current * speed_ref / deadband;
}

/* ADRC常用非线性函数fal，小误差线性，大误差按幂函数压缩 */
static float ADRCFal(float error, float alpha, float delta)
{
    float abs_error;

    if (delta <= 0.0f) {
        delta = 0.01f;
    }
    if (alpha <= 0.0f) {
        alpha = 0.5f;
    }

    abs_error = fabsf(error);
    if (abs_error <= delta) {
        return error / powf(delta, 1.0f - alpha);
    }

    return powf(abs_error, alpha) * ((error > 0.0f) - (error < 0.0f));
}

/* 使用DWT得到控制周期，并限制异常dt对观测器的冲击 */
static float ADRCGetDt(ADRCInstance *adrc)
{
    float dt = DWT_GetDeltaT(&adrc->DWT_CNT);
    float dt_min = adrc->dt_min > 0.0f ? adrc->dt_min : 0.0001f;
    float dt_max = adrc->dt_max > 0.0f ? adrc->dt_max : 0.02f;

    if (dt < dt_min) {
        dt = dt_min;
    } else if (dt > dt_max) {
        dt = dt_max;
    }

    return dt;
}

void ADRCInit(ADRCInstance *adrc, const ADRC_Init_Config_s *config)
{
    if (adrc == NULL || config == NULL) {
        return;
    }

    memset(adrc, 0, sizeof(ADRCInstance));

    adrc->b0 = config->b0;
    if (fabsf(adrc->b0) < 1e-6f) {
        adrc->b0 = 1.0f;
    }

    adrc->beta1 = config->beta1;
    adrc->beta2 = config->beta2;
    adrc->kp = config->kp;
    adrc->ctrl_alpha = config->ctrl_alpha > 0.0f ? config->ctrl_alpha : 0.5f;
    adrc->ctrl_delta = config->ctrl_delta > 0.0f ? config->ctrl_delta : 0.01f;
    adrc->eso_alpha = config->eso_alpha > 0.0f ? config->eso_alpha : 0.5f;
    adrc->eso_delta = config->eso_delta > 0.0f ? config->eso_delta : 0.01f;
    adrc->max_out = config->max_out;
    adrc->deadband = config->deadband;
    adrc->target_slope = config->target_slope;
    adrc->dt_min = config->dt_min;
    adrc->dt_max = config->dt_max;

    DWT_GetDeltaT(&adrc->DWT_CNT);
}

ADRCInstance *ADRCRegister(const ADRC_Init_Config_s *config)
{
    ADRCInstance *adrc = (ADRCInstance *)zmalloc(sizeof(ADRCInstance));

    ADRCInit(adrc, config);
    return adrc;
}

void ADRCReset(ADRCInstance *adrc, float measure)
{
    if (adrc == NULL) {
        return;
    }

    adrc->ref = measure;
    adrc->target = measure;
    adrc->measure = measure;
    adrc->error = 0.0f;
    adrc->eso_error = 0.0f;
    adrc->z1 = measure;
    adrc->z2 = 0.0f;
    adrc->u0 = 0.0f;
    adrc->output = 0.0f;
    adrc->last_out = 0.0f;
    DWT_GetDeltaT(&adrc->DWT_CNT);
}

float ADRCCalculate(ADRCInstance *adrc, float measure, float ref)
{
    float target_step;

    if (adrc == NULL) {
        return 0.0f;
    }

    adrc->dt = ADRCGetDt(adrc);
    adrc->ref = ref;
    adrc->measure = measure;

    if (adrc->target_slope > 0.0f) {
        target_step = ref - adrc->target;
        target_step = ADRCAbsLimit(target_step, adrc->target_slope * adrc->dt);
        adrc->target += target_step;
    } else {
        adrc->target = ref;
    }

    /* 二阶ESO：z1估计速度，z2估计总扰动 */
    adrc->eso_error = adrc->z1 - measure;
    adrc->z1 += adrc->dt * (adrc->z2 + adrc->b0 * adrc->last_out -
                            adrc->beta1 * adrc->eso_error);
    adrc->z2 += adrc->dt * (-adrc->beta2 * ADRCFal(adrc->eso_error,
                                                   adrc->eso_alpha,
                                                   adrc->eso_delta));

    adrc->error = adrc->target - adrc->z1;
    if (fabsf(adrc->error) <= adrc->deadband) {
        adrc->u0 = 0.0f;
    } else {
        adrc->u0 = adrc->kp * ADRCFal(adrc->error,
                                      adrc->ctrl_alpha,
                                      adrc->ctrl_delta);
    }

    /* 扰动补偿：用u0抵消z2，再除以b0得到实际输出 */
    adrc->output = (adrc->u0 - adrc->z2) / adrc->b0;
    adrc->output = ADRCAbsLimit(adrc->output, adrc->max_out);
    adrc->last_out = adrc->output;

    return adrc->output;
}

void YawADRCInit(YawADRCInstance *yaw_adrc, const YawADRC_Init_Config_s *config)
{
    if (yaw_adrc == NULL || config == NULL) {
        return;
    }

    memset(yaw_adrc, 0, sizeof(YawADRCInstance));

    yaw_adrc->angle_kp = config->angle_kp;
    yaw_adrc->angle_kd = config->angle_kd;
    yaw_adrc->max_speed_ref = config->max_speed_ref;
    yaw_adrc->angle_deadband = config->angle_deadband;
    yaw_adrc->inertia_ff = config->inertia_ff;
    yaw_adrc->friction_current = config->friction_current;
    yaw_adrc->friction_deadband = config->friction_deadband;
    yaw_adrc->max_out = config->max_out;

    ADRCInit(&yaw_adrc->speed_adrc, &config->speed_adrc_config);
}

YawADRCInstance *YawADRCRegister(const YawADRC_Init_Config_s *config)
{
    YawADRCInstance *yaw_adrc = (YawADRCInstance *)zmalloc(sizeof(YawADRCInstance));

    YawADRCInit(yaw_adrc, config);
    return yaw_adrc;
}

void YawADRCReset(YawADRCInstance *yaw_adrc, float yaw_measure, float yaw_speed_measure)
{
    if (yaw_adrc == NULL) {
        return;
    }

    yaw_adrc->yaw_ref = yaw_measure;
    yaw_adrc->yaw_measure = yaw_measure;
    yaw_adrc->yaw_speed_measure = yaw_speed_measure;
    yaw_adrc->yaw_speed_ref = 0.0f;
    yaw_adrc->yaw_speed_ff = 0.0f;
    yaw_adrc->yaw_acc_ff = 0.0f;
    yaw_adrc->angle_error = 0.0f;
    yaw_adrc->speed_output = 0.0f;
    yaw_adrc->friction_output = 0.0f;
    yaw_adrc->accel_output = 0.0f;
    yaw_adrc->output = 0.0f;

    ADRCReset(&yaw_adrc->speed_adrc, yaw_speed_measure);
}

float YawADRCCalculate(YawADRCInstance *yaw_adrc,
                       float yaw_measure,
                       float yaw_speed_measure,
                       float yaw_ref,
                       float yaw_speed_ff,
                       float yaw_acc_ff)
{
    if (yaw_adrc == NULL) {
        return 0.0f;
    }

    yaw_adrc->yaw_ref = yaw_ref;
    yaw_adrc->yaw_measure = yaw_measure;
    yaw_adrc->yaw_speed_measure = yaw_speed_measure;
    yaw_adrc->yaw_speed_ff = yaw_speed_ff;
    yaw_adrc->yaw_acc_ff = yaw_acc_ff;

    /* 外环：yaw角度误差先包角，再生成目标角速度 */
    yaw_adrc->angle_error = ADRCWrapRad(yaw_ref - yaw_measure);
    if (fabsf(yaw_adrc->angle_error) <= yaw_adrc->angle_deadband) {
        yaw_adrc->yaw_speed_ref = yaw_speed_ff;
    } else {
        yaw_adrc->yaw_speed_ref = yaw_adrc->angle_kp * yaw_adrc->angle_error -
                                  yaw_adrc->angle_kd * yaw_speed_measure +
                                  yaw_speed_ff;
    }
    yaw_adrc->yaw_speed_ref = ADRCAbsLimit(yaw_adrc->yaw_speed_ref,
                                           yaw_adrc->max_speed_ref);

    /* 内环：用ADRC跟踪yaw目标角速度 */
    yaw_adrc->speed_output = ADRCCalculate(&yaw_adrc->speed_adrc,
                                           yaw_speed_measure,
                                           yaw_adrc->yaw_speed_ref);
    /* 最终输出 = 速度ADRC + 摩擦补偿 + yaw角加速度前馈 */
    yaw_adrc->friction_output = ADRCFrictionFF(yaw_adrc->yaw_speed_ref,
                                               yaw_adrc->friction_deadband,
                                               yaw_adrc->friction_current);
    yaw_adrc->accel_output = yaw_adrc->inertia_ff * yaw_acc_ff;
    yaw_adrc->output = yaw_adrc->speed_output +
                       yaw_adrc->friction_output +
                       yaw_adrc->accel_output;
    yaw_adrc->output = ADRCAbsLimit(yaw_adrc->output, yaw_adrc->max_out);

    return yaw_adrc->output;
}
