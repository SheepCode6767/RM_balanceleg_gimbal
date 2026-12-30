#include "DMmotor.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include <math.h>
#include <string.h>

#define DM_OFFLINE_TIMEOUT_US 10000u
#define DM_PROBE_INTERVAL_US  100000u

static DMMotorInstance motors[DM_MOTOR_MX_CNT];
static uint8_t motor_count;

static uint16_t Encode(float x, float low, float high, unsigned bits)
{
    const uint32_t max_code = (1u << bits) - 1u;
    if (!isfinite(x)) x = 0.0f;
    if (x <= low) return 0;
    if (x >= high) return max_code;
    return (uint16_t)((x - low) * max_code / (high - low));
}

static float Decode(uint16_t code, float range, unsigned bits)
{
    return code * (2.0f * range) / ((1u << bits) - 1u) - range;
}

static void DMMotorDecode(CANInstance *can)
{
    if (can->rx_len != 8) return;
    DMMotorInstance *motor = can->id;
    motor_fbpara_t *m = &motor->measure;
    const Motor_Control_Range_s *range = &motor->motor_settings.control_range;
    const uint8_t *data = can->rx_buff;
    motor->dt = DWT_GetDeltaT(&motor->feed_cnt);
    m->id = data[0] & 0x0f;
    m->state = data[0] >> 4;
    m->p_int = (data[1] << 8) | data[2];
    m->v_int = (data[3] << 4) | (data[4] >> 4);
    m->t_int = ((data[4] & 0xf) << 8) | data[5];
    m->last_pos = m->pos;
    m->pos = Decode(m->p_int, range->P_max, 16);
    m->vel = Decode(m->v_int, range->V_max, 12);
    m->tor = Decode(m->t_int, range->T_max, 12);
    m->Tmos = data[6];
    m->Tcoil = data[7];

    // 反馈周期为 2*P_max，第一帧没有可比较的历史位置。
    if (!motor->feedback_valid) m->last_pos = m->pos;
    float delta = m->pos - m->last_pos;
    if (delta > range->P_max) m->total_round--;
    if (delta < -range->P_max) m->total_round++;
    m->total_pos = m->pos + 2.0f * range->P_max * m->total_round;
    motor->last_feedback_us = (uint32_t)DWT_GetTimeline_us();
    motor->feedback_count++;
    motor->feedback_valid = 1;
}

static void SendEnable(DMMotorInstance *motor)
{
    CANInstance *can = motor->motor_can_instance;
    memset(can->tx_buff, 0xff, 7);
    can->tx_buff[7] = 0xfc;
    CANTransmit(can, 0.1f);
}

static void SendMIT(DMMotorInstance *motor)
{
    const Motor_Control_Range_s *r = &motor->motor_settings.control_range;
    const motor_ctrl_t *ctrl = &motor->ctrl;
    uint16_t p = Encode(ctrl->pos_set, -r->P_max, r->P_max, 16);
    uint16_t v = Encode(ctrl->vel_set, -r->V_max, r->V_max, 12);
    uint16_t kp = Encode(ctrl->kp_set, 0.0f, 500.0f, 12);
    uint16_t kd = Encode(ctrl->kd_set, 0.0f, 5.0f, 12);
    uint16_t t = Encode(ctrl->tor_set, -r->T_max, r->T_max, 12);
    uint8_t *data = motor->motor_can_instance->tx_buff;
    data[0] = p >> 8;
    data[1] = p;
    data[2] = v >> 4;
    data[3] = ((v & 0xf) << 4) | (kp >> 8);
    data[4] = kp;
    data[5] = kd >> 4;
    data[6] = ((kd & 0xf) << 4) | (t >> 8);
    data[7] = t;
    CANTransmit(motor->motor_can_instance, 0.1f);
}

DMMotorInstance *DMMotorInit(Motor_Init_Config_s *config)
{
    if (!config || motor_count >= DM_MOTOR_MX_CNT) return NULL;
    const Motor_Control_Setting_s *s = &config->controller_setting_init_config;
    const Motor_Controller_Init_s *init = &config->controller_param_init_config;
    const Motor_Control_Range_s *r = &s->control_range;
    if (!(r->P_max > 0 && r->V_max > 0 && r->T_max > 0) ||
        !isfinite(r->P_max) || !isfinite(r->V_max) || !isfinite(r->T_max) ||
        (s->angle_feedback_source == OTHER_FEED && !init->other_angle_feedback_ptr) ||
        (s->speed_feedback_source == OTHER_FEED && !init->other_speed_feedback_ptr) ||
        ((s->feedforward_flag & SPEED_FEEDFORWARD) && !init->speed_feedforward_ptr) ||
        ((s->feedforward_flag & CURRENT_FEEDFORWARD) && !init->current_feedforward_ptr)) return NULL;

    DMMotorInstance *motor = &motors[motor_count];
    motor->motor_type = config->motor_type;
    motor->motor_settings = *s;
    motor->stop_flag = MOTOR_STOP;
    Motor_Controller_s *c = &motor->motor_controller;
    PIDInit(&c->angle_PID, &config->controller_param_init_config.angle_PID);
    PIDInit(&c->speed_PID, &config->controller_param_init_config.speed_PID);
    PIDInit(&c->current_PID, &config->controller_param_init_config.current_PID);
    c->other_angle_feedback_ptr = init->other_angle_feedback_ptr;
    c->other_speed_feedback_ptr = init->other_speed_feedback_ptr;
    c->current_feedforward_ptr = init->current_feedforward_ptr;
    c->speed_feedforward_ptr = init->speed_feedforward_ptr;
    config->can_init_config.id = motor;
    config->can_init_config.can_module_callback = DMMotorDecode;
    motor->motor_can_instance = CANRegister(&config->can_init_config);
    if (!motor->motor_can_instance) return NULL;
    motor->last_probe_us = (uint32_t)DWT_GetTimeline_us();
    SendEnable(motor);
    motor_count++;
    return motor;
}

static void ResetPID(PIDInstance *pid, float measure)
{
    pid->Iout = pid->ITerm = pid->Last_ITerm = 0.0f;
    pid->Last_Err = pid->Last_Output = pid->Last_Dout = 0.0f;
    pid->Last_Measure = measure;
    DWT_GetDeltaT(&pid->DWT_CNT);
}

static void ResetOutput(DMMotorInstance *motor)
{
    Motor_Controller_s *c = &motor->motor_controller;
    motor->ctrl = (motor_ctrl_t){0};
    ResetPID(&c->current_PID, 0.0f);
    ResetPID(&c->angle_PID, motor->motor_settings.angle_feedback_source == OTHER_FEED ?
             *c->other_angle_feedback_ptr : motor->measure.total_pos);
    ResetPID(&c->speed_PID, motor->motor_settings.speed_feedback_source == OTHER_FEED ?
             *c->other_speed_feedback_ptr : motor->measure.vel);
}

static float CalculateTorque(DMMotorInstance *motor)
{
    const Motor_Control_Setting_s *s = &motor->motor_settings;
    Motor_Controller_s *c = &motor->motor_controller;
    float ref = c->pid_ref;
    if ((s->close_loop_type & ANGLE_LOOP) && s->outer_loop_type == ANGLE_LOOP) {
        float angle = s->angle_feedback_source == OTHER_FEED ? *c->other_angle_feedback_ptr : motor->measure.total_pos;
        ref = PIDCalculate(&c->angle_PID, angle, ref);
        if (s->feedforward_flag & SPEED_FEEDFORWARD) ref += *c->speed_feedforward_ptr;
    }
    if (s->motor_reverse_flag == MOTOR_DIRECTION_REVERSE) ref = -ref;
    if ((s->close_loop_type & SPEED_LOOP) && (s->outer_loop_type & (ANGLE_LOOP | SPEED_LOOP))) {
        float speed = s->speed_feedback_source == OTHER_FEED ? *c->other_speed_feedback_ptr : motor->measure.vel;
        ref = PIDCalculate(&c->speed_PID, speed, ref);
        if (s->feedforward_flag & CURRENT_FEEDFORWARD) ref += *c->current_feedforward_ptr;
    }
    return s->feedback_reverse_flag == FEEDBACK_DIRECTION_REVERSE ? -ref : ref;
}

void DMMotorControl(void)
{
    for (uint8_t i = 0; i < motor_count; i++) {
        DMMotorInstance *motor = &motors[i];
        CANInstance *can = motor->motor_can_instance;
        uint32_t count = motor->feedback_count;
        uint32_t last = motor->last_feedback_us;
        uint32_t now = (uint32_t)DWT_GetTimeline_us();
        // 32 位微秒时间戳回绕时，只有新反馈才能解除离线状态。
        uint8_t offline = !motor->feedback_valid || (now - last > DM_OFFLINE_TIMEOUT_US) ||
                          (motor->offline_log_flag && motor->offline_feedback_count == count);
        if (offline != motor->offline_log_flag) {
            if (offline) motor->offline_feedback_count = count;
            motor->offline_log_flag = offline;
            LOGWARNING("[DMMotor] %s CAN%d id=%d", offline ? "offline" : "recovered",
                       can->can_handle == &hcan1 ? 1 : 2, can->tx_id);
        }
        if (offline) {
            ResetOutput(motor);
            if (now - motor->last_probe_us >= DM_PROBE_INTERVAL_US) {
                motor->last_probe_us = now;
                motor->probe_send_count++;
                SendEnable(motor);
            }
            continue;
        }
        if (motor->stop_flag == MOTOR_STOP || motor->measure.state != 1)
            ResetOutput(motor);
        else
            motor->ctrl.tor_set = CalculateTorque(motor);

        if (motor->measure.state == 0) SendEnable(motor);
        else SendMIT(motor);
    }
}

void DMMotorStop(DMMotorInstance *motor)
{
    motor->stop_flag = MOTOR_STOP;
    ResetOutput(motor);
}

void DMMotorEnable1(DMMotorInstance *motor)
{
    motor->stop_flag = MOTOR_ENABLED;
}

void DMMotorSetRef(DMMotorInstance *motor, float ref)
{
    motor->motor_controller.pid_ref = ref;
}
