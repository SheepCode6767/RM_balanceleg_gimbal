#include <math.h>
#include "bsp_dwt.h"
#include "pitch_vision_lqr.h"

#define PITCH_VISION_LQR_K_ANGLE       14.705145f
#define PITCH_VISION_LQR_K_RATE        2.049681f
#define PITCH_VISION_LQI_K_INTEGRAL    2.449490f
#define PITCH_VISION_LQR_GRAVITY_FF    0.773f
#define PITCH_VISION_LQR_FRICTION_FF   0.056f
#define PITCH_VISION_LQR_STATIC_FF     0.278f
#define PITCH_VISION_LQR_OUTPUT_LIMIT  8.0f
#define PITCH_VISION_LQR_OUTPUT_LPF    0.12f
#define PITCH_VISION_LQI_I_LIMIT       0.35f
#define PITCH_VISION_RATE_LPF_ALPHA    0.18f
#define PITCH_VISION_FRICTION_DEADBAND 0.35f
#define PITCH_VISION_RATE_REF_LIMIT    6.0f

static PitchVisionLqrDebug_s pitch_vision_lqr_debug = {0};
static float pitch_vision_lqr_last_output           = 0.0f;
static float pitch_vision_lqi_integral_err          = 0.0f;
static float pitch_vision_rate_measure_lpf          = 0.0f;
static uint32_t pitch_vision_lqi_dwt_cnt            = 0u;

static float clampf_local(float x, float min_val, float max_val)
{
    if (x < min_val)
        return min_val;
    if (x > max_val)
        return max_val;
    return x;
}

static float signf_local(float x)
{
    if (x > 0.0f)
        return 1.0f;
    if (x < 0.0f)
        return -1.0f;
    return 0.0f;
}

static float smooth_signf_local(float x, float deadband)
{
    if (deadband <= 1e-6f) {
        return signf_local(x);
    }

    return clampf_local(x / deadband, -1.0f, 1.0f);
}

void PitchVisionLqrReset(void)
{
    pitch_vision_lqr_last_output  = 0.0f;
    pitch_vision_lqi_integral_err = 0.0f;
    pitch_vision_rate_measure_lpf = 0.0f;
    DWT_GetDeltaT(&pitch_vision_lqi_dwt_cnt);
    pitch_vision_lqr_debug.angle_err        = 0.0f;
    pitch_vision_lqr_debug.rate_err         = 0.0f;
    pitch_vision_lqr_debug.integral_err     = 0.0f;
    pitch_vision_lqr_debug.rate_measure_lpf = 0.0f;
    pitch_vision_lqr_debug.friction_scale   = 0.0f;
    pitch_vision_lqr_debug.torque_ff        = 0.0f;
    pitch_vision_lqr_debug.torque_fb        = 0.0f;
    pitch_vision_lqr_debug.torque_out       = 0.0f;
}

void PitchVisionLqrResetWithState(const PitchVisionLqrInput_s *input, float initial_output)
{
    PitchVisionLqrReset();

    if (input == NULL) {
        return;
    }

    pitch_vision_lqr_last_output  = clampf_local(initial_output,
                                                 -PITCH_VISION_LQR_OUTPUT_LIMIT,
                                                 PITCH_VISION_LQR_OUTPUT_LIMIT);
    pitch_vision_rate_measure_lpf = input->rate_measure;
    pitch_vision_lqr_debug.rate_measure_lpf = input->rate_measure;
    pitch_vision_lqr_debug.torque_out       = pitch_vision_lqr_last_output;
}

float PitchVisionLqrCalc(const PitchVisionLqrInput_s *input)
{
    float angle_err = input->angle_ref - input->angle_measure;
    float dt;
    float friction_scale;
    float rate_ref;
    float rate_err;
    float torque_ff;
    float torque_fb;
    float torque_out;

    dt = DWT_GetDeltaT(&pitch_vision_lqi_dwt_cnt);
    if (dt < 0.0005f) {
        dt = 0.0005f;
    } else if (dt > 0.02f) {
        dt = 0.02f;
    }

    rate_ref = clampf_local(input->rate_ref,
                            -PITCH_VISION_RATE_REF_LIMIT,
                            PITCH_VISION_RATE_REF_LIMIT);

    pitch_vision_rate_measure_lpf +=
        PITCH_VISION_RATE_LPF_ALPHA * (input->rate_measure - pitch_vision_rate_measure_lpf);
    rate_err = rate_ref - pitch_vision_rate_measure_lpf;

    pitch_vision_lqi_integral_err += angle_err * dt;
    pitch_vision_lqi_integral_err = clampf_local(pitch_vision_lqi_integral_err,
                                                 -PITCH_VISION_LQI_I_LIMIT,
                                                 PITCH_VISION_LQI_I_LIMIT);

    friction_scale = smooth_signf_local(input->gravity_rate,
                                        PITCH_VISION_FRICTION_DEADBAND);
    torque_ff      = PITCH_VISION_LQR_GRAVITY_FF * sinf(input->gravity_angle) +
                     PITCH_VISION_LQR_FRICTION_FF * friction_scale +
                     PITCH_VISION_LQR_STATIC_FF;
    torque_fb      = PITCH_VISION_LQR_K_ANGLE * angle_err +
                     PITCH_VISION_LQR_K_RATE * rate_err +
                     PITCH_VISION_LQI_K_INTEGRAL * pitch_vision_lqi_integral_err;
    torque_out     = clampf_local(torque_ff + torque_fb,
                                  -PITCH_VISION_LQR_OUTPUT_LIMIT,
                                  PITCH_VISION_LQR_OUTPUT_LIMIT);

    torque_out                   = pitch_vision_lqr_last_output +
                                   PITCH_VISION_LQR_OUTPUT_LPF * (torque_out - pitch_vision_lqr_last_output);
    pitch_vision_lqr_last_output = torque_out;

    pitch_vision_lqr_debug.angle_err        = angle_err;
    pitch_vision_lqr_debug.rate_err         = rate_err;
    pitch_vision_lqr_debug.integral_err     = pitch_vision_lqi_integral_err;
    pitch_vision_lqr_debug.rate_measure_lpf = pitch_vision_rate_measure_lpf;
    pitch_vision_lqr_debug.friction_scale   = friction_scale;
    pitch_vision_lqr_debug.torque_ff        = torque_ff;
    pitch_vision_lqr_debug.torque_fb        = torque_fb;
    pitch_vision_lqr_debug.torque_out       = torque_out;

    return torque_out;
}

const PitchVisionLqrDebug_s *PitchVisionLqrGetDebug(void)
{
    return &pitch_vision_lqr_debug;
}
