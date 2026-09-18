#ifndef PITCH_VISION_LQR_H
#define PITCH_VISION_LQR_H

typedef struct
{
    float angle_ref;
    float angle_measure;
    float rate_ref;
    float rate_measure;
    float gravity_angle;
    float gravity_rate;
} PitchVisionLqrInput_s;

typedef struct
{
    float angle_err;
    float rate_err;
    float integral_err;
    float rate_measure_lpf;
    float friction_scale;
    float torque_ff;
    float torque_fb;
    float torque_out;
} PitchVisionLqrDebug_s;

void PitchVisionLqrReset(void);
void PitchVisionLqrResetWithState(const PitchVisionLqrInput_s *input, float initial_output);
float PitchVisionLqrCalc(const PitchVisionLqrInput_s *input);
const PitchVisionLqrDebug_s *PitchVisionLqrGetDebug(void);

#endif
