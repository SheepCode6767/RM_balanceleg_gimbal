#ifndef DMBIM088_H
#define DMBIM088_H

#include "bsp_can.h"
#include "stdint.h"
#include "daemon.h"

#define ACCEL_CAN_MAX  (58.8f)
#define ACCEL_CAN_MIN  (-58.8f)
#define GYRO_CAN_MAX   (34.88f)
#define GYRO_CAN_MIN   (-34.88f)
#define PITCH_CAN_MAX  (90.0f)
#define PITCH_CAN_MIN  (-90.0f)
#define ROLL_CAN_MAX   (180.0f)
#define ROLL_CAN_MIN   (-180.0f)
#define YAW_CAN_MAX    (180.0f)
#define YAW_CAN_MIN    (-180.0f)
#define TEMP_MIN       (0.0f)
#define TEMP_MAX       (60.0f)
#define Quaternion_MIN (-1.0f)
#define Quaternion_MAX (1.0f)

typedef struct
{
    float pitch;
    float roll;
    float yaw;

    float gyro[3];
    float accel[3];

    float q[4];

    float cur_temp;

} imu_t;

typedef struct
{
    CANInstance *can_ins; // CAN实例
    imu_t bim088_data;
} DmBIM088Instance;

DmBIM088Instance *DmBIM088_Init(void);
void IMUTask(void);
void ImuUpdate(void);
#endif // DMBIM088_H