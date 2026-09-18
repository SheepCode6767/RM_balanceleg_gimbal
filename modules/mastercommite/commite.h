#ifndef COMMITE_H
#define COMMITE_H
#include "bsp_usb.h"
#include "stdint.h"

typedef struct
{
    uint8_t head[2];
    uint8_t mod;
    float yaw;
    float yaw_gyro;
    float yaw_acc;
    float pitch;
    float pitch_gyro;
    float pitch_acc;
    uint16_t crc;

    // uint8_t shootmod;
    // float yaw;
    // float pitch;
    // float distance;
    // uint32_t nsec;
} HostCmd_t;
typedef struct
{
    uint8_t mode;
    float q[4];
    float pitch_rad;
    float yaw_rad; 
    float yaw_gyro;
    float pitch_gyro;
    float shoot_rate;
    uint16_t shoot_count;
    // uint8_t enemy_color;
    // float yaw;
    // float pitch;

} DeviceState_t;
typedef struct
{
    uint8_t *usb_rx_buffer;
    void (*callback)(HostCmd_t *cmd);
    DeviceState_t device_state;
    HostCmd_t host_cmd;
} MasterInstance;
void mastersend();
MasterInstance *MasterRegister(void);
#endif // COMMITE_H
