#include "dmbim088.h"
#include "remote_control.h"
#include "string.h"
#include "memory.h"
#include "stdlib.h"
#include "daemon.h"
#include "AHRS_middleware.h"
#include "bsp_log.h"
static CANInstance send_instance[2] = {
    [0] = {.can_handle = &hcan2, .txconf.StdId = 0x6FF, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 4, .tx_buff = {(uint8_t)0x22, (uint8_t)(0x22 >> 8), 2, 0xCC}},
    [1] = {.can_handle = &hcan2, .txconf.StdId = 0x6FF, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 4, .tx_buff = {(uint8_t)0x22, (uint8_t)(0x22 >> 8), 3, 0xCC}},
};

static DaemonInstance *bim088_daemon_instance;
void IMU_UpdateGyro(DmBIM088Instance *_instance);
void IMU_UpdateEuler(DmBIM088Instance *_instance);

static void DecodeBIM088(CANInstance *_instance)
{

    DmBIM088Instance *imu = (DmBIM088Instance *)_instance->id;

    DaemonReload(bim088_daemon_instance); // 喂狗
    switch (imu->can_ins->rx_buff[0])     // 根据can报文的第一个字节判断是哪种数据
    {
        case 2:
            IMU_UpdateGyro(imu);
            break;
        case 3:
            IMU_UpdateEuler(imu);
            break;

        default:
            break;
    }
}

DmBIM088Instance *DmBIM088_Init(void)
{
    DmBIM088Instance *instance = (DmBIM088Instance *)malloc(sizeof(DmBIM088Instance));
    memset(instance, 0, sizeof(DmBIM088Instance));

    CAN_Init_Config_s can_config = {
        .can_handle          = &hcan2,
        .tx_id               = 0x22,
        .rx_id               = 0x33,
        .can_module_callback = DecodeBIM088,
        .id                  = instance, // 将instance的地址传递给can_instance的id,以便在回调函数中使用
    };

    instance->can_ins = CANRegister(&can_config);

    // 守护进程配置
    Daemon_Init_Config_s daemon_config = {
        .reload_count = 50, // 50*10ms=500ms
        .owner_id     = instance,
        .callback     = NULL, // 可以在此处添加异常处理函数
    };
    bim088_daemon_instance = DaemonRegister(&daemon_config);

    return instance;
}

/**
************************************************************************
* @brief:      	float_to_uint: 浮点数转换为无符号整数函数
* @param[in]:   x_float:	待转换的浮点数
* @param[in]:   x_min:		范围最小值
* @param[in]:   x_max:		范围最大值
* @param[in]:   bits: 		目标无符号整数的位数
* @retval:     	无符号整数结果
* @details:    	将给定的浮点数 x 在指定范围 [x_min, x_max] 内进行线性映射，映射结果为一个指定位数的无符号整数
************************************************************************
**/
static int float_to_uint(float x_float, float x_min, float x_max, int bits)
{
    /* Converts a float to an unsigned int, given range and number of bits */
    float span   = x_max - x_min;
    float offset = x_min;
    return (int)((x_float - offset) * ((float)((1 << bits) - 1)) / span);
}
/**
************************************************************************
* @brief:      	uint_to_float: 无符号整数转换为浮点数函数
* @param[in]:   x_int: 待转换的无符号整数
* @param[in]:   x_min: 范围最小值
* @param[in]:   x_max: 范围最大值
* @param[in]:   bits:  无符号整数的位数
* @retval:     	浮点数结果
* @details:    	将给定的无符号整数 x_int 在指定范围 [x_min, x_max] 内进行线性映射，映射结果为一个浮点数
************************************************************************
**/
static float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    /* converts unsigned int to float, given range and number of bits */
    float span   = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

void IMU_UpdateAccel(DmBIM088Instance *_instance)
{
    uint16_t accel[3];

    accel[0] = _instance->can_ins->rx_buff[3] << 8 | _instance->can_ins->rx_buff[2];
    accel[1] = _instance->can_ins->rx_buff[5] << 8 | _instance->can_ins->rx_buff[4];
    accel[2] = _instance->can_ins->rx_buff[7] << 8 | _instance->can_ins->rx_buff[6];

    _instance->bim088_data.accel[0] = uint_to_float(accel[0], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
    _instance->bim088_data.accel[1] = uint_to_float(accel[1], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
    _instance->bim088_data.accel[2] = uint_to_float(accel[2], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
}

void IMU_UpdateGyro(DmBIM088Instance *_instance)
{
    uint16_t gyro[3];

    gyro[0] = _instance->can_ins->rx_buff[3] << 8 | _instance->can_ins->rx_buff[2];
    gyro[1] = _instance->can_ins->rx_buff[5] << 8 | _instance->can_ins->rx_buff[4];
    gyro[2] = _instance->can_ins->rx_buff[7] << 8 | _instance->can_ins->rx_buff[6];

    _instance->bim088_data.gyro[0] = uint_to_float(gyro[0], GYRO_CAN_MIN, GYRO_CAN_MAX, 16) * 57.3f;
    _instance->bim088_data.gyro[1] = uint_to_float(gyro[1], GYRO_CAN_MIN, GYRO_CAN_MAX, 16) * 57.3f;
    _instance->bim088_data.gyro[2] = uint_to_float(gyro[2], GYRO_CAN_MIN, GYRO_CAN_MAX, 16) * 57.3f;
}

void IMU_UpdateEuler(DmBIM088Instance *_instance)
{
    int euler[3];

    euler[0] = _instance->can_ins->rx_buff[3] << 8 | _instance->can_ins->rx_buff[2];
    euler[1] = _instance->can_ins->rx_buff[5] << 8 | _instance->can_ins->rx_buff[4];
    euler[2] = _instance->can_ins->rx_buff[7] << 8 | _instance->can_ins->rx_buff[6];

    _instance->bim088_data.pitch = uint_to_float(euler[0], PITCH_CAN_MIN, PITCH_CAN_MAX, 16);
    _instance->bim088_data.yaw   = uint_to_float(euler[1], YAW_CAN_MIN, YAW_CAN_MAX, 16);
    _instance->bim088_data.roll  = uint_to_float(euler[2], ROLL_CAN_MIN, ROLL_CAN_MAX, 16);
}

void IMU_UpdateQuaternion(DmBIM088Instance *_instance)
{
    int w = _instance->can_ins->rx_buff[1] << 6 | ((_instance->can_ins->rx_buff[2] & 0xF8) >> 2);
    int x = (_instance->can_ins->rx_buff[2] & 0x03) << 12 | (_instance->can_ins->rx_buff[3] << 4) | ((_instance->can_ins->rx_buff[4] & 0xF0) >> 4);
    int y = (_instance->can_ins->rx_buff[4] & 0x0F) << 10 | (_instance->can_ins->rx_buff[5] << 2 | (_instance->can_ins->rx_buff[6] & 0xC0) >> 6);
    int z = (_instance->can_ins->rx_buff[6] & 0x3F) << 8 | _instance->can_ins->rx_buff[7];

    _instance->bim088_data.q[0] = uint_to_float(w, Quaternion_MIN, Quaternion_MAX, 14);
    _instance->bim088_data.q[1] = uint_to_float(x, Quaternion_MIN, Quaternion_MAX, 14);
    _instance->bim088_data.q[2] = uint_to_float(y, Quaternion_MIN, Quaternion_MAX, 14);
    _instance->bim088_data.q[3] = uint_to_float(z, Quaternion_MIN, Quaternion_MAX, 14);
}

void IMUgetgyro()
{
    CANTransmit(&send_instance[0], 1);
}

void IMUgeteuler()
{
    CANTransmit(&send_instance[1], 1);
}

void ImuUpdate(void)
{
    static uint8_t cnt = 0;
    cnt++;
    if (cnt % 2 == 0) {
        IMUgeteuler();
    } else {
        IMUgetgyro();
    }
}
