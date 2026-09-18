#include <stdint.h>
#include <string.h>
#include "commite.h"
#include "general_def.h"
#include "crc_ref.h"
#include "daemon.h"
#include "bsp_dwt.h"
static uint32_t feed_cnt;
float dt;
#define FRAME_LEN  43

#define FRAME_TAIL 0x0D
// #define FRAME_LEN  32
// #define FRAME_HEAD 0xFF
// #define FRAME_TAIL 0x0D
static MasterInstance master_instance_obj;
static MasterInstance *master_instance = &master_instance_obj;
static DaemonInstance *NUC_daemon;
static inline void write_u16(uint8_t *buf, uint16_t v)
{
    buf[0] = v & 0xFF;
    buf[1] = (v >> 8) & 0xFF;
}

static inline void write_u32(uint8_t *buf, uint32_t v)
{
    buf[0] = v & 0xFF;
    buf[1] = (v >> 8) & 0xFF;
    buf[2] = (v >> 16) & 0xFF;
    buf[3] = (v >> 24) & 0xFF;
}

static inline uint16_t read_u16(const uint8_t *buf)
{
    return (uint16_t)(buf[0] | (buf[1] << 8));
}

static inline uint32_t read_u32(const uint8_t *buf)
{
    return (uint32_t)(buf[0] |
                      (buf[1] << 8) |
                      (buf[2] << 16) |
                      (buf[3] << 24));
}

static inline void write_f32(uint8_t *buf, float v)
{
    memcpy(buf, &v, 4);
}

static inline float read_f32(const uint8_t *buf)
{
    float v;
    memcpy(&v, buf, 4);
    return v;
}
// 接收上位机数据解析
int parse_host_frame(const uint8_t *rx, HostCmd_t *out)
{
    out->head[0]    = rx[0];
    out->head[1]    = rx[1];
    out->mod        = rx[2];
    out->yaw        = read_f32(&rx[3]);
    out->yaw_gyro   = read_f32(&rx[7]);
    out->yaw_acc    = read_f32(&rx[11]);
    out->pitch      = read_f32(&rx[15]);
    out->pitch_gyro = read_f32(&rx[19]);
    out->pitch_acc  = read_f32(&rx[23]);
    out->crc        = read_u16(&rx[27]);

    // out->shootmod = rx[1];
    // out->pitch    = read_f32(&rx[4]);
    // out->yaw      = read_f32(&rx[8]);
    // out->distance = read_f32(&rx[12]);
    // out->nsec     = read_u32(&rx[20]);
    dt = DWT_GetDeltaT(&feed_cnt);
    return 0;
}
// 打包下位机数据发送
void pack_device_frame(uint8_t *tx, const DeviceState_t *st)
{
    // memset(tx, 0, FRAME_LEN);

    tx[0] = 'C';
    tx[1] = 'B';
    tx[2] = st->mode;
    /* pitch：弧度 */
    memcpy(&tx[3], &st->q, sizeof(float) * 4);
    memcpy(&tx[19], &st->yaw_rad, sizeof(float));
    memcpy(&tx[23], &st->yaw_gyro, sizeof(float));
    memcpy(&tx[27], &st->pitch_rad, sizeof(float));
    memcpy(&tx[31], &st->pitch_gyro, sizeof(float));
    memcpy(&tx[35], &st->shoot_rate, sizeof(float));
    memcpy(&tx[39], &st->shoot_count, sizeof(uint16_t));
    Append_CRC16_Check_Sum(tx, FRAME_LEN);

    // memset(tx, 0, FRAME_LEN);
    // tx[0] = FRAME_HEAD;
    // tx[1] = st->enemy_color;
    // write_f32(&tx[4], st->pitch);
    // write_f32(&tx[8], st->yaw);
    // tx[FRAME_LEN - 1] = FRAME_TAIL;
};
uint16_t crc_recv, crc_calc;
static void master_rx_callback(uint16_t len)
{
    if (len != 29)
        return;
    uint8_t rx_buf[29];
    if (!master_instance || !master_instance->usb_rx_buffer)
        return;
    memcpy(rx_buf, master_instance->usb_rx_buffer, 29);
    if (rx_buf[0] != 'C' || rx_buf[1] != 'B')
        return;
    if (parse_host_frame(rx_buf, &master_instance->host_cmd) != 0)
        return;
    if (NUC_daemon)
        DaemonReload(NUC_daemon);
    crc_recv = read_u16(&rx_buf[27]);
    crc_calc = Get_CRC16_Check_Sum(rx_buf, 27, 0xFFFF);

    if (master_instance->callback)
        master_instance->callback(&master_instance->host_cmd);

    // if (len != FRAME_LEN)
    //     return;
    // uint8_t rx_buf[FRAME_LEN];
    // if (!master_instance || !master_instance->usb_rx_buffer)
    //     return;
    // memcpy(rx_buf, master_instance->usb_rx_buffer, FRAME_LEN);
    // if (rx_buf[0] != FRAME_HEAD || rx_buf[FRAME_LEN - 1] != FRAME_TAIL)
    //     return;
    // if (parse_host_frame(rx_buf, &master_instance->host_cmd) != 0)
    //     return;
    // if (master_instance->callback)
    //     master_instance->callback(&master_instance->host_cmd);
}
void NUCLostCallback(void *arg)
{
    (void)arg;
    // master_instance->host_cmd.distance = -1;
    // master_instance->host_cmd.nsec         = 0;

    master_instance->host_cmd.mod        = 0;
    master_instance->host_cmd.yaw_acc    = 0;
    master_instance->host_cmd.yaw_gyro   = 0;
    master_instance->host_cmd.pitch_acc  = 0;
    master_instance->host_cmd.pitch_gyro = 0;
    // 上位机通信丢失处理,暂时先不做,后续可以加入一些状态指示或者安全措施
}
MasterInstance *MasterRegister(void)
{
    memset(master_instance, 0, sizeof(MasterInstance));

    USB_Init_Config_s usb_conf = {
        .rx_cbk = master_rx_callback};

    master_instance->usb_rx_buffer   = USBInit(usb_conf);
    Daemon_Init_Config_s daemon_conf = {
        .callback     = NUCLostCallback,
        .owner_id     = NULL,
        .reload_count = 80, // 0.08s没有收到数据,则认为丢失,重启串口接收
    };
    NUC_daemon = DaemonRegister(&daemon_conf);
    return master_instance;
}

void mastersend()
{
    static uint16_t tx_len;
    static uint8_t send_buf[FRAME_LEN];
    pack_device_frame(send_buf, &master_instance->device_state);
    tx_len = FRAME_LEN;
    USBTransmit(send_buf, tx_len);
}
