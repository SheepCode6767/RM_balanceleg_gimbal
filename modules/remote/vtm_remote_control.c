#include "vtm_remote_control.h"

#include "bsp_log.h"
#include "bsp_usart.h"
#include "daemon.h"
#include "crc_ref.h"
#include "memory.h"
#include "stdlib.h"

#define VTM_REMOTE_FRAME_SIZE 21u
#define VTM_REMOTE_HEADER_0   0xA9u
#define VTM_REMOTE_HEADER_1   0x53u

static RC_ctrl_t vtm_rc_ctrl[2];
static uint8_t vtm_rc_init_flag = 0;
static USARTInstance *vtm_usart_instance;
static DaemonInstance *vtm_daemon_instance;

// Live VT03/VT13 frames match the reflected 0x1021 / init 0xFFFF CRC variant.
static uint16_t VTMCRC16(const uint8_t *data, uint16_t length)
{
    return Get_CRC16_Check_Sum((uint8_t *)data, length, 0xFFFFu);
}

static void VTMRectifyRCJoystick(void)
{
    if (abs(vtm_rc_ctrl[TEMP].rc.rocker_r_) > 660)
        vtm_rc_ctrl[TEMP].rc.rocker_r_ = 0;
    if (abs(vtm_rc_ctrl[TEMP].rc.rocker_r1) > 660)
        vtm_rc_ctrl[TEMP].rc.rocker_r1 = 0;
    if (abs(vtm_rc_ctrl[TEMP].rc.rocker_l_) > 660)
        vtm_rc_ctrl[TEMP].rc.rocker_l_ = 0;
    if (abs(vtm_rc_ctrl[TEMP].rc.rocker_l1) > 660)
        vtm_rc_ctrl[TEMP].rc.rocker_l1 = 0;
    if (abs(vtm_rc_ctrl[TEMP].rc.dial) > 660)
        vtm_rc_ctrl[TEMP].rc.dial = 0;
}

static uint8_t VTMModeSwitchToLeftSwitch(uint8_t mode_switch)
{
    switch (mode_switch) {
        case 0u:
            return RC_SW_UP;
        case 1u:
            return RC_SW_MID;
        case 2u:
            return RC_SW_DOWN;
        default:
            return 0u;
    }
}

// VT图传没有传统右拨杆，这里用侧键近似映射，未触发侧键时默认按右拨杆下处理。
static uint8_t VTMSideButtonsToRightSwitch(uint8_t pause_pressed, uint8_t custom_right_pressed)
{
    if (pause_pressed) {
        return RC_SW_MID;
    }
    if (custom_right_pressed) {
        return RC_SW_UP;
    }
    return RC_SW_DOWN;
}

static void VTMUpdateKeyState(uint16_t key_bits)
{
    *(uint16_t *)&vtm_rc_ctrl[TEMP].key[KEY_PRESS] = key_bits;

    if (vtm_rc_ctrl[TEMP].key[KEY_PRESS].ctrl) {
        vtm_rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL] = vtm_rc_ctrl[TEMP].key[KEY_PRESS];
    } else {
        memset(&vtm_rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL], 0, sizeof(Key_t));
    }

    if (vtm_rc_ctrl[TEMP].key[KEY_PRESS].shift) {
        vtm_rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT] = vtm_rc_ctrl[TEMP].key[KEY_PRESS];
    } else {
        memset(&vtm_rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT], 0, sizeof(Key_t));
    }

    uint16_t key_now             = vtm_rc_ctrl[TEMP].key[KEY_PRESS].keys;
    uint16_t key_last            = vtm_rc_ctrl[LAST].key[KEY_PRESS].keys;
    uint16_t key_with_ctrl       = vtm_rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL].keys;
    uint16_t key_with_shift      = vtm_rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT].keys;
    uint16_t key_last_with_ctrl  = vtm_rc_ctrl[LAST].key[KEY_PRESS_WITH_CTRL].keys;
    uint16_t key_last_with_shift = vtm_rc_ctrl[LAST].key[KEY_PRESS_WITH_SHIFT].keys;

    for (uint16_t i = 0, mask = 0x1; i < 16; mask <<= 1, ++i) {
        if (i == 4 || i == 5)
            continue;

        if ((key_now & mask) && !(key_last & mask) && !(key_with_ctrl & mask) && !(key_with_shift & mask)) {
            vtm_rc_ctrl[TEMP].key_count[KEY_PRESS][i]++;
        }
        if ((key_with_ctrl & mask) && !(key_last_with_ctrl & mask)) {
            vtm_rc_ctrl[TEMP].key_count[KEY_PRESS_WITH_CTRL][i]++;
        }
        if ((key_with_shift & mask) && !(key_last_with_shift & mask)) {
            vtm_rc_ctrl[TEMP].key_count[KEY_PRESS_WITH_SHIFT][i]++;
        }
    }
}

static uint8_t VTMFrameToRC(const uint8_t *frame)
{
    if (frame[0] != VTM_REMOTE_HEADER_0 || frame[1] != VTM_REMOTE_HEADER_1) {
        return 0;
    }

    uint16_t crc_recv = (uint16_t)(frame[19] | (frame[20] << 8));
    uint16_t crc_calc = VTMCRC16(frame, VTM_REMOTE_FRAME_SIZE - 2u);
    if (crc_recv != crc_calc) {
        return 0;
    }

    uint16_t channel0            = (uint16_t)((frame[2] | (frame[3] << 8)) & 0x07FFu);
    uint16_t channel1            = (uint16_t)(((frame[3] >> 3) | (frame[4] << 5)) & 0x07FFu);
    uint16_t channel2            = (uint16_t)(((frame[4] >> 6) | (frame[5] << 2) | (frame[6] << 10)) & 0x07FFu);
    uint16_t channel3            = (uint16_t)(((frame[6] >> 1) | (frame[7] << 7)) & 0x07FFu);
    uint8_t mode_switch          = (uint8_t)((frame[7] >> 4) & 0x03u);
    uint8_t pause_pressed        = (uint8_t)((frame[7] >> 6) & 0x01u);
    uint8_t custom_left_pressed  = (uint8_t)((frame[7] >> 7) & 0x01u);
    uint8_t custom_right_pressed = (uint8_t)(frame[8] & 0x01u);
    uint16_t dial                = (uint16_t)(((frame[8] >> 1) | (frame[9] << 7)) & 0x07FFu);
    uint8_t trigger_pressed      = (uint8_t)((frame[9] >> 4) & 0x01u);
    int16_t mouse_x              = (int16_t)(frame[10] | (frame[11] << 8));
    int16_t mouse_y              = (int16_t)(frame[12] | (frame[13] << 8));
    uint8_t mouse_left_pressed   = (uint8_t)(frame[16] & 0x03u);
    uint8_t mouse_right_pressed  = (uint8_t)((frame[16] >> 2) & 0x03u);
    uint16_t key_bits            = (uint16_t)(frame[17] | (frame[18] << 8));

    vtm_rc_ctrl[TEMP].rc.rocker_r_    = (int16_t)channel0 - RC_CH_VALUE_OFFSET;
    vtm_rc_ctrl[TEMP].rc.rocker_r1    = (int16_t)channel1 - RC_CH_VALUE_OFFSET;
    vtm_rc_ctrl[TEMP].rc.rocker_l1    = (int16_t)channel2 - RC_CH_VALUE_OFFSET;
    vtm_rc_ctrl[TEMP].rc.rocker_l_    = (int16_t)channel3 - RC_CH_VALUE_OFFSET;
    vtm_rc_ctrl[TEMP].rc.dial         = (int16_t)dial - RC_CH_VALUE_OFFSET;
    vtm_rc_ctrl[TEMP].rc.switch_left  = VTMModeSwitchToLeftSwitch(mode_switch);
    vtm_rc_ctrl[TEMP].rc.switch_right = VTMSideButtonsToRightSwitch(pause_pressed, custom_right_pressed);

    VTMRectifyRCJoystick();

    vtm_rc_ctrl[TEMP].mouse.x       = mouse_x;
    vtm_rc_ctrl[TEMP].mouse.y       = mouse_y;
    vtm_rc_ctrl[TEMP].mouse.press_l = (uint8_t)(mouse_left_pressed || trigger_pressed);
    vtm_rc_ctrl[TEMP].mouse.press_r = (uint8_t)(mouse_right_pressed || custom_left_pressed);

    VTMUpdateKeyState(key_bits);
    memcpy(&vtm_rc_ctrl[LAST], &vtm_rc_ctrl[TEMP], sizeof(RC_ctrl_t));
    return 1;
}

static void VTMRemoteControlRxCallback(void)
{
    if (USARTGetLastRxLen(vtm_usart_instance) != VTM_REMOTE_FRAME_SIZE) {
        return;
    }

    if (VTMFrameToRC(vtm_usart_instance->recv_buff)) {
        DaemonReload(vtm_daemon_instance);
    }
}

static void VTMRemoteControlLostCallback(void *id)
{
    (void)id;
    memset(vtm_rc_ctrl, 0, sizeof(vtm_rc_ctrl));
    USARTServiceInit(vtm_usart_instance);
    LOGWARNING("[vtm_rc] video remote control lost");
}

RC_ctrl_t *VTMRemoteControlInit(UART_HandleTypeDef *rc_usart_handle)
{
    USART_Init_Config_s conf;
    conf.module_callback = VTMRemoteControlRxCallback;
    conf.usart_handle    = rc_usart_handle;
    conf.recv_buff_size  = VTM_REMOTE_FRAME_SIZE;
    vtm_usart_instance   = USARTRegister(&conf);

    Daemon_Init_Config_s daemon_conf = {
        .reload_count = 100,
        .callback     = VTMRemoteControlLostCallback,
        .owner_id     = NULL,
    };
    vtm_daemon_instance = DaemonRegister(&daemon_conf);

    vtm_rc_init_flag = 1;
    return vtm_rc_ctrl;
}

uint8_t VTMRemoteControlIsOnline(void)
{
    if (vtm_rc_init_flag) {
        return DaemonIsOnline(vtm_daemon_instance);
    }
    return 0;
}
