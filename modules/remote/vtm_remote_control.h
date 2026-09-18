#ifndef VTM_REMOTE_CONTROL_H
#define VTM_REMOTE_CONTROL_H

#include "remote_control.h"

RC_ctrl_t *VTMRemoteControlInit(UART_HandleTypeDef *rc_usart_handle);
uint8_t VTMRemoteControlIsOnline(void);

#endif
