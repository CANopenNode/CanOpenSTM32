/*
 * CO_app_LSS.h
 *
 * Change of the CAN bit rate by the LSS master, see CO_app_LSS.c
 */

#ifndef CANOPENSTM32_CO_APP_LSS_H_
#define CANOPENSTM32_CO_APP_LSS_H_

#include "CO_app_STM32.h"

#ifdef __cplusplus
extern "C" {
#endif

#if CO_STM32_LSS_BITRATE
/* Call after each CO_LSSinit(), before CAN is started */
void canopen_lss_init(CANopenNodeSTM32* canopenSTM32);
/* Call before CO_process(). If it returns true, bit rate switch is in progress and CO_process() must not be called */
bool_t canopen_lss_process(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* CANOPENSTM32_CO_APP_LSS_H_ */
