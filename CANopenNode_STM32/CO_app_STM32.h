/*
 * CO_app_STM32.h
 *
 *  Created on: Aug 7, 2022
 *      Author: hamed
 */

#ifndef CANOPENSTM32_CO_APP_STM32_H_
#define CANOPENSTM32_CO_APP_STM32_H_

#include "CANopen.h"
#include "main.h"

/* Set to 1 (compiler symbol) to let the LSS master change the CAN bit rate. Fill also the bit timings in CO_app_LSS.c
 */
#ifndef CO_STM32_LSS_BITRATE
#define CO_STM32_LSS_BITRATE 0
#endif

/* CANHandle : Pass in the CAN Handle to this function and it wil be used for all CAN Communications. It can be FDCan or
 CAN
 * and CANOpenSTM32 Driver will take of care of handling that
 * HWInitFunction : Pass in the function that initialize the CAN peripheral, usually MX_CAN_Init
 * timerHandle : Pass in the timer that is going to be used for generating 1ms interrupt for tmrThread function,
 * please note that CANOpenSTM32 Library will override HAL_TIM_PeriodElapsedCallback function, if you also need this
 function
 * in your codes, please take required steps

 */

#ifdef __cplusplus
extern "C" {
#endif

#if CO_STM32_FDCAN_Driver
typedef FDCAN_HandleTypeDef can_periph_handle_t;
#else  /* CO_STM32_FDCAN_Driver */
typedef CAN_HandleTypeDef can_periph_handle_t;
#endif /* CO_STM32_FDCAN_Driver */

typedef struct {
    uint8_t desiredNodeID; /*This is the Node ID that you ask the CANOpen stack to assign to your device, although it
                            * might not always be the final NodeID, after calling canopen_app_init() you should check
                            * ActiveNodeID of CANopenNodeSTM32 structure for assigned Node ID.
                            */
    uint8_t activeNodeID;  /* Assigned Node ID */
    uint16_t baudrate;     /* This is the baudrate you've set in your CubeMX Configuration */

    /*
     * Pass in the timer that is going to be used for generating 1ms interrupt for tmrThread function,
     * please note that CANOpenSTM32 Library will override HAL_TIM_PeriodElapsedCallback function, if
     * you also need this function in your codes, please take required steps
     */
    TIM_HandleTypeDef* timerHandle;

    /* Pass in the CAN Handle to this function and it wil be used for all CAN Communications. It can be FDCan or CAN
     * and CANOpenSTM32 Driver will take of care of handling that*/
    can_periph_handle_t* CANHandle;

    void (*HWInitFunction)(void); /* Pass in the function that initialize the CAN peripheral, usually MX_CAN_Init */

    uint8_t outStatusLEDGreen; // This will be updated by the stack - Use them for the LED management
    uint8_t outStatusLEDRed;   // This will be updated by the stack - Use them for the LED management
    CO_t* canOpenStack;

} CANopenNodeSTM32;

// In order to use CANOpenSTM32, you'll have it have a canopenNodeSTM32 structure somewhere in your codes, it is usually
// residing in CO_app_STM32.c
extern CANopenNodeSTM32* canopenNodeSTM32;

/* This function will initialize the required CANOpen Stack objects, allocate the memory and prepare stack for
 * communication reset*/
int canopen_app_init(CANopenNodeSTM32* canopenSTM32);
/* This function will reset the CAN communication periperhal and also the CANOpen stack variables */
int canopen_app_resetCommunication();
/* This function will check the input buffers and any outstanding tasks that are not time critical, this function should
 * be called regurarly from your code (i.e from your while(1))*/
void canopen_app_process();
/* Thread function executes in constant intervals, this function can be called from FreeRTOS tasks or Timers ********/
void canopen_app_interrupt(void);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* CANOPENSTM32_CO_APP_STM32_H_ */
