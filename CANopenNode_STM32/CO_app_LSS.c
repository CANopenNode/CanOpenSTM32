/*
 * CO_app_LSS.c
 *
 * Change of the CAN bit rate by the LSS master (CiA 305 "configure bit timing" and "activate bit timing" services).
 *
 * At startup the bit rate from CubeMX is used, CANopenNodeSTM32::baudrate must match it. Bit rate is not stored, so it
 * returns to the startup value after power cycle or NMT reset node.
 */
#include "CO_app_LSS.h"

#if CO_STM32_LSS_BITRATE

#include <stdio.h>

/*
 * Bit timings, FILL THEM FOR YOUR CAN CLOCK: {prescaler, SJW, seg1, seg2}
 *
 * bit rate = CAN clock / (prescaler * (1 + seg1 + seg2))
 *
 * Use the same values as in CubeMX, http://www.bittiming.can-wiki.info/ can calculate them. Use {0, 0, 0, 0} for a bit
 * rate which is not supported, LSS master gets an error response for it.
 */
#ifdef CO_STM32_FDCAN_Driver
/* FDCAN clock: 64 MHz (after the FDCAN clock divider) */
#define LSS_BIT_TIMING_1000 {4, 2, 13, 2}
#define LSS_BIT_TIMING_800  {5, 2, 13, 2}
#define LSS_BIT_TIMING_500  {8, 2, 13, 2}
#define LSS_BIT_TIMING_250  {16, 2, 13, 2}
#define LSS_BIT_TIMING_125  {32, 2, 13, 2}
#define LSS_BIT_TIMING_50   {80, 2, 13, 2}
#define LSS_BIT_TIMING_20   {200, 2, 13, 2}
#define LSS_BIT_TIMING_10   {400, 2, 13, 2}
#else
/* bxCAN clock: 48 MHz (APB1) */
#define LSS_BIT_TIMING_1000 {3, CAN_SJW_2TQ, CAN_BS1_13TQ, CAN_BS2_2TQ}
#define LSS_BIT_TIMING_800  {3, CAN_SJW_2TQ, CAN_BS1_16TQ, CAN_BS2_3TQ}
#define LSS_BIT_TIMING_500  {6, CAN_SJW_2TQ, CAN_BS1_13TQ, CAN_BS2_2TQ}
#define LSS_BIT_TIMING_250  {12, CAN_SJW_2TQ, CAN_BS1_13TQ, CAN_BS2_2TQ}
#define LSS_BIT_TIMING_125  {24, CAN_SJW_2TQ, CAN_BS1_13TQ, CAN_BS2_2TQ}
#define LSS_BIT_TIMING_50   {60, CAN_SJW_2TQ, CAN_BS1_13TQ, CAN_BS2_2TQ}
#define LSS_BIT_TIMING_20   {150, CAN_SJW_2TQ, CAN_BS1_13TQ, CAN_BS2_2TQ}
#define LSS_BIT_TIMING_10   {300, CAN_SJW_2TQ, CAN_BS1_13TQ, CAN_BS2_2TQ}
#endif

typedef struct {
    uint32_t prescaler;
    uint32_t sjw;
    uint32_t seg1;
    uint32_t seg2;
} bit_timing_t;

static const struct {
    uint16_t bitRate; /* kbit/s */
    bit_timing_t timing;
} bitTimings[] = {
    {1000, LSS_BIT_TIMING_1000}, {800, LSS_BIT_TIMING_800}, {500, LSS_BIT_TIMING_500}, {250, LSS_BIT_TIMING_250},
    {125, LSS_BIT_TIMING_125},   {50, LSS_BIT_TIMING_50},   {20, LSS_BIT_TIMING_20},   {10, LSS_BIT_TIMING_10},
};

static enum {
    SWITCH_IDLE,
    SWITCH_REQUESTED,
    SWITCH_DELAY_BEFORE, /* Old bit rate, no transmission */
    SWITCH_DELAY_AFTER,  /* New bit rate, no transmission */
} switchState = SWITCH_IDLE;

static CANopenNodeSTM32* node;
static uint32_t switchTime;
static uint16_t switchDelay;                    /* ms */
static uint16_t activeBitRate = 0;              /* kbit/s, node->baudrate may be only pending */
static const bit_timing_t* activeTiming = NULL; /* NULL: bit timing from CubeMX */

static const bit_timing_t*
find_timing(uint16_t bitRate) {
    for (size_t i = 0; i < sizeof(bitTimings) / sizeof(bitTimings[0]); i++) {
        if (bitTimings[i].bitRate == bitRate && bitTimings[i].timing.prescaler != 0U) {
            return &bitTimings[i].timing;
        }
    }
    return NULL;
}

/* CAN must be stopped. HAL init changes the bit timing only, filters and interrupts set by the driver are kept */
static HAL_StatusTypeDef
set_timing(const bit_timing_t* timing) {
    can_periph_handle_t* can = node->CANHandle;

#ifdef CO_STM32_FDCAN_Driver
    can->Init.NominalPrescaler = timing->prescaler;
    can->Init.NominalSyncJumpWidth = timing->sjw;
    can->Init.NominalTimeSeg1 = timing->seg1;
    can->Init.NominalTimeSeg2 = timing->seg2;
    return HAL_FDCAN_Init(can);
#else
    can->Init.Prescaler = timing->prescaler;
    can->Init.SyncJumpWidth = timing->sjw;
    can->Init.TimeSeg1 = timing->seg1;
    can->Init.TimeSeg2 = timing->seg2;
    return HAL_CAN_Init(can);
#endif
}

static void
switch_bit_rate(void) {
    const bit_timing_t* timing = find_timing(node->baudrate);
#ifdef CO_STM32_FDCAN_Driver
    FDCAN_InitTypeDef previous = node->CANHandle->Init;
#else
    CAN_InitTypeDef previous = node->CANHandle->Init;
#endif

    if (timing == NULL) {
        node->baudrate = activeBitRate; /* Startup bit rate, which is not in the list. Nothing to change */
        return;
    }

    CO_CANsetConfigurationMode(node);
    node->canOpenStack->CANmodule->bufferInhibitFlag = false; /* HAL init drops messages waiting in the hardware */
    if (set_timing(timing) == HAL_OK) {
        activeTiming = timing;
        activeBitRate = node->baudrate;
    } else {
        /* Back to the previous bit rate */
        printf("Error: CAN bit rate %u kbit/s failed\n", (unsigned int)node->baudrate);
        node->baudrate = activeBitRate;
        node->CANHandle->Init = previous;
#ifdef CO_STM32_FDCAN_Driver
        (void)HAL_FDCAN_Init(node->CANHandle);
#else
        (void)HAL_CAN_Init(node->CANHandle);
#endif
    }
#ifdef CO_STM32_FDCAN_Driver
    (void)HAL_FDCAN_Start(node->CANHandle);
#else
    (void)HAL_CAN_Start(node->CANHandle);
#endif
}

/* LSS "configure bit timing": is bit rate supported? */
static bool_t
check_bit_rate(void* object, uint16_t bitRate) {
    (void)object;
    return find_timing(bitRate) != NULL;
}

/* LSS "activate bit timing". It is called from CO_process(), so only request the switch here */
static void
activate_bit_rate(void* object, uint16_t delay) {
    (void)object;
    switchDelay = delay;
    switchState = SWITCH_REQUESTED;
}

void
canopen_lss_init(CANopenNodeSTM32* canopenSTM32) {
    node = canopenSTM32;

    if (activeBitRate == 0U) {
        activeBitRate = node->baudrate; /* First start */
    }
    if (activeTiming != NULL) {
        (void)set_timing(activeTiming); /* Communication reset has just set the bit timing from CubeMX */
    }

    CO_LSSslave_initCkBitRateCall(node->canOpenStack->LSSslave, NULL, check_bit_rate);
    CO_LSSslave_initActBitRateCall(node->canOpenStack->LSSslave, NULL, activate_bit_rate);
}

/* CiA 305: stop transmission, wait for delay, switch, wait for delay again. CANopen objects are not touched, so the
 * node stays in LSS configuration state. */
bool_t
canopen_lss_process(void) {
    uint32_t now = HAL_GetTick();

    switch (switchState) {
        case SWITCH_REQUESTED:
            node->canOpenStack->CANmodule->CANnormal = false; /* Stops also canopen_app_interrupt() */
            switchTime = now;
            switchState = SWITCH_DELAY_BEFORE;
            break;
        case SWITCH_DELAY_BEFORE:
            if ((now - switchTime) > switchDelay) {
                switch_bit_rate();
                switchTime = now;
                switchState = SWITCH_DELAY_AFTER;
            }
            break;
        case SWITCH_DELAY_AFTER:
            if ((now - switchTime) > switchDelay) {
                node->canOpenStack->CANmodule->CANnormal = true;
                switchState = SWITCH_IDLE;
            }
            break;
        default:
            break;
    }

    return switchState != SWITCH_IDLE;
}

#endif /* CO_STM32_LSS_BITRATE */
