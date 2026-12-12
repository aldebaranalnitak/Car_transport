#include "encoder.h"

#include "../Config/drive_config.h"
#include "ti_msp_dl_config.h"

static volatile int32_t s_left_count;
static volatile int32_t s_right_count;

static uint32_t Encoder_EnterCritical(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void Encoder_ExitCritical(uint32_t primask)
{
    __set_PRIMASK(primask);
}

/*
 * A-phase is the only interrupt source. At every A edge, B tells the
 * quadrature direction. A != B and A == B are opposite directions.
 */
static int8_t Encoder_DecodeAEdge(GPIO_Regs *port,
                                  uint32_t phase_a_pin,
                                  uint32_t phase_b_pin)
{
    uint8_t phase_a = (DL_GPIO_readPins(port, phase_a_pin) != 0U) ? 1U : 0U;
    uint8_t phase_b = (DL_GPIO_readPins(port, phase_b_pin) != 0U) ? 1U : 0U;

    return (phase_a != phase_b) ? 1 : -1;
}

static void Encoder_UpdateLeft(void)
{
    int8_t step = Encoder_DecodeAEdge(GPIO_ENCODER_LEFT_PORT,
                                      GPIO_ENCODER_LEFT_PHASE_AL_PIN,
                                      GPIO_ENCODER_LEFT_PHASE_BL_PIN);
    s_left_count += (int32_t)(step * ENCODER_LEFT_POLARITY);
}

static void Encoder_UpdateRight(void)
{
    int8_t step = Encoder_DecodeAEdge(GPIO_ENCODER_RIGHT_PORT,
                                      GPIO_ENCODER_RIGHT_PHASE_AR_PIN,
                                      GPIO_ENCODER_RIGHT_PHASE_BR_PIN);
    s_right_count += (int32_t)(step * ENCODER_RIGHT_POLARITY);
}

void GROUP1_IRQHandler(void)
{
    uint32_t right_pending = DL_GPIO_getEnabledInterruptStatus(
        GPIO_ENCODER_RIGHT_PORT, GPIO_ENCODER_RIGHT_PHASE_AR_PIN);
    if (right_pending != 0U) {
        DL_GPIO_clearInterruptStatus(GPIO_ENCODER_RIGHT_PORT, right_pending);
        Encoder_UpdateRight();
    }

    uint32_t left_pending = DL_GPIO_getEnabledInterruptStatus(
        GPIO_ENCODER_LEFT_PORT, GPIO_ENCODER_LEFT_PHASE_AL_PIN);
    if (left_pending != 0U) {
        DL_GPIO_clearInterruptStatus(GPIO_ENCODER_LEFT_PORT, left_pending);
        Encoder_UpdateLeft();
    }
}

void Encoder_Init(void)
{
    Encoder_Reset();

    DL_GPIO_clearInterruptStatus(GPIO_ENCODER_RIGHT_PORT,
                                 GPIO_ENCODER_RIGHT_PHASE_AR_PIN);
    DL_GPIO_clearInterruptStatus(GPIO_ENCODER_LEFT_PORT,
                                 GPIO_ENCODER_LEFT_PHASE_AL_PIN);

    NVIC_ClearPendingIRQ(GPIO_ENCODER_RIGHT_INT_IRQN);
    NVIC_ClearPendingIRQ(GPIO_ENCODER_LEFT_INT_IRQN);
    NVIC_EnableIRQ(GPIO_ENCODER_RIGHT_INT_IRQN);
    NVIC_EnableIRQ(GPIO_ENCODER_LEFT_INT_IRQN);
}

void Encoder_Read(encoder_counts_t *counts)
{
    if (counts == 0) {
        return;
    }

    uint32_t primask = Encoder_EnterCritical();
    counts->left = s_left_count;
    counts->right = s_right_count;
    Encoder_ExitCritical(primask);
}

void Encoder_Reset(void)
{
    uint32_t primask = Encoder_EnterCritical();
    s_left_count = 0;
    s_right_count = 0;
    Encoder_ExitCritical(primask);
}
