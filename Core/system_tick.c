#include "system_tick.h"

#include "ti_msp_dl_config.h"

#define SYSTEM_TICK_100MS_DIVISOR  (5U)

static volatile uint32_t s_milliseconds;
static volatile uint8_t s_pending_20ms;
static volatile uint8_t s_pending_100ms;
static volatile uint8_t s_tick_divider;

void TIMG0_IRQHandler(void)
{
    DL_Timer_clearInterruptStatus(TIMER_0_INST, DL_TIMER_INTERRUPT_ZERO_EVENT);

    s_milliseconds += SYSTEM_TICK_PERIOD_MS;
    s_pending_20ms = 1U;

    s_tick_divider++;
    if (s_tick_divider >= SYSTEM_TICK_100MS_DIVISOR) {
        s_tick_divider = 0U;
        s_pending_100ms = 1U;
    }
}

void SystemTick_Init(void)
{
    s_milliseconds = 0U;
    s_pending_20ms = 0U;
    s_pending_100ms = 0U;
    s_tick_divider = 0U;

    DL_Timer_clearInterruptStatus(TIMER_0_INST, DL_TIMER_INTERRUPT_ZERO_EVENT);
    NVIC_ClearPendingIRQ(TIMER_0_INST_INT_IRQN);
    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);
    DL_TimerG_startCounter(TIMER_0_INST);
}

uint32_t SystemTick_GetMilliseconds(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t milliseconds = s_milliseconds;
    __set_PRIMASK(primask);
    return milliseconds;
}

bool SystemTick_Take20ms(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    bool pending = (s_pending_20ms != 0U);
    s_pending_20ms = 0U;
    __set_PRIMASK(primask);
    return pending;
}

bool SystemTick_Take100ms(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    bool pending = (s_pending_100ms != 0U);
    s_pending_100ms = 0U;
    __set_PRIMASK(primask);
    return pending;
}
