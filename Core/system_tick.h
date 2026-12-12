#ifndef SYSTEM_TICK_H
#define SYSTEM_TICK_H

#include <stdbool.h>
#include <stdint.h>

#define SYSTEM_TICK_PERIOD_MS       (20U)

/* Call after SYSCFG_DL_init(). Global interrupts are enabled by the caller. */
void SystemTick_Init(void);

/* Monotonic millisecond time base. Unsigned subtraction is safe across wrap. */
uint32_t SystemTick_GetMilliseconds(void);

/* Consume the pending cooperative task flags set by TIMG0_IRQHandler. */
bool SystemTick_Take20ms(void);
bool SystemTick_Take100ms(void);

#endif /* SYSTEM_TICK_H */
