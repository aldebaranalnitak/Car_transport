#ifndef BUTTON_H
#define BUTTON_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    BUTTON_EVENT_NONE       = 0U,
    BUTTON_EVENT_S1_PRESSED = (1U << 0),
    BUTTON_EVENT_S2_PRESSED = (1U << 1),
} button_event_t;

/* Call after SYSCFG_DL_init(). It samples the initial state without events. */
void Button_Init(void);

/* Non-blocking service. Call from the main loop with the system time base. */
void Button_Update(uint32_t now_ms);

/* Return and clear the accumulated button edge events. */
uint32_t Button_TakeEvents(void);
bool Button_IsS2Pressed(void);

#endif /* BUTTON_H */

