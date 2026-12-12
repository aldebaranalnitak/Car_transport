#include "button.h"

#include "../Core/system_tick.h"
#include "ti_msp_dl_config.h"

#define BUTTON_DEBOUNCE_SAMPLES    (2U)

typedef struct {
    uint8_t stable_pressed;
    uint8_t candidate_pressed;
    uint8_t candidate_samples;
    uint32_t press_event;
} button_state_t;

static button_state_t s_s1;
static button_state_t s_s2;
static uint32_t s_last_sample_ms;
static uint32_t s_events;

static uint8_t Button_ReadS1Pressed(void)
{
    return (DL_GPIO_readPins(GPIO_SWITCH_S1_PORT,
                             GPIO_SWITCH_S1_S1_PIN) != 0U) ? 1U : 0U;
}

static uint8_t Button_ReadS2Pressed(void)
{
    return (DL_GPIO_readPins(GPIO_SWITCH_S2_PORT,
                             GPIO_SWITCH_S2_S2_PIN) == 0U) ? 1U : 0U;
}

static void Button_InitializeState(button_state_t *state, uint8_t pressed,
                                   uint32_t press_event)
{
    state->stable_pressed = pressed;
    state->candidate_pressed = pressed;
    state->candidate_samples = BUTTON_DEBOUNCE_SAMPLES;
    state->press_event = press_event;
}

static void Button_Debounce(button_state_t *state, uint8_t raw_pressed)
{
    if (raw_pressed != state->candidate_pressed) {
        state->candidate_pressed = raw_pressed;
        state->candidate_samples = 1U;
        return;
    }

    if (state->candidate_samples < BUTTON_DEBOUNCE_SAMPLES) {
        state->candidate_samples++;
    }

    if ((state->candidate_samples >= BUTTON_DEBOUNCE_SAMPLES) &&
        (state->stable_pressed != state->candidate_pressed)) {
        state->stable_pressed = state->candidate_pressed;
        if (state->stable_pressed != 0U) {
            s_events |= state->press_event;
        }
    }
}

void Button_Init(void)
{
    Button_InitializeState(&s_s1, Button_ReadS1Pressed(),
                           BUTTON_EVENT_S1_PRESSED);
    Button_InitializeState(&s_s2, Button_ReadS2Pressed(),
                           BUTTON_EVENT_S2_PRESSED);
    s_last_sample_ms = 0U;
    s_events = BUTTON_EVENT_NONE;
}

void Button_Update(uint32_t now_ms)
{
    if ((uint32_t)(now_ms - s_last_sample_ms) < SYSTEM_TICK_PERIOD_MS) {
        return;
    }

    s_last_sample_ms = now_ms;
    Button_Debounce(&s_s1, Button_ReadS1Pressed());
    Button_Debounce(&s_s2, Button_ReadS2Pressed());
}

uint32_t Button_TakeEvents(void)
{
    uint32_t events = s_events;
    s_events = BUTTON_EVENT_NONE;
    return events;
}

bool Button_IsS2Pressed(void)
{
    return s_s2.stable_pressed != 0U;
}
