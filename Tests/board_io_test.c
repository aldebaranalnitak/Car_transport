#include "board_io_test.h"
#include "ti_msp_dl_config.h"

/* SysConfig 已将 CPU 时钟设为 80 MHz；此值对应约 20 ms 的按键去抖时间。 */
#define BUTTON_DEBOUNCE_CYCLES (1600000U)

typedef enum {
    LED2_RED,
    LED2_GREEN,
    LED2_BLUE,
} Led2Color;

static Led2Color gLed2Color = LED2_RED;
static bool gS1ReleasedLevel = true;
static bool gS1Armed = false;
static bool gS2PreviouslyPressed = false;

static bool readPinLevel(GPIO_Regs *port, uint32_t pin)
{
    return (DL_GPIO_readPins(port, pin) != 0U);
}

static bool isButtonPressed(GPIO_Regs *port, uint32_t pin)
{
    return !readPinLevel(port, pin);
}

static void uartWrite(const char *text)
{
    while (*text != '\0') {
        DL_UART_Main_transmitDataBlocking(UART_0_INST, (uint8_t)*text++);
    }
}

static void setLed2Color(Led2Color color)
{
    DL_GPIO_clearPins(GPIO_LED2_BLUE_PORT, GPIO_LED2_BLUE_LED2_BLUE_PIN);
    DL_GPIO_clearPins(GPIO_LED2_RED_PORT, GPIO_LED2_RED_LED2_RED_PIN);
    DL_GPIO_clearPins(GPIO_LED2_GREEN_PORT, GPIO_LED2_GREEN_LED2_GREEN_PIN);

    switch (color) {
    case LED2_RED:
        DL_GPIO_setPins(GPIO_LED2_RED_PORT, GPIO_LED2_RED_LED2_RED_PIN);
        break;
    case LED2_GREEN:
        DL_GPIO_setPins(GPIO_LED2_GREEN_PORT, GPIO_LED2_GREEN_LED2_GREEN_PIN);
        break;
    case LED2_BLUE:
        DL_GPIO_setPins(GPIO_LED2_BLUE_PORT, GPIO_LED2_BLUE_LED2_BLUE_PIN);
        break;
    default:
        break;
    }
}

void BoardIoTest_init(void)
{
    SYSCFG_DL_init();
    setLed2Color(gLed2Color);
    delay_cycles(BUTTON_DEBOUNCE_CYCLES);
    gS1ReleasedLevel = readPinLevel(GPIO_SWITCH_S1_PORT, GPIO_SWITCH_S1_S1_PIN);
    gS1Armed = true;
    uartWrite("HelloWorld\r\n");
    uartWrite(gS1ReleasedLevel ? "S1 idle: HIGH\r\n" : "S1 idle: LOW\r\n");
}

void BoardIoTest_run(void)
{
    bool s2Pressed = isButtonPressed(GPIO_SWITCH_S2_PORT, GPIO_SWITCH_S2_S2_PIN);

    if (gS1Armed &&
        readPinLevel(GPIO_SWITCH_S1_PORT, GPIO_SWITCH_S1_S1_PIN) != gS1ReleasedLevel) {
        delay_cycles(BUTTON_DEBOUNCE_CYCLES);
        if (readPinLevel(GPIO_SWITCH_S1_PORT, GPIO_SWITCH_S1_S1_PIN) != gS1ReleasedLevel) {
            gLed2Color = (Led2Color)((gLed2Color + 1U) % 3U);
            setLed2Color(gLed2Color);
            uartWrite("Hello Switch1\r\n");
            gS1Armed = false;
        }
    } else if (!gS1Armed &&
               readPinLevel(GPIO_SWITCH_S1_PORT, GPIO_SWITCH_S1_S1_PIN) == gS1ReleasedLevel) {
        delay_cycles(BUTTON_DEBOUNCE_CYCLES);
        if (readPinLevel(GPIO_SWITCH_S1_PORT, GPIO_SWITCH_S1_S1_PIN) == gS1ReleasedLevel) {
            gS1Armed = true;
        }
    }

    if (s2Pressed && !gS2PreviouslyPressed) {
        delay_cycles(BUTTON_DEBOUNCE_CYCLES);
        if (isButtonPressed(GPIO_SWITCH_S2_PORT, GPIO_SWITCH_S2_S2_PIN)) {
            DL_GPIO_togglePins(GPIO_LED1_PORT, GPIO_LED1_LED1_PIN);
            uartWrite("HelloWorld\r\n");
        }
    }

    gS2PreviouslyPressed = s2Pressed;
}
