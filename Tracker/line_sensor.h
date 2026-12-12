/**
 * @file line_sensor.h
 * @brief UART transport and line-deviation sensing for YB-MUX04-2.0.
 *
 * Module protocol: $D,x1:0,x2:1,...,x8:1#
 * A value of 0 means that the corresponding sensor detects the line.
 * X1 is the left-most sensor and X8 is the right-most sensor.
 */

#ifndef LINE_SENSOR_H
#define LINE_SENSOR_H

#include <stdbool.h>
#include <stdint.h>

#define LINE_SENSOR_DEVIATION_LOST ((int16_t)0x7FFF)

/** Send the module's continuous digital-output command and reset state. */
void LineSensor_Init(void);

/**
 * Run communication supervision from a cooperative periodic task.
 *
 * @param now_ms Monotonic millisecond timestamp.
 */
void LineSensor_Service(uint32_t now_ms);

/**
 * Return the line-centre deviation in the range -7 to +7.
 * X1 is -7 and X8 is +7.  Returns LINE_SENSOR_DEVIATION_LOST when no
 * valid, fresh frame is available or no sensor currently sees the line.
 */
int16_t LineSensor_GetDeviation(void);

/** Return true only while valid UART frames are arriving within the timeout. */
bool LineSensor_IsCommunicationHealthy(void);

/** Return the latest validated sensor mask; bit 0 is X1 and bit 7 is X8. */
uint8_t LineSensor_GetMask(void);

/** Return the number of sensors currently detecting black, in the range 0..8. */
uint8_t LineSensor_GetActiveCount(void);

/** Return the number of complete, validated frames received since initialization. */
uint32_t LineSensor_GetFrameCount(void);

#endif /* LINE_SENSOR_H */
