#ifndef STM32_PORT_H
#define STM32_PORT_H
#include "stm32l4xx_hal.h"

void sensor_stm32_run(UART_HandleTypeDef *modem_uart, ADC_HandleTypeDef *adc,
                      RTC_HandleTypeDef *rtc, UART_HandleTypeDef *debug_uart,
                      void (*restore_system_clock)(void));
#endif
