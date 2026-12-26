/*
 * STM32L476RG port for a CubeMX/CubeIDE generated HAL application.
 * Generate ADC1, USART1 (modem), USART2 (debug), RTC wake-up interrupt.
 * See README.md for pin setup and main.c integration.
 */
#include "stm32_port.h"
#include "sensor_node.h"
#include <stdio.h>
#include <string.h>

/* Edit these for your operator, lab broker and sensor calibration.
 * Provision a certificate-verified BG95 TLS context if using a public network.
 * An invalid default hostname intentionally prevents accidental uploads.
 */
#ifndef SENSOR_APN
#define SENSOR_APN "CHANGE_ME"
#endif
#ifndef SENSOR_MQTT_HOST
#define SENSOR_MQTT_HOST "broker.example.invalid"
#endif
#ifndef SENSOR_MQTT_PORT
#define SENSOR_MQTT_PORT 1883
#endif
#ifndef SENSOR_CLIENT_ID
#define SENSOR_CLIENT_ID "stm32-soil-001"
#endif
#ifndef SENSOR_TOPIC
#define SENSOR_TOPIC "lab/soil/stm32-soil-001"
#endif
#ifndef SENSOR_TLS_CONTEXT
#define SENSOR_TLS_CONTEXT -1
#endif

enum { RX_CAP = 512 };
typedef struct {
    UART_HandleTypeDef *uart, *debug;
    ADC_HandleTypeDef *adc;
    RTC_HandleTypeDef *rtc;
    void (*restore_clock)(void);
    volatile uint16_t head, tail;
    volatile bool fault, rtc_fired;
    volatile uint8_t bytes[RX_CAP];
    uint8_t rx_byte;
} stm32_context;
static stm32_context hw;

static bool start_rx(stm32_context *h)
{
    h->head = h->tail = 0;
    h->fault = false;
    return HAL_UART_Receive_IT(h->uart, &h->rx_byte, 1) == HAL_OK;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart != hw.uart) return;
    uint16_t head = hw.head;
    uint16_t next = (uint16_t)((head + 1u) % RX_CAP);
    if (next == hw.tail) hw.fault = true;
    else {
        hw.bytes[head] = hw.rx_byte;
        hw.head = next;
    }
    if (HAL_UART_Receive_IT(uart, &hw.rx_byte, 1) != HAL_OK)
        hw.fault = true;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == hw.uart) hw.fault = true;
}

static bool uart_write(void *ctx, const uint8_t *buf, size_t count)
{
    stm32_context *h = ctx;
    if (count > UINT16_MAX) return false;
    if (h->fault) {
        (void)HAL_UART_AbortReceive(h->uart);
        if (!start_rx(h)) return false;
    }
    return HAL_UART_Transmit(h->uart, (uint8_t *)buf, (uint16_t)count, 2000) == HAL_OK;
}

static int uart_read(void *ctx, uint8_t *byte, uint32_t timeout)
{
    stm32_context *h = ctx;
    uint32_t start = HAL_GetTick();
    do {
        if (h->fault) return -1;
        if (h->head != h->tail) {
            uint16_t tail = h->tail;
            *byte = h->bytes[tail];
            h->tail = (uint16_t)((tail + 1u) % RX_CAP);
            return 1;
        }
        /* Idle core between RX and SysTick interrupts. */
        __WFI();
    } while ((uint32_t)(HAL_GetTick() - start) < timeout);
    return 0;
}

static uint32_t ticks(void *ctx) { (void)ctx; return HAL_GetTick(); }
static void delay_ms(void *ctx, uint32_t ms) { (void)ctx; HAL_Delay(ms); }

static bool adc_read(void *ctx, uint16_t *value)
{
    stm32_context *h = ctx;
    if (HAL_ADC_Start(h->adc) != HAL_OK) return false;
    HAL_StatusTypeDef status = HAL_ADC_PollForConversion(h->adc, 100);
    if (status == HAL_OK) *value = (uint16_t)HAL_ADC_GetValue(h->adc);
    (void)HAL_ADC_Stop(h->adc);
    return status == HAL_OK;
}

void HAL_RTCEx_WakeUpTimerEventCallback(RTC_HandleTypeDef *rtc)
{
    if (rtc == hw.rtc) hw.rtc_fired = true;
}

static void sleep_seconds(void *ctx, uint32_t seconds)
{
    stm32_context *h = ctx;
    if (seconds == 0 || seconds > 65536) return;
    (void)HAL_UART_AbortReceive(h->uart);
    h->rtc_fired = false;
    if (HAL_RTCEx_DeactivateWakeUpTimer(h->rtc) != HAL_OK ||
        HAL_RTCEx_SetWakeUpTimer_IT(h->rtc, seconds - 1,
                                    RTC_WAKEUPCLOCK_CK_SPRE_16BITS) != HAL_OK) {
        /* Retain periodic behavior if the RTC was not configured correctly. */
        HAL_Delay(seconds * 1000u);
    } else {
        HAL_SuspendTick();
        /* Non-RTC interrupts can wake STOP2 early; resume waiting if they do. */
        do {
            __disable_irq();
            if (!h->rtc_fired)
                HAL_PWREx_EnterSTOP2Mode(PWR_STOPENTRY_WFI);
            __enable_irq();
        } while (!h->rtc_fired);
        HAL_ResumeTick();
        h->restore_clock();
        (void)HAL_RTCEx_DeactivateWakeUpTimer(h->rtc);
    }
    if (!start_rx(h)) h->fault = true;
}

static void log_message(stm32_context *h, const char *msg)
{
    if (h->debug)
        (void)HAL_UART_Transmit(h->debug, (uint8_t *)msg, (uint16_t)strlen(msg), 500);
}

void sensor_stm32_run(UART_HandleTypeDef *modem_uart, ADC_HandleTypeDef *adc,
                      RTC_HandleTypeDef *rtc, UART_HandleTypeDef *debug_uart,
                      void (*restore_system_clock)(void))
{
    hw = (stm32_context){.uart = modem_uart, .debug = debug_uart,
        .adc = adc, .rtc = rtc, .restore_clock = restore_system_clock};

    const sensor_config cfg = {
        .apn = SENSOR_APN, .broker = SENSOR_MQTT_HOST,
        .port = SENSOR_MQTT_PORT, .client_id = SENSOR_CLIENT_ID,
        .topic = SENSOR_TOPIC, .tls_context = SENSOR_TLS_CONTEXT,
        .adc_dry = 3000, .adc_wet = 1200, .report_seconds = 60,
    };
    const sensor_io io = {
        .ctx = &hw, .write = uart_write, .read = uart_read, .ticks = ticks,
        .delay = delay_ms, .read_adc = adc_read, .sleep_seconds = sleep_seconds,
    };
    sensor_node node;
    if (!modem_uart || !adc || !rtc || !restore_system_clock ||
        !strcmp(cfg.apn, "CHANGE_ME") ||
        !strcmp(cfg.broker, "broker.example.invalid") || !sensor_init(&node, &io, &cfg)) {
        log_message(&hw, "Configure the APN/broker and HAL peripherals first.\r\n");
        return;
    }
    if (!start_rx(&hw) ||
        HAL_ADCEx_Calibration_Start(adc, ADC_SINGLE_ENDED) != HAL_OK) {
        log_message(&hw, "ADC calibration or modem UART startup failed.\r\n");
        return;
    }

    for (;;) {
        sensor_result result = sensor_report(&node);
        char msg[100];
        (void)snprintf(msg, sizeof(msg), "seq=%lu: %s\r\n",
                       (unsigned long)node.sequence, sensor_result_name(result));
        log_message(&hw, msg);
        sensor_wait(&node, result);
    }
}
