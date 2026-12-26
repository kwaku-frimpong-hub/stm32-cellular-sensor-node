/*
 * STM32 cellular soil-moisture node: portable host-side starter.
 * Platform functions below are MOCKS, not STM32 hardware drivers.
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <assert.h>

#define MAX_ATTEMPTS 3u
#define REPORT_INTERVAL_MS 60000u

/* Example calibration values; determine these for the physical sensor. */
#define ADC_DRY 3000u
#define ADC_WET 1200u

static unsigned moisture_percent(uint16_t adc)
{
    if (adc >= ADC_DRY)
        return 0u;
    if (adc <= ADC_WET)
        return 100u;
    return (unsigned)((ADC_DRY - adc) * 100u / (ADC_DRY - ADC_WET));
}

/* Parse a synchronous +CEREG: <n>,<stat> registration query response.
 * Status 1 = home network, 5 = roaming. Unsolicited notifications and
 * the complete modem parser remain TODOs.
 */
static bool network_registered(const char *response)
{
    const char *line = strstr(response, "+CEREG:");
    int mode, status;
    return line != NULL &&
           sscanf(line, "+CEREG: %d,%d", &mode, &status) == 2 &&
           (status == 1 || status == 5);
}

/* ----- Host mock platform; replace these with actual STM32/HAL I/O. ----- */

static uint16_t platform_read_adc(void)
{
    /* TODO: initialize and read the appropriate ADC channel. */
    return 1830u;
}

static bool platform_modem_exchange(const char *command, char *response,
                                    size_t capacity)
{
    static unsigned registration_checks;
    const char *reply;

    /* TODO: UART TX/RX, bounded receive buffer, timeout, and line framing. */
    printf("MOCK modem TX: %s\n", command);
    if (strcmp(command, "AT") == 0) {
        reply = "OK\r\n";
    } else if (strcmp(command, "AT+CEREG?") == 0) {
        reply = ++registration_checks == 1u
            ? "+CEREG: 0,2\r\nOK\r\n"
            : "+CEREG: 0,1\r\nOK\r\n";
    } else {
        return false;
    }
    int written = snprintf(response, capacity, "%s", reply);
    return written >= 0 && (size_t)written < capacity;
}

static bool platform_publish(const char *payload)
{
    /* TODO: configure modem PDP/APN and HTTPS/MQTT transport. */
    printf("MOCK telemetry: %s\n", payload);
    return true;
}

static void platform_sleep_ms(uint32_t duration_ms)
{
    /* TODO: RTC wake-up plus STM32 STOP mode and modem power management. */
    printf("MOCK sleep: %lu ms\n", (unsigned long)duration_ms);
}

/* ----- Portable application logic. ----- */

static bool ensure_network(void)
{
    char response[96];

    if (!platform_modem_exchange("AT", response, sizeof(response)) ||
        strcmp(response, "OK\r\n") != 0)
        return false;

    for (unsigned attempt = 0u; attempt < MAX_ATTEMPTS; ++attempt) {
        if (platform_modem_exchange("AT+CEREG?", response, sizeof(response)) &&
            network_registered(response))
            return true;
        if (attempt + 1u < MAX_ATTEMPTS)
            platform_sleep_ms(1000u << attempt);
    }
    return false;
}

static bool report_once(void)
{
    uint16_t raw = platform_read_adc();
    char payload[96];
    int written = snprintf(payload, sizeof(payload),
                           "{\"adc_raw\":%u,\"moisture_pct\":%u}",
                           (unsigned)raw, moisture_percent(raw));

    if (written < 0 || (size_t)written >= sizeof(payload))
        return false;

    if (!ensure_network()) {
        puts("Network unavailable; defer reporting until next wake.");
        return false;
    }

    return platform_publish(payload);
}

int main(void)
{
    /* Small sanity tests for portable application logic. */
    assert(moisture_percent(ADC_DRY) == 0u);
    assert(moisture_percent(ADC_WET) == 100u);
    assert(moisture_percent(2100u) == 50u);
    assert(moisture_percent(4095u) == 0u);
    assert(moisture_percent(0u) == 100u);
    assert(network_registered("+CEREG: 0,1\r\nOK\r\n"));
    assert(network_registered("+CEREG: 0,5\r\nOK\r\n"));
    assert(!network_registered("+CEREG: 0,2\r\nOK\r\n"));
    assert(!network_registered("ERROR\r\n"));

    puts("Host demonstration (no physical hardware)");
    bool sent = report_once();
    platform_sleep_ms(REPORT_INTERVAL_MS);
    return sent ? 0 : 1;
}
