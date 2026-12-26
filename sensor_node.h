#ifndef SENSOR_NODE_H
#define SENSOR_NODE_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* All durations are milliseconds unless otherwise noted. */
typedef struct {
    void *ctx;
    bool (*write)(void *, const uint8_t *, size_t);
    /* 1: byte received; 0: timeout; -1: transport failure. */
    int (*read)(void *, uint8_t *, uint32_t timeout_ms);
    uint32_t (*ticks)(void *);
    void (*delay)(void *, uint32_t);
    bool (*read_adc)(void *, uint16_t *);
    void (*sleep_seconds)(void *, uint32_t);
} sensor_io;

typedef struct {
    const char *apn;
    const char *broker;
    uint16_t port;
    const char *client_id;
    const char *topic;
    /* 0..5: already provisioned BG95 SSL context, -1: lab cleartext. */
    int tls_context;
    uint16_t adc_dry;
    uint16_t adc_wet;
    uint32_t report_seconds;
} sensor_config;

typedef enum {
    SENSOR_OK = 0, SENSOR_BAD_CONFIG, SENSOR_ADC_ERROR,
    SENSOR_MODEM_ERROR, SENSOR_REGISTRATION_ERROR, SENSOR_DATA_ERROR,
    SENSOR_MQTT_ERROR, SENSOR_PUBLISH_ERROR
} sensor_result;

typedef struct {
    sensor_io io;
    sensor_config cfg;
    uint32_t sequence;
    uint16_t message_id;
} sensor_node;

bool sensor_init(sensor_node *, const sensor_io *, const sensor_config *);
unsigned sensor_moisture(uint16_t raw, uint16_t dry, uint16_t wet);
sensor_result sensor_report(sensor_node *);
void sensor_wait(sensor_node *, sensor_result);
const char *sensor_result_name(sensor_result);
#endif
