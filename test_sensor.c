#include "sensor_node.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef enum {
    NORMAL, NO_REGISTRATION, MQTT_REJECTED, LOST_ACK, OVERLONG_LINE, ADC_FAIL,
    PROMPT_TIMEOUT, SIM_LOCKED, STALE_CONTEXT
} scenario;

typedef struct {
    uint32_t now, slept;
    const char *response;
    size_t read_pos;
    char payload[128], reply[320];
    unsigned reg_polls, published, sessions;
    unsigned expected_length, expected_id;
    bool data_input, active;
    scenario fault;
} modem_mock;

static void reply(modem_mock *m, const char *s)
{
    m->response = s;
    m->read_pos = 0;
}

static bool write_bytes(void *ctx, const uint8_t *data, size_t count)
{
    modem_mock *m = ctx;
    char cmd[300];
    assert(count < sizeof(cmd));
    memcpy(cmd, data, count);
    cmd[count] = 0;
    if (count == 1 && data[0] == 27) {
        m->data_input = false;
        reply(m, "ERROR\r\n");
    } else if (m->data_input) {
        assert(m->expected_length == count);
        assert(count < sizeof(m->payload));
        memcpy(m->payload, data, count);
        m->payload[count] = 0;
        ++m->published;
        m->data_input = false;
        unsigned id = m->expected_id;
        if (m->fault == LOST_ACK) ++id;
        /* unrelated client and message IDs must not trigger success */
        snprintf(m->reply, sizeof(m->reply),
                 "\r\nOK\r\n+QMTPUB: 1,%u,0\r\n+QMTPUB: 0,%u,0\r\n", id, id);
        reply(m, m->reply);
    } else if (!strcmp(cmd, "AT\r")) {
        ++m->sessions;
        reply(m, "\r\nAT\r\nOK\r\n"); /* echo on first handshake */
    } else if (!strcmp(cmd, "AT+CPIN?\r")) {
        reply(m, m->fault == SIM_LOCKED ? "+CPIN: SIM PIN\r\nOK\r\n"
                                        : "+CPIN: READY\r\nOK\r\n");
    } else if (!strcmp(cmd, "AT+CEREG?\r")) {
        ++m->reg_polls;
        if (m->fault == NO_REGISTRATION || m->reg_polls == 1)
            reply(m, "+CEREG: 0,2\r\nOK\r\n");
        else
            reply(m, "+CEREG: 0,5\r\nOK\r\n");
    } else if (!strcmp(cmd, "AT+QIACT?\r")) {
        reply(m, m->active
              ? "+QIACT: 1,1,1,\"10.0.0.2\"\r\nOK\r\n" : "OK\r\n");
    } else if (!strcmp(cmd, "AT+QIACT=1\r")) {
        m->active = true;
        reply(m, "OK\r\n");
    } else if (!strcmp(cmd, "AT+QIDEACT=1\r")) {
        m->active = false;
        reply(m, "OK\r\n");
    } else if (!strncmp(cmd, "AT+QMTOPEN=", 11)) {
        assert(m->active);
        if (m->fault == OVERLONG_LINE) {
            /* The parser must discard this whole line, not match its suffix. */
            memset(m->reply, 'X', 220);
            strcpy(m->reply + 220, "+QMTOPEN: 0,0\r\nOK\r\n");
            reply(m, m->reply);
        } else {
            reply(m, m->fault == MQTT_REJECTED
                     ? "OK\r\n+QMTOPEN: 0,3\r\n" : "+QMTOPEN: 0,0\r\nOK\r\n");
        }
    } else if (!strncmp(cmd, "AT+QMTCONN=", 11)) {
        reply(m, "OK\r\n+QMTCONN: 0,0,0\r\n");
    } else if (!strncmp(cmd, "AT+QMTPUB=", 10)) {
        unsigned qos, retain;
        char topic[100];
        assert(sscanf(cmd, "AT+QMTPUB=0,%u,%u,%u,\"%99[^\"]\",%u",
                      &m->expected_id, &qos, &retain, topic, &m->expected_length) == 5);
        assert(qos == 1 && retain == 0 && !strcmp(topic, "lab/soil/test"));
        if (m->fault == PROMPT_TIMEOUT) reply(m, "");
        else {
            m->data_input = true;
            reply(m, "\r\n> ");
        }
    } else if (!strcmp(cmd, "AT+QMTDISC=0\r")) {
        reply(m, "OK\r\n+QMTDISC: 0,0\r\n");
    } else if (!strcmp(cmd, "AT+QMTCLOSE=0\r")) {
        reply(m, "OK\r\n+QMTCLOSE: 0,0\r\n");
    } else if (!strcmp(cmd, "ATE0\r") || !strcmp(cmd, "AT+CMEE=2\r") ||
               !strcmp(cmd, "AT+CFUN=1\r") || !strcmp(cmd, "AT+CFUN=0\r") ||
               !strcmp(cmd, "AT+CEREG=0\r") ||
               !strcmp(cmd, "AT+QICSGP=1,1,\"test.apn\",\"\",\"\",0\r") ||
               !strcmp(cmd, "AT+QMTCFG=\"pdpcid\",0,1\r") ||
               !strcmp(cmd, "AT+QMTCFG=\"ssl\",0,0\r")) {
        reply(m, "OK\r\n");
    } else {
        fprintf(stderr, "Unexpected command: %s\n", cmd);
        assert(0);
    }
    return true;
}

static int read_byte(void *ctx, uint8_t *byte, uint32_t timeout)
{
    modem_mock *m = ctx;
    if (!m->response || !m->response[m->read_pos]) {
        m->now += timeout;
        return 0;
    }
    *byte = (uint8_t)m->response[m->read_pos++];
    ++m->now;
    return 1;
}

static uint32_t ticks(void *ctx) { return ((modem_mock *)ctx)->now; }
static void delay(void *ctx, uint32_t ms) { ((modem_mock *)ctx)->now += ms; }
static bool adc(void *ctx, uint16_t *value)
{
    *value = 1830;
    return ((modem_mock *)ctx)->fault != ADC_FAIL;
}
static void sleep_s(void *ctx, uint32_t seconds) { ((modem_mock *)ctx)->slept = seconds; }

static sensor_config config(void)
{
    return (sensor_config){.apn = "test.apn", .broker = "broker.test",
        .port = 1883, .client_id = "test-node", .topic = "lab/soil/test",
        .tls_context = -1, .adc_dry = 3000, .adc_wet = 1200, .report_seconds = 60};
}

static sensor_io io(modem_mock *m)
{
    return (sensor_io){.ctx = m, .write = write_bytes, .read = read_byte,
        .ticks = ticks, .delay = delay, .read_adc = adc, .sleep_seconds = sleep_s};
}

static void test(scenario scenario_id, sensor_result expected)
{
    modem_mock mock = {.fault = scenario_id, .now = UINT32_MAX - 100,
                        .active = scenario_id == STALE_CONTEXT};
    sensor_node node;
    sensor_io transport = io(&mock);
    sensor_config cfg = config();
    assert(sensor_init(&node, &transport, &cfg));
    sensor_result r = sensor_report(&node);
    assert(r == expected);
    if (expected == SENSOR_OK) {
        assert(mock.published == 1 && mock.reg_polls >= 2 && !mock.active);
        assert(!strcmp(mock.payload, "{\"seq\":1,\"adc_raw\":1830,\"moisture_pct\":65}"));
    } else if (scenario_id == ADC_FAIL) {
        assert(mock.sessions == 0);
    } else {
        assert(mock.sessions == 2);
    }
    sensor_wait(&node, r);
    assert(mock.slept == (expected == SENSOR_OK ? 60u : 120u));
    printf("PASS %-25s (%s)\n", sensor_result_name(expected),
           scenario_id == STALE_CONTEXT ? "stale PDP context" :
           scenario_id == OVERLONG_LINE ? "oversized URC" :
           scenario_id == PROMPT_TIMEOUT ? "prompt timeout" :
           scenario_id == LOST_ACK ? "wrong publish message ID" : "scripted modem");
}

int main(void)
{
    assert(sensor_moisture(3000, 3000, 1200) == 0);
    assert(sensor_moisture(1200, 3000, 1200) == 100);
    assert(sensor_moisture(2100, 3000, 1200) == 50);
    assert(sensor_moisture(2100, 1200, 3000) == 50);
    assert(sensor_moisture(4095, 3000, 1200) == 0);
    assert(sensor_moisture(0, 3000, 1200) == 100);
    assert(sensor_moisture(0, 1000, 1000) == 0);

    modem_mock m = {0};
    sensor_io transport = io(&m);
    sensor_config cfg = config();
    sensor_node node;
    cfg.apn = "bad\"\r";
    assert(!sensor_init(&node, &transport, &cfg));
    cfg = config();
    cfg.adc_wet = cfg.adc_dry;
    assert(!sensor_init(&node, &transport, &cfg));
    puts("PASS calibration and config validation");

    test(NORMAL, SENSOR_OK);
    test(STALE_CONTEXT, SENSOR_OK);
    test(NO_REGISTRATION, SENSOR_REGISTRATION_ERROR);
    test(MQTT_REJECTED, SENSOR_MQTT_ERROR);
    test(OVERLONG_LINE, SENSOR_MQTT_ERROR);
    test(LOST_ACK, SENSOR_PUBLISH_ERROR);
    test(PROMPT_TIMEOUT, SENSOR_PUBLISH_ERROR);
    test(SIM_LOCKED, SENSOR_MODEM_ERROR);
    test(ADC_FAIL, SENSOR_ADC_ERROR);
    return 0;
}
