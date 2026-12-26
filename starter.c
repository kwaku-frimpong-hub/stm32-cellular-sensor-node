/* Application core: no STM32 or OS dependencies; BG95 MQTT AT transport. */
#include "sensor_node.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { LINE_CAP = 192, COMMAND_CAP = 256, REGISTRATION_POLLS = 24 };
typedef enum { MATCH_NONE, MATCH_SUCCESS, MATCH_FAILURE } match_result;
typedef match_result (*match_fn)(const char *, void *);

static bool valid_text(const char *s, size_t max, bool topic)
{
    size_t i = 0;
    if (!s || !*s) return false;
    for (; s[i]; ++i) {
        char c = s[i];
        if (i >= max) return false;
        if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
              (c >= '0' && c <= '9') || c == '.' || c == '-' ||
              c == '_' || (topic && c == '/'))) return false;
    }
    return true;
}

bool sensor_init(sensor_node *n, const sensor_io *io, const sensor_config *c)
{
    if (!n || !io || !c || !io->write || !io->read || !io->ticks ||
        !io->delay || !io->read_adc || !io->sleep_seconds ||
        !valid_text(c->apn, 64, false) || !valid_text(c->broker, 96, false) ||
        !valid_text(c->client_id, 48, false) || !valid_text(c->topic, 96, true) ||
        !c->port || c->tls_context < -1 || c->tls_context > 5 ||
        c->adc_dry == c->adc_wet || c->adc_dry > 4095 ||
        c->adc_wet > 4095 || c->report_seconds < 10 ||
        c->report_seconds > 65536) return false;
    *n = (sensor_node){.io = *io, .cfg = *c};
    return true;
}

unsigned sensor_moisture(uint16_t raw, uint16_t dry, uint16_t wet)
{
    if (dry == wet) return 0;
    int32_t percent = ((int32_t)raw - dry) * 100 / ((int32_t)wet - dry);
    return percent < 0 ? 0u : percent > 100 ? 100u : (unsigned)percent;
}

/* Read complete CRLF lines and prompts directly from the byte stream.
 * Bound the total command duration, even if unrelated URCs keep arriving.
 * Overflowed lines are discarded without treating truncated text as valid.
 * A matching asynchronous result may arrive before or after the final OK.
 */
static bool response(sensor_node *n, uint32_t timeout, bool prompt,
                     match_fn match, void *arg)
{
    char line[LINE_CAP];
    size_t used = 0;
    bool discard = false, ok = false, matched = !match;
    uint32_t start = n->io.ticks(n->io.ctx);
    while ((uint32_t)(n->io.ticks(n->io.ctx) - start) < timeout) {
        uint8_t b;
        uint32_t elapsed = n->io.ticks(n->io.ctx) - start;
        if (elapsed >= timeout) break;
        int r = n->io.read(n->io.ctx, &b, timeout - elapsed);
        if (r <= 0) return false;
        if (b == '\r') continue;
        if (prompt && b == '>' && !discard && used == 0) return true;
        if (b != '\n') {
            if (used == sizeof(line) - 1) discard = true;
            if (!discard) line[used++] = (char)b;
            continue;
        }
        if (!discard) {
            line[used] = '\0';
            if (!strcmp(line, "ERROR") || !strncmp(line, "+CME ERROR:", 11) ||
                !strncmp(line, "+CMS ERROR:", 11)) return false;
            if (!strcmp(line, "OK")) ok = true;
            if (match) {
                match_result m = match(line, arg);
                if (m == MATCH_FAILURE) return false;
                if (m == MATCH_SUCCESS) matched = true;
            }
            if (!prompt && ok && matched) return true;
        }
        used = 0;
        discard = false;
    }
    return false;
}

static bool send_text(sensor_node *n, const char *text)
{
    return n->io.write(n->io.ctx, (const uint8_t *)text, strlen(text));
}

static bool command(sensor_node *n, const char *text, uint32_t timeout,
                    bool prompt, match_fn match, void *arg)
{
    char framed[COMMAND_CAP + 2];
    int len = snprintf(framed, sizeof(framed), "%s\r", text);
    if (len <= 0 || (size_t)len >= sizeof(framed)) return false;
    return send_text(n, framed) && response(n, timeout, prompt, match, arg);
}

/* Parse a small exact prefix and integers, without reading beyond the line or
 * accepting integer overflow. Extra fields are accepted after the requested
 * ones because several BG95 URCs have optional trailing fields. */
static bool fields(const char *line, const char *prefix, int *out, size_t size)
{
    size_t prefixlen = strlen(prefix);
    if (strncmp(line, prefix, prefixlen)) return false;
    const char *p = line + prefixlen;
    for (size_t i = 0; i < size; ++i) {
        char *end;
        long value = strtol(p, &end, 10);
        if (end == p || value < -65535L || value > 65535L) return false;
        while (*end == ' ') ++end;
        if (*end != ',' && *end != '\0') return false;
        out[i] = (int)value;
        if (i + 1 < size && *end != ',') return false;
        p = *end == ',' ? end + 1 : end;
    }
    return true;
}

static match_result sim_ready(const char *line, void *arg)
{
    (void)arg;
    if (strncmp(line, "+CPIN:", 6)) return MATCH_NONE;
    return !strcmp(line, "+CPIN: READY") ? MATCH_SUCCESS : MATCH_FAILURE;
}

static match_result reg_result(const char *line, void *arg)
{
    int v[2];
    if (!fields(line, "+CEREG:", v, 2)) return MATCH_NONE;
    *(bool *)arg = v[1] == 1 || v[1] == 5;
    return MATCH_SUCCESS;
}

static match_result pdp_result(const char *line, void *arg)
{
    int v[2];
    if (fields(line, "+QIACT:", v, 2) && v[0] == 1) *(bool *)arg = v[1] == 1;
    return MATCH_NONE;
}

/* PDP query has zero or more data lines, followed by OK. */
static bool pdp_active(sensor_node *n, bool *active)
{
    *active = false;
    char line[LINE_CAP];
    size_t used = 0;
    bool discard = false;
    uint32_t start = n->io.ticks(n->io.ctx);
    if (!send_text(n, "AT+QIACT?\r")) return false;
    while ((uint32_t)(n->io.ticks(n->io.ctx) - start) < 5000) {
        uint8_t b;
        uint32_t elapsed = n->io.ticks(n->io.ctx) - start;
        if (elapsed >= 5000 || n->io.read(n->io.ctx, &b, 5000 - elapsed) <= 0)
            return false;
        if (b == '\r') continue;
        if (b != '\n') {
            if (used == sizeof(line) - 1) discard = true;
            if (!discard) line[used++] = (char)b;
            continue;
        }
        if (!discard) {
            line[used] = '\0';
            if (!strcmp(line, "OK")) return true;
            if (!strcmp(line, "ERROR") || !strncmp(line, "+CME ERROR:", 11))
                return false;
            (void)pdp_result(line, active);
        }
        used = 0;
        discard = false;
    }
    return false;
}

static match_result open_result(const char *line, void *arg)
{
    int v[2];
    (void)arg;
    if (!fields(line, "+QMTOPEN:", v, 2) || v[0] != 0) return MATCH_NONE;
    return v[1] == 0 ? MATCH_SUCCESS : MATCH_FAILURE;
}
static match_result connect_result(const char *line, void *arg)
{
    int v[3];
    (void)arg;
    if (!fields(line, "+QMTCONN:", v, 2) || v[0] != 0) return MATCH_NONE;
    if (v[1] != 0) return MATCH_FAILURE;
    if (!fields(line, "+QMTCONN:", v, 3)) return MATCH_NONE;
    return v[2] == 0 ? MATCH_SUCCESS : MATCH_FAILURE;
}

static match_result publish_result(const char *line, void *arg)
{
    int v[3];
    if (fields(line, "+QMTSTAT:", v, 2) && v[0] == 0) return MATCH_FAILURE;
    if (!fields(line, "+QMTPUB:", v, 3) || v[0] != 0 ||
        v[1] != *(uint16_t *)arg) return MATCH_NONE;
    return v[2] == 0 ? MATCH_SUCCESS : MATCH_FAILURE;
}

static match_result disconnect_result(const char *line, void *arg)
{
    int v[2];
    (void)arg;
    if (!fields(line, "+QMTDISC:", v, 2) || v[0] != 0) return MATCH_NONE;
    return v[1] == 0 ? MATCH_SUCCESS : MATCH_FAILURE;
}

static match_result close_result(const char *line, void *arg)
{
    int v[2];
    (void)arg;
    if (!fields(line, "+QMTCLOSE:", v, 2) || v[0] != 0) return MATCH_NONE;
    return v[1] == 0 ? MATCH_SUCCESS : MATCH_FAILURE;
}

static void drain(sensor_node *n)
{
    uint8_t byte;
    uint32_t start = n->io.ticks(n->io.ctx);
    while ((uint32_t)(n->io.ticks(n->io.ctx) - start) < 500 &&
           n->io.read(n->io.ctx, &byte, 20) > 0) {}
}

/* Close MQTT and deactivate the packet context best-effort, even on failure. */
static void cleanup(sensor_node *n, bool opened, bool connected, bool active)
{
    if (connected)
        (void)command(n, "AT+QMTDISC=0", 30000, false, disconnect_result, NULL);
    if (opened)
        (void)command(n, "AT+QMTCLOSE=0", 30000, false, close_result, NULL);
    if (active)
        (void)command(n, "AT+QIDEACT=1", 45000, false, NULL, NULL);
}

static bool registration(sensor_node *n)
{
    if (!command(n, "AT+CEREG=0", 5000, false, NULL, NULL)) return false;
    for (unsigned i = 0; i < REGISTRATION_POLLS; ++i) {
        bool registered = false;
        if (command(n, "AT+CEREG?", 5000, false, reg_result, &registered) &&
            registered) return true;
        if (i + 1 < REGISTRATION_POLLS) n->io.delay(n->io.ctx, 5000);
    }
    return false;
}

static sensor_result transfer(sensor_node *n, const char *payload)
{
    char text[COMMAND_CAP];
    bool opened = false, connected = false, active = false;
    sensor_result result = SENSOR_MODEM_ERROR;
    drain(n);
    if (!command(n, "AT", 2000, false, NULL, NULL) ||
        !command(n, "ATE0", 2000, false, NULL, NULL) ||
        !command(n, "AT+CMEE=2", 2000, false, NULL, NULL) ||
        !command(n, "AT+CFUN=1", 30000, false, NULL, NULL) ||
        !command(n, "AT+CPIN?", 5000, false, sim_ready, NULL)) goto done;

    result = SENSOR_REGISTRATION_ERROR;
    if (!registration(n)) goto done;

    result = SENSOR_DATA_ERROR;
    if (!pdp_active(n, &active)) goto done;
    /* Clean up a session left by a previous reset, if any. */
    if (active) {
        cleanup(n, true, true, true);
        if (!pdp_active(n, &active) || active) goto done;
    }
    (void)snprintf(text, sizeof(text), "AT+QICSGP=1,1,\"%s\",\"\",\"\",0", n->cfg.apn);
    if (!command(n, text, 5000, false, NULL, NULL)) goto done;
    active = true; /* activation might complete even if its acknowledgement is lost */
    if (!command(n, "AT+QIACT=1", 155000, false, NULL, NULL)) goto done;

    result = SENSOR_MQTT_ERROR;
    if (!command(n, "AT+QMTCFG=\"pdpcid\",0,1", 5000, false, NULL, NULL))
        goto done;
    if (n->cfg.tls_context >= 0)
        (void)snprintf(text, sizeof(text), "AT+QMTCFG=\"ssl\",0,1,%d", n->cfg.tls_context);
    else
        (void)snprintf(text, sizeof(text), "AT+QMTCFG=\"ssl\",0,0");
    if (!command(n, text, 5000, false, NULL, NULL)) goto done;
    (void)snprintf(text, sizeof(text), "AT+QMTOPEN=0,\"%s\",%u",
                   n->cfg.broker, (unsigned)n->cfg.port);
    opened = true;
    if (!command(n, text, 155000, false, open_result, NULL)) goto done;
    (void)snprintf(text, sizeof(text), "AT+QMTCONN=0,\"%s\"", n->cfg.client_id);
    connected = true;
    if (!command(n, text, 60000, false, connect_result, NULL)) goto done;

    result = SENSOR_PUBLISH_ERROR;
    if (++n->message_id == 0) n->message_id = 1;
    (void)snprintf(text, sizeof(text), "AT+QMTPUB=0,%u,1,0,\"%s\",%lu",
                   (unsigned)n->message_id, n->cfg.topic,
                   (unsigned long)strlen(payload));
    if (!command(n, text, 10000, true, NULL, NULL) || !send_text(n, payload) ||
        !response(n, 60000, false, publish_result, &n->message_id)) {
        /* Cancel a still-pending data-input mode if it failed before payload. */
        const uint8_t esc = 27;
        (void)n->io.write(n->io.ctx, &esc, 1);
        drain(n);
        goto done;
    }
    result = SENSOR_OK;
done:
    cleanup(n, opened, connected, active);
    /* Optional radio-off interval. CFUN=0 is minimum functionality, not PSM. */
    (void)command(n, "AT+CFUN=0", 30000, false, NULL, NULL);
    return result;
}

sensor_result sensor_report(sensor_node *n)
{
    if (!n || !n->io.write) return SENSOR_BAD_CONFIG;
    uint32_t sum = 0;
    for (unsigned i = 0; i < 8; ++i) {
        uint16_t raw;
        if (!n->io.read_adc(n->io.ctx, &raw) || raw > 4095) return SENSOR_ADC_ERROR;
        sum += raw;
        if (i < 7) n->io.delay(n->io.ctx, 10);
    }
    unsigned adc = (unsigned)((sum + 4) / 8);
    char payload[128];
    int len = snprintf(payload, sizeof(payload),
                       "{\"seq\":%lu,\"adc_raw\":%u,\"moisture_pct\":%u}",
                       (unsigned long)++n->sequence, adc,
                       sensor_moisture((uint16_t)adc, n->cfg.adc_dry, n->cfg.adc_wet));
    if (len < 0 || (size_t)len >= sizeof(payload)) return SENSOR_BAD_CONFIG;

    sensor_result result = SENSOR_MODEM_ERROR;
    for (unsigned attempt = 0; attempt < 2; ++attempt) {
        result = transfer(n, payload);
        if (result == SENSOR_OK) return result;
        if (!attempt) n->io.delay(n->io.ctx, 10000);
    }
    return result;
}

void sensor_wait(sensor_node *n, sensor_result result)
{
    /* Wider backoff after full cycle failure, capped by RTC timer capacity. */
    uint32_t seconds = n->cfg.report_seconds;
    if (result != SENSOR_OK) {
        if (seconds > 32768) seconds = 65536;
        else seconds *= 2;
    }
    n->io.sleep_seconds(n->io.ctx, seconds);
}

const char *sensor_result_name(sensor_result r)
{
    static const char *const names[] = {
        "ok", "bad configuration", "adc error", "modem error", "registration error",
        "packet context error", "mqtt error", "publish error"
    };
    return (unsigned)r <= (unsigned)SENSOR_PUBLISH_ERROR ? names[r] : "unknown";
}
