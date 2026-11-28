/*******************************************************************************
 * @file    esp_at_test.c
 * @brief   Bring-up harness for the esp_at_stream transport (milestone M2.0)
 *
 * @details See esp_at_test.h. Hand-rolled MQTT 3.1.1 over plaintext, so that a
 *          pass here isolates the transport from everything built on top of it.
 *
 * @version 1.0
 ******************************************************************************/

#include "esp_at_test.h"

#ifdef TLS_AT_STREAM_BRINGUP

#include "esp_at_stream.h"
#include "ESP8266_Handler.h"        /* ESP_DEFAULT_MQTT_BROKER / _PORT       */
#include "main.h"
#include "stm32f4xx_hal.h"

#include <stdio.h>
#include <stdarg.h>
#include <string.h>

/******************************************************************************
 *                             Module Config                                  *
 ******************************************************************************/

#define T_PRINT_BUF_SZ      160U
#define T_PACKET_BUF_SZ     256U

/** MQTT keep-alive advertised in CONNECT, in seconds. */
#define T_KEEPALIVE_S       60U

/** How long to wait for a CONNACK. Generous: the broker may be doing a
 *  reverse DNS lookup on a first connection from an unknown address. */
#define T_CONNACK_TIMEOUT   10000U

/******************************************************************************
 *                          Private Variables                                 *
 ******************************************************************************/

extern UART_HandleTypeDef huart6;

static char    s_print_buf[T_PRINT_BUF_SZ];
static uint8_t s_pkt[T_PACKET_BUF_SZ];
static uint8_t s_rx[T_PACKET_BUF_SZ];

/** Transport up and associated, independent of the MQTT verdict. */
static bool    s_net_ready;

/******************************************************************************
 *                         Private Prototypes                                 *
 ******************************************************************************/

static void     say(const char *fmt, ...);
static void     say_hex(const char *label, const uint8_t *buf, uint32_t len);

static uint32_t enc_remaining_len(uint8_t *out, uint32_t len);
static uint32_t enc_string(uint8_t *out, const char *s);
static uint32_t build_connect(uint8_t *out, uint32_t out_sz);
static uint32_t build_publish(uint8_t *out, uint32_t out_sz,
                              const char *topic, const char *payload);

static bool     stage_wifi(void);
static bool     stage_tcp(void);
static bool     stage_mqtt(void);

/******************************************************************************
 *                          Public Functions                                  *
 ******************************************************************************/

bool ESP_AT_TEST_Run(void)
{
    bool ok = true;

    say("\r\n");
    say("========================================\r\n");
    say(" esp_at_stream bring-up  (milestone M2)\r\n");
    say(" broker %s:%u  (plaintext)\r\n",
        ATS_TEST_BROKER, (unsigned)ATS_TEST_PORT);
    say("========================================\r\n");

    /* ---- stage 1: transport up, module talking ---- */
    if (ATS_Init() != ATS_OK) {
        say("[FAIL] ATS_Init\r\n");
        say("       check USART2 wiring and that the legacy ESP path is\r\n");
        say("       not also running (both want this UART).\r\n");
        return false;
    }
    say("[ OK ] transport up\r\n");

    /* ---- stage 2: association ---- */
    ok = stage_wifi();
    if (!ok) {
        say("[FAIL] wifi -- everything below needs it, stopping\r\n");
        return false;
    }

    /* ---- stage 3: TCP ---- */
    ok = stage_tcp();
    if (!ok) {
        say("[FAIL] tcp\r\n");
        return false;
    }

    /* ---- stage 4: MQTT round trip ---- */
    ok = stage_mqtt();

    (void)ATS_TcpClose();

    say("----------------------------------------\r\n");
    if (ATS_HasOverflowed()) {
        /* Worth calling out separately: the round trip can still "pass" while
         * the FIFO has silently lost bytes, and that would be fatal for TLS. */
        say("[WARN] RX FIFO overflowed during the run\r\n");
        ok = false;
    }
    say("RESULT: %s\r\n", ok ? "PASS" : "FAIL");
    say("========================================\r\n\r\n");

    return ok;
}

/******************************************************************************
 *                          Private Functions                                 *
 ******************************************************************************/

/* ------------------------------- stages --------------------------------- */

static bool stage_wifi(void)
{
    char cmd[128];

    (void)ATS_Command("AT+CWMODE=1", "OK", 2000U);

    say("[ .. ] joining \"%s\" (up to 20 s)\r\n", ATS_TEST_SSID);

    (void)snprintf(cmd, sizeof(cmd), "AT+CWJAP=\"%s\",\"%s\"",
                   ATS_TEST_SSID, ATS_TEST_PASS);

    if (ATS_Command(cmd, "OK", 20000U) != ATS_OK) {
        say("[FAIL] CWJAP -- wrong credentials, or the hotspot is 5 GHz\r\n");
        say("       (the ESP-01 is 2.4 GHz only)\r\n");
        return false;
    }

    /* Logged by the line snooper, so the address shows up in the trace. */
    (void)ATS_Command("AT+CIFSR", "OK", 3000U);

    say("[ OK ] wifi associated\r\n");
    s_net_ready = true;
    return true;
}

bool ESP_AT_TEST_NetworkReady(void)
{
    return s_net_ready;
}

static bool stage_tcp(void)
{
    if (ATS_TcpOpen(ATS_TEST_BROKER, (uint16_t)ATS_TEST_PORT, 10000U)
            != ATS_OK) {
        say("[FAIL] CIPSTART -- is mosquitto listening on 0.0.0.0:%u?\r\n",
            (unsigned)ATS_TEST_PORT);
        say("       a default mosquitto.conf binds localhost only\r\n");
        return false;
    }
    say("[ OK ] tcp connected\r\n");
    return true;
}

static bool stage_mqtt(void)
{
    uint32_t len;
    int      n;
    uint32_t start;
    uint32_t got = 0U;

    /* ---- CONNECT ---- */
    len = build_connect(s_pkt, sizeof(s_pkt));
    if (len == 0U) {
        say("[FAIL] CONNECT would not fit in the packet buffer\r\n");
        return false;
    }
    say_hex("[ .. ] CONNECT", s_pkt, len);

    n = ATS_TcpWrite(s_pkt, len, 5000U);
    if (n != (int)len) {
        say("[FAIL] CONNECT write -> %d\r\n", n);
        return false;
    }

    /* ---- CONNACK ---- */
    /* Four bytes, but they can arrive split across two +IPD chunks, so
     * accumulate rather than assuming one read is enough. This is exactly the
     * reassembly a TLS record will need. */
    start = HAL_GetTick();
    while ((got < 4U) &&
           ((uint32_t)(HAL_GetTick() - start) < T_CONNACK_TIMEOUT)) {
        n = ATS_TcpRead(&s_rx[got], sizeof(s_rx) - got, 500U);
        if (n < 0) {
            say("[FAIL] CONNACK read -> %d\r\n", n);
            return false;
        }
        got += (uint32_t)n;
    }

    if (got < 4U) {
        say("[FAIL] no CONNACK (%lu bytes in %lu ms)\r\n",
            (unsigned long)got, (unsigned long)T_CONNACK_TIMEOUT);
        return false;
    }
    say_hex("[ .. ] CONNACK", s_rx, got);

    if (s_rx[0] != 0x20U) {
        say("[FAIL] expected CONNACK (0x20), got 0x%02X\r\n", s_rx[0]);
        return false;
    }
    if (s_rx[3] != 0x00U) {
        /* The broker is reachable and framing works -- this is a policy
         * rejection, which is useful information rather than a transport bug. */
        say("[FAIL] broker refused connection, return code 0x%02X\r\n", s_rx[3]);
        say("       1=bad proto 2=bad id 3=unavailable 4=bad auth 5=denied\r\n");
        return false;
    }
    say("[ OK ] MQTT connected, session present = %u\r\n",
        (unsigned)(s_rx[2] & 0x01U));

    /* ---- PUBLISH (QoS 0, no ack expected) ---- */
    len = build_publish(s_pkt, sizeof(s_pkt), ATS_TEST_TOPIC, ATS_TEST_PAYLOAD);
    if (len == 0U) {
        say("[FAIL] PUBLISH would not fit in the packet buffer\r\n");
        return false;
    }
    say_hex("[ .. ] PUBLISH", s_pkt, len);

    n = ATS_TcpWrite(s_pkt, len, 5000U);
    if (n != (int)len) {
        say("[FAIL] PUBLISH write -> %d\r\n", n);
        return false;
    }
    say("[ OK ] published to %s\r\n", ATS_TEST_TOPIC);
    say("       verify with: mosquitto_sub -h %s -t %s\r\n",
        ATS_TEST_BROKER, ATS_TEST_TOPIC);

    /* ---- DISCONNECT ---- */
    s_pkt[0] = 0xE0U;
    s_pkt[1] = 0x00U;
    (void)ATS_TcpWrite(s_pkt, 2U, 2000U);
    say("[ OK ] disconnected cleanly\r\n");

    return true;
}

/* --------------------------- MQTT encoding ------------------------------ */

/** @brief MQTT variable-length integer (1..4 bytes) */
static uint32_t enc_remaining_len(uint8_t *out, uint32_t len)
{
    uint32_t i = 0U;

    do {
        uint8_t byte = (uint8_t)(len % 128U);
        len /= 128U;
        if (len > 0U) {
            byte |= 0x80U;
        }
        out[i++] = byte;
    } while ((len > 0U) && (i < 4U));

    return i;
}

/** @brief MQTT UTF-8 string: 16-bit big-endian length, then the bytes */
static uint32_t enc_string(uint8_t *out, const char *s)
{
    uint32_t n = (uint32_t)strlen(s);

    out[0] = (uint8_t)(n >> 8);
    out[1] = (uint8_t)(n & 0xFFU);
    (void)memcpy(&out[2], s, n);
    return n + 2U;
}

static uint32_t build_connect(uint8_t *out, uint32_t out_sz)
{
    uint8_t  body[T_PACKET_BUF_SZ];
    uint32_t b = 0U;
    uint32_t hdr;
    uint32_t total;

    /* Variable header: protocol name, level, flags, keep-alive. */
    b += enc_string(&body[b], "MQTT");
    body[b++] = 0x04U;                          /* level 4 = MQTT 3.1.1     */
    body[b++] = 0x02U;                          /* clean session, no will   */
    body[b++] = (uint8_t)(T_KEEPALIVE_S >> 8);
    body[b++] = (uint8_t)(T_KEEPALIVE_S & 0xFFU);

    /* Payload: client id only. The lab broker runs allow_anonymous, so no
     * credentials are sent -- and the production ones stay off this network. */
    b += enc_string(&body[b], ATS_TEST_CLIENT_ID);

    out[0] = 0x10U;                             /* CONNECT                  */
    hdr = 1U + enc_remaining_len(&out[1], b);
    total = hdr + b;

    if (total > out_sz) {
        return 0U;
    }
    (void)memcpy(&out[hdr], body, b);
    return total;
}

static uint32_t build_publish(uint8_t *out, uint32_t out_sz,
                              const char *topic, const char *payload)
{
    uint8_t  body[T_PACKET_BUF_SZ];
    uint32_t b = 0U;
    uint32_t plen = (uint32_t)strlen(payload);
    uint32_t hdr;
    uint32_t total;

    b += enc_string(&body[b], topic);
    /* QoS 0, so there is no packet identifier -- payload follows the topic. */
    (void)memcpy(&body[b], payload, plen);
    b += plen;

    out[0] = 0x30U;                             /* PUBLISH, QoS 0, no retain */
    hdr = 1U + enc_remaining_len(&out[1], b);
    total = hdr + b;

    if (total > out_sz) {
        return 0U;
    }
    (void)memcpy(&out[hdr], body, b);
    return total;
}

/* ------------------------------ debug out ------------------------------- */

static void say(const char *fmt, ...)
{
    va_list ap;
    int     n;

    va_start(ap, fmt);
    n = vsnprintf(s_print_buf, sizeof(s_print_buf), fmt, ap);
    va_end(ap);

    if (n > 0) {
        if ((size_t)n > sizeof(s_print_buf) - 1U) {
            n = (int)(sizeof(s_print_buf) - 1U);
        }
        (void)HAL_UART_Transmit(&huart6, (uint8_t *)s_print_buf, (uint16_t)n,
                                HAL_MAX_DELAY);
    }
}

static void say_hex(const char *label, const uint8_t *buf, uint32_t len)
{
    uint32_t i;

    say("%s %lu B:", label, (unsigned long)len);
    for (i = 0U; i < len; i++) {
        say(" %02X", buf[i]);
    }
    say("\r\n");
}

#endif /* TLS_AT_STREAM_BRINGUP */
