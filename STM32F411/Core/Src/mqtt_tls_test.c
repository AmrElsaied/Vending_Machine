/*******************************************************************************
 * @file    mqtt_tls_test.c
 * @brief   End-to-end TLS + wolfMQTT bring-up harness (milestone M3)
 *
 * @details See mqtt_tls_test.h.
 *
 * @version 1.0
 ******************************************************************************/

#include "mqtt_tls_test.h"

#ifdef TLS_MQTT_BRINGUP

#include "esp_at_stream.h"
#include "mqtt_transport.h"
#include "wolfssl_port.h"
#include "ESP8266_Handler.h"    /* ESP_DEFAULT_MQTT_BROKER / ESP_TLS_MQTT_PORT */
#include "main.h"
#include "stm32f4xx_hal.h"

#include <wolfssl/wolfcrypt/settings.h>
#include <wolfssl/ssl.h>
#include <wolfmqtt/mqtt_client.h>

#include <stdio.h>
#include <stdarg.h>
#include <string.h>

/******************************************************************************
 *                             Module Config                                  *
 ******************************************************************************/

#define M3_PRINT_BUF_SZ     192U

/** Per-operation timeout handed to wolfMQTT. Generous: a P-256 handshake on
 *  this part costs ~55-75 ms of arithmetic but many AT round trips, and each
 *  AT+CIPSEND is its own request/prompt/SEND OK exchange. */
#define M3_CMD_TIMEOUT_MS   8000

/** Overall deadline for MqttClient_NetConnect, which returns MQTT_CODE_CONTINUE
 *  whenever a read stalls and has to be re-driven. */
#define M3_CONNECT_DEADLINE_MS  45000U

#define M3_KEEPALIVE_S      60

/* Credentials are deliberately NOT sent. The lab broker runs
 * allow_anonymous, and the production username/password in
 * ESP8266_Handler.h have no business being transmitted to a test broker. */

/******************************************************************************
 *                          Private Variables                                 *
 ******************************************************************************/

extern UART_HandleTypeDef huart6;

static char s_print_buf[M3_PRINT_BUF_SZ];

static MqttClient  s_client;
static MqttNet     s_net;
static byte        s_tx_buf[MQTT_TRANSPORT_TX_BUF_SZ];
static byte        s_rx_buf[MQTT_TRANSPORT_RX_BUF_SZ];

/******************************************************************************
 *                         Private Prototypes                                 *
 ******************************************************************************/

static void say(const char *fmt, ...);
static int  msg_cb(MqttClient *client, MqttMessage *msg, byte new_msg,
                   byte done);

static bool stage_prereq(bool network_ready);
static bool stage_handshake(void);
static bool stage_mqtt(void);
static void report_session(void);

/******************************************************************************
 *                          Public Functions                                  *
 ******************************************************************************/

bool MQTT_TLS_TEST_Run(bool network_ready)
{
    bool     ok;
    uint32_t allocs = 0U;
    uint32_t frees  = 0U;

    say("\r\n");
    say("========================================\r\n");
    say(" TLS + wolfMQTT bring-up  (milestone M3)\r\n");
    say(" broker %s:%u  (TLS)\r\n",
        MQTT_TLS_TEST_BROKER, (unsigned)MQTT_TLS_TEST_PORT);
    say("========================================\r\n");

    if (!stage_prereq(network_ready)) {
        say("RESULT: FAIL (prerequisites)\r\n");
        return false;
    }

    ok = stage_handshake();
    if (ok) {
        ok = stage_mqtt();
    }

    /* Tear down in the right order: MQTT DISCONNECT inside the tunnel, then
     * the tunnel, then the socket. */
    (void)MqttClient_NetDisconnect(&s_client);
    MQTT_TRANSPORT_TlsCleanup(&s_client);

    say("----------------------------------------\r\n");
    MQTT_TRANSPORT_DumpPool();
    say("pool peak: %lu B of %lu\r\n",
        (unsigned long)WOLFSSL_PORT_PoolHighWater(),
        (unsigned long)WOLFSSL_PORT_POOL_SIZE);

    WOLFSSL_PORT_PoolCounts(&allocs, &frees);
    say("pool allocs %lu, frees %lu%s\r\n",
        (unsigned long)allocs, (unsigned long)frees,
        (allocs == frees) ? " (balanced)" : "  <-- LEAK");

    if (ATS_HasOverflowed()) {
        say("[WARN] receive FIFO overflowed during the run\r\n");
        ok = false;
    }

    say("RESULT: %s\r\n", ok ? "PASS" : "FAIL");
    if (ok) {
        say("\r\n");
        say("NOTE: this proves a good certificate is ACCEPTED.\r\n");
        say("      It does NOT prove a bad one is REJECTED. Still to do:\r\n");
        say("       - point at a broker with a cert from a different CA\r\n");
        say("       - point at an address absent from the cert SAN list\r\n");
        say("       - set the broker cert's notAfter into the past\r\n");
        say("      Each must FAIL the handshake. A build that trusts\r\n");
        say("      everything passes the test above perfectly.\r\n");
    }
    say("========================================\r\n\r\n");

    return ok;
}

/******************************************************************************
 *                          Private Functions                                 *
 ******************************************************************************/

/* ------------------------------- stages --------------------------------- */

static bool stage_prereq(bool network_ready)
{
    int rc;

    /* Entropy hardware and the static pool. Idempotent, so it does not matter
     * whether the crypto self-test already ran. */
    if (WOLFSSL_PORT_Init() != WOLFSSL_PORT_OK) {
        say("[FAIL] WOLFSSL_PORT_Init -- no entropy, refusing to continue\r\n");
        return false;
    }

    if (wolfSSL_Init() != WOLFSSL_SUCCESS) {
        say("[FAIL] wolfSSL_Init\r\n");
        return false;
    }
    say("[ OK ] wolfSSL initialised, pool %lu KB\r\n",
        (unsigned long)(WOLFSSL_PORT_POOL_SIZE / 1024U));

    /* Printed before anything is allocated so the layout can be checked
     * against user_settings.h. Every bucket must show a non-zero total; a zero
     * means the pool is too small to build the configured layout and
     * allocations will fail later with the pool apparently half free. */
    MQTT_TRANSPORT_DumpPool();

    if (!network_ready) {
        say("[FAIL] network not up -- run the M2 harness first, or enable\r\n");
        say("       TLS_AT_STREAM_BRINGUP so the Wi-Fi join happens\r\n");
        return false;
    }

    rc = MQTT_TRANSPORT_NetInit(&s_net);
    if (rc != MQTT_CODE_SUCCESS) {
        say("[FAIL] MQTT_TRANSPORT_NetInit -> %d\r\n", rc);
        return false;
    }

    rc = MqttClient_Init(&s_client, &s_net, msg_cb,
                         s_tx_buf, (int)sizeof(s_tx_buf),
                         s_rx_buf, (int)sizeof(s_rx_buf),
                         M3_CMD_TIMEOUT_MS);
    if (rc != MQTT_CODE_SUCCESS) {
        say("[FAIL] MqttClient_Init -> %d\r\n", rc);
        return false;
    }
    say("[ OK ] wolfMQTT client ready\r\n");

    return true;
}

static bool stage_handshake(void)
{
    uint32_t start;
    uint32_t elapsed_ms;
    int      rc;

    /* Arm the identity check before connecting. Without this the TLS callback
     * refuses to build a context at all -- deliberately. */
    MQTT_TRANSPORT_SetPeerAddress(MQTT_TLS_TEST_BROKER);

    say("[ .. ] TLS handshake to %s:%u\r\n",
        MQTT_TLS_TEST_BROKER, (unsigned)MQTT_TLS_TEST_PORT);

    start = HAL_GetTick();
    do {
        rc = MqttClient_NetConnect(&s_client,
                                   MQTT_TLS_TEST_BROKER,
                                   (word16)MQTT_TLS_TEST_PORT,
                                   M3_CMD_TIMEOUT_MS,
                                   1,                       /* use_tls */
                                   MQTT_TRANSPORT_TlsCb);
        /* CONTINUE means a read stalled mid-handshake; re-driving is normal
         * and not an error. Only the deadline ends the loop. */
    } while ((rc == MQTT_CODE_CONTINUE) &&
             ((uint32_t)(HAL_GetTick() - start) < M3_CONNECT_DEADLINE_MS));

    elapsed_ms = (uint32_t)(HAL_GetTick() - start);

    if (rc != MQTT_CODE_SUCCESS) {
        say("[FAIL] TLS handshake -> %d after %lu ms\r\n",
            rc, (unsigned long)elapsed_ms);

        if (MQTT_TRANSPORT_LastTlsError()[0] != '\0') {
            say("       %s\r\n", MQTT_TRANSPORT_LastTlsError());
        }
        if (s_client.tls.ssl != NULL) {
            int err = wolfSSL_get_error(s_client.tls.ssl, 0);
            const char *reason = wolfSSL_ERR_reason_error_string(
                                     (unsigned long)err);
            say("       wolfSSL error %d: %s\r\n",
                err, (reason != NULL) ? reason : "?");
        }
        say("       checklist: broker listening on 8883? server cert signed\r\n");
        say("       by the CA in mqtt_ca_cert.c? broker IP in its SAN list?\r\n");
        return false;
    }

    say("[ OK ] TLS up in %lu ms\r\n", (unsigned long)elapsed_ms);
    report_session();
    return true;
}

static bool stage_mqtt(void)
{
    MqttConnect connect;
    MqttPublish publish;
    int         rc;

    /* ---- CONNECT ---- */
    (void)memset(&connect, 0, sizeof(connect));
    connect.keep_alive_sec = M3_KEEPALIVE_S;
    connect.clean_session  = 1;
    connect.client_id      = MQTT_TLS_TEST_CLIENT_ID;
    connect.protocol_level = MQTT_CONNECT_PROTOCOL_LEVEL_4;   /* 3.1.1 */

    rc = MqttClient_Connect(&s_client, &connect);
    if (rc != MQTT_CODE_SUCCESS) {
        say("[FAIL] MQTT CONNECT -> %d (%s)\r\n",
            rc, MqttClient_ReturnCodeToString(rc));
        return false;
    }
    say("[ OK ] MQTT connected, ack code %d, session present %d\r\n",
        connect.ack.return_code, connect.ack.flags & 0x01);

    /* ---- PUBLISH ---- */
    (void)memset(&publish, 0, sizeof(publish));
    publish.retain     = 0;
    publish.qos        = MQTT_QOS_0;
    publish.duplicate  = 0;
    publish.topic_name = MQTT_TLS_TEST_TOPIC;
    publish.packet_id  = 1;
    publish.buffer     = (byte *)MQTT_TLS_TEST_PAYLOAD;
    publish.total_len  = (word32)strlen(MQTT_TLS_TEST_PAYLOAD);

    rc = MqttClient_Publish(&s_client, &publish);
    if (rc != MQTT_CODE_SUCCESS) {
        say("[FAIL] MQTT PUBLISH -> %d (%s)\r\n",
            rc, MqttClient_ReturnCodeToString(rc));
        return false;
    }
    say("[ OK ] published %lu B to %s\r\n",
        (unsigned long)publish.total_len, MQTT_TLS_TEST_TOPIC);
    say("       verify with:\r\n");
    say("       mosquitto_sub --cafile ca.crt -h %s -p %u -t %s\r\n",
        MQTT_TLS_TEST_BROKER, (unsigned)MQTT_TLS_TEST_PORT,
        MQTT_TLS_TEST_TOPIC);

    /* Sampled here rather than only at the end: the peak is reached during
     * the handshake and the publish, not after teardown. */
    (void)WOLFSSL_PORT_PoolSample();

    /* ---- DISCONNECT ---- */
    rc = MqttClient_Disconnect(&s_client);
    if (rc != MQTT_CODE_SUCCESS) {
        say("[WARN] MQTT DISCONNECT -> %d\r\n", rc);
    } else {
        say("[ OK ] disconnected cleanly\r\n");
    }

    return true;
}

static void report_session(void)
{
    const char *ver;
    const char *cipher;

    if (s_client.tls.ssl == NULL) {
        return;
    }

    ver    = wolfSSL_get_version(s_client.tls.ssl);
    cipher = wolfSSL_get_cipher_name(s_client.tls.ssl);

    say("       protocol: %s\r\n", (ver != NULL) ? ver : "?");
    say("       cipher  : %s\r\n", (cipher != NULL) ? cipher : "?");
    say("       pool in use: %lu B\r\n",
        (unsigned long)WOLFSSL_PORT_PoolSample());
}

/* ---------------------------- MQTT callbacks ---------------------------- */

/**
 * @brief Inbound publish handler
 * @note  Nothing is subscribed in this harness, so this should never fire.
 *        wolfMQTT requires a non-NULL callback regardless.
 */
static int msg_cb(MqttClient *client, MqttMessage *msg, byte new_msg, byte done)
{
    (void)client;
    (void)new_msg;
    (void)done;

    if (msg != NULL) {
        say("[MQTT] unexpected inbound message, %u B\r\n",
            (unsigned)msg->buffer_len);
    }
    return MQTT_CODE_SUCCESS;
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

#endif /* TLS_MQTT_BRINGUP */
