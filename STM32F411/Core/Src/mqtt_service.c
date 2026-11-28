/*******************************************************************************
 * @file    mqtt_service.c
 * @brief   TLS MQTT connection service -- owns the wolfMQTT session
 *
 * @details State machine:
 *
 *              INIT -> WIFI -> TLS -> CONNECT -> ONLINE
 *                        ^                          |
 *                        |                          v
 *                        +------- BACKOFF <---------+
 *
 *          Every path into BACKOFF tears the TLS context down first. That is
 *          not tidiness: the static pool holds only a handful of blocks large
 *          enough for a WOLFSSL, so one leaked context makes the next attempt
 *          fail to allocate, and the failure looks like a network problem.
 *
 * @see mqtt_service.h for the single-threading requirement.
 ******************************************************************************/

#include "mqtt_service.h"

#include "wolfssl_port.h"
#include "mqtt_transport.h"
#include "esp_at_stream.h"
#include "ESP8266_Handler.h"
#include "LED_Controller.h"

#include "wolfssl/ssl.h"
#include "wolfmqtt/mqtt_client.h"

#include "stm32f4xx_hal.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/******************************************************************************
 *                             Module Config                                  *
 ******************************************************************************/

#ifndef MQTT_SVC_DEBUG
#define MQTT_SVC_DEBUG          1
#endif

#define MQTT_SVC_PRINT_BUF_SZ   192U

/** Per-command timeout handed to wolfMQTT. */
#define MQTT_SVC_CMD_TIMEOUT_MS 8000

/** Budget for MqttClient_NetConnect, which covers AT+CIPSTART and the start
 *  of the handshake. Deliberately larger than MQTT_SVC_CMD_TIMEOUT_MS: the
 *  broker is now reached by DNS name, so CIPSTART has to resolve it before it
 *  can connect, and resolution on the ESP-01 can take several seconds on its
 *  own. ATS_TcpOpen returning late is a HARD error rather than
 *  MQTT_CODE_CONTINUE, so the retry loop below cannot recover from it -- the
 *  attempt goes straight to BACKOFF looking exactly like an unreachable
 *  broker. Stays well inside MQTT_SVC_TLS_DEADLINE_MS. */
#define MQTT_SVC_CONNECT_TIMEOUT_MS 15000

/** Ceiling on the whole TCP+TLS handshake. Measured at ~700 ms on the bench;
 *  this allows for a slow or lossy link before giving up and backing off. */
#define MQTT_SVC_TLS_DEADLINE_MS 45000U

/** How long ONLINE waits for inbound before returning. Short on purpose -- see
 *  the pull-mode note in the header. */
#define MQTT_SVC_WAIT_MS        100

/** Idle period before sending PINGREQ. Must stay comfortably under the
 *  keep-alive advertised in CONNECT or the broker drops us. */
#define MQTT_SVC_PING_IDLE_MS   40000U

/** Backoff bounds. */
#define MQTT_SVC_BACKOFF_MIN_MS  1000U
#define MQTT_SVC_BACKOFF_MAX_MS 60000U

/** Consecutive failures before the Wi-Fi association is rebuilt from scratch. */
#define MQTT_SVC_REJOIN_AFTER   3U

/** Wi-Fi association timeout -- CWJAP is slow even when it succeeds. */
#define MQTT_SVC_WIFI_TIMEOUT_MS 20000U

/* Inbound reassembly buffers. Sized from the existing handler limits so a
 * message that fits the AT path still fits here. */
#define MQTT_SVC_TOPIC_SZ       (MAX_TOPIC_BUFFER_SIZE)
#define MQTT_SVC_PAYLOAD_SZ     (MAX_MESSAGE_BUFFER_SIZE)

/******************************************************************************
 *                          Private Variables                                 *
 ******************************************************************************/

extern UART_HandleTypeDef huart6;

static MqttClient  s_client;
static MqttNet     s_net;
static byte        s_tx_buf[MQTT_TRANSPORT_TX_BUF_SZ];
static byte        s_rx_buf[MQTT_TRANSPORT_RX_BUF_SZ];

static mqtt_svc_state_t s_state       = MQTT_SVC_ST_INIT;
static bool             s_stack_ready = false;   /* wolfSSL + client created  */
static bool             s_wifi_ready  = false;   /* association survives a    */
                                                 /* dropped MQTT session      */
static bool             s_client_init = false;   /* MqttClient_Init done      */

static uint32_t s_backoff_ms   = MQTT_SVC_BACKOFF_MIN_MS;
static uint32_t s_backoff_at   = 0U;
static uint32_t s_last_tx_ms   = 0U;             /* last outbound activity    */
static uint32_t s_reconnects   = 0U;
static uint32_t s_fail_streak  = 0U;             /* reset on a live session   */

/* Inbound reassembly. wolfMQTT delivers a message in as many callback calls as
 * the payload needs, so state has to persist across them. */
static char     s_in_topic[MQTT_SVC_TOPIC_SZ];
static char     s_in_payload[MQTT_SVC_PAYLOAD_SZ];
static uint32_t s_in_len      = 0U;
static bool     s_in_overflow = false;

static char s_print_buf[MQTT_SVC_PRINT_BUF_SZ];

static mqtt_svc_msg_cb_t s_msg_sink = NULL;

/******************************************************************************
 *                         Private Prototypes                                 *
 ******************************************************************************/

static void dbg(const char *fmt, ...);

static int  msg_cb(MqttClient *client, MqttMessage *msg,
                   byte msg_new, byte msg_done);

static bool stage_wifi(void);
static bool stage_tls(void);
static bool stage_connect(void);
static void enter_backoff(const char *why);
static void teardown(void);

/******************************************************************************
 *                          Public Functions                                  *
 ******************************************************************************/

void MQTT_SVC_SetMessageHandler(mqtt_svc_msg_cb_t cb)
{
    s_msg_sink = cb;
}

bool MQTT_SVC_Init(void)
{
    int rc;

    if (s_stack_ready) {
        return true;
    }

    /* Entropy and the static pool. Idempotent -- the crypto self-test may have
     * brought it up already. A failure here means no usable entropy, and a TLS
     * session built on a predictable seed would look perfectly healthy while
     * being trivially breakable, so this is fatal rather than a warning. */
    if (WOLFSSL_PORT_Init() != WOLFSSL_PORT_OK) {
        dbg("[MQTT] FATAL: entropy/pool init failed\r\n");
        return false;
    }

    if (wolfSSL_Init() != WOLFSSL_SUCCESS) {
        dbg("[MQTT] FATAL: wolfSSL_Init failed\r\n");
        return false;
    }

    if (ATS_Init() != ATS_OK) {
        dbg("[MQTT] FATAL: AT transport init failed\r\n");
        return false;
    }

    rc = MQTT_TRANSPORT_NetInit(&s_net);
    if (rc != MQTT_CODE_SUCCESS) {
        dbg("[MQTT] FATAL: NetInit -> %d\r\n", rc);
        return false;
    }

    rc = MqttClient_Init(&s_client, &s_net, msg_cb,
                         s_tx_buf, (int)sizeof(s_tx_buf),
                         s_rx_buf, (int)sizeof(s_rx_buf),
                         MQTT_SVC_CMD_TIMEOUT_MS);
    if (rc != MQTT_CODE_SUCCESS) {
        dbg("[MQTT] FATAL: MqttClient_Init -> %d\r\n", rc);
        return false;
    }
    s_client_init = true;

    s_stack_ready = true;
    s_state       = MQTT_SVC_ST_WIFI;
    s_last_tx_ms  = HAL_GetTick();

    dbg("[MQTT] service ready, pool %lu KB\r\n",
        (unsigned long)(WOLFSSL_PORT_POOL_SIZE / 1024U));
    return true;
}

void MQTT_SVC_Poll(void)
{
    if (!s_stack_ready) {
        /* Honour the backoff timer here too. Without this check an init
         * failure retries every poll interval and buries the log at 4 Hz,
         * which hides the one message that says what actually went wrong. */
        if ((s_state == MQTT_SVC_ST_BACKOFF) &&
            ((uint32_t)(HAL_GetTick() - s_backoff_at) < s_backoff_ms)) {
            return;
        }

        if (!MQTT_SVC_Init()) {
            /* Usually a build or hardware fault rather than a transient one,
             * but retried anyway in case the module was still powering up. */
            enter_backoff("init");
        }
        return;
    }

    switch (s_state) {

    case MQTT_SVC_ST_INIT:
        s_state = MQTT_SVC_ST_WIFI;
        break;

    case MQTT_SVC_ST_WIFI:
        if (stage_wifi()) {
            s_state = MQTT_SVC_ST_TLS;
        } else {
            enter_backoff("wifi");
        }
        break;

    case MQTT_SVC_ST_TLS:
        if (stage_tls()) {
            s_state = MQTT_SVC_ST_CONNECT;
        } else {
            enter_backoff("tls");
        }
        break;

    case MQTT_SVC_ST_CONNECT:
        if (stage_connect()) {
            s_state       = MQTT_SVC_ST_ONLINE;
            s_backoff_ms  = MQTT_SVC_BACKOFF_MIN_MS;  /* reset on success */
            s_fail_streak = 0U;
            s_last_tx_ms  = HAL_GetTick();

            /* Clear the diagnostic LED. SYS_Logger lights it on a lost
             * connection and, in this build, no longer has a recovery loop of
             * its own to turn it off -- reconnection lives here now. */
            LED_Off(LED_CHANNEL_DIAG);
        } else {
            enter_backoff("mqtt connect");
        }
        break;

    case MQTT_SVC_ST_ONLINE: {
        int rc = MqttClient_WaitMessage(&s_client, MQTT_SVC_WAIT_MS);

        /* TIMEOUT is the common case and means only that nothing arrived.
         * CONTINUE means a record was partially read; both are healthy. */
        if ((rc != MQTT_CODE_SUCCESS) &&
            (rc != MQTT_CODE_ERROR_TIMEOUT) &&
            (rc != MQTT_CODE_CONTINUE)) {
            dbg("[MQTT] link lost: %d (%s)\r\n",
                rc, MqttClient_ReturnCodeToString(rc));
            enter_backoff("wait");
            break;
        }

        /* Keep-alive. Counted from the last outbound packet, not the last
         * inbound one -- the broker times us out on our silence, and inbound
         * traffic does not reset its timer. */
        if ((uint32_t)(HAL_GetTick() - s_last_tx_ms) >= MQTT_SVC_PING_IDLE_MS) {
            if (!MQTT_SVC_Ping()) {
                enter_backoff("ping");
            }
        }
        break;
    }

    case MQTT_SVC_ST_BACKOFF:
        /* Keep draining the UART while waiting. Nothing else calls ATS_Poll()
         * in this state, and the module keeps talking after a link drops --
         * "CLOSED", "WIFI DISCONNECT", "WIFI CONNECTED". Left alone for a
         * 60-second backoff those fill the 1 KB DMA ring and trip the overflow
         * flag, so the reconnect fails for a reason unrelated to why the
         * original connection died. */
        ATS_Poll();

        if ((uint32_t)(HAL_GetTick() - s_backoff_at) >= s_backoff_ms) {
            /* Start the new attempt from a known-empty buffer. This also
             * clears a sticky overflow, which is otherwise unrecoverable
             * without re-initialising the transport. */
            ATS_Flush();

            /* Wi-Fi is not retried unless it was the thing that failed; an
             * association usually survives a broker restart, and re-issuing
             * CWJAP costs ~20 s for nothing. */
            s_state = s_wifi_ready ? MQTT_SVC_ST_TLS : MQTT_SVC_ST_WIFI;
            dbg("[MQTT] retry #%lu -> %s\r\n",
                (unsigned long)s_reconnects, MQTT_SVC_StateName(s_state));
        }
        break;

    default:
        s_state = MQTT_SVC_ST_INIT;
        break;
    }
}

bool MQTT_SVC_Publish(const char *topic, const char *message, uint8_t qos)
{
    MqttPublish publish;
    int         rc;

    if ((topic == NULL) || (message == NULL)) {
        return false;
    }
    if (s_state != MQTT_SVC_ST_ONLINE) {
        dbg("[MQTT] publish dropped, state %s\r\n", MQTT_SVC_StateName(s_state));
        return false;
    }

    (void)memset(&publish, 0, sizeof(publish));
    publish.retain     = 0;
    publish.duplicate  = 0;
    publish.qos        = (qos == 0U) ? MQTT_QOS_0 : MQTT_QOS_1;
    publish.topic_name = topic;
    publish.packet_id  = 1;
    publish.buffer     = (byte *)message;
    publish.total_len  = (word32)strlen(message);

    rc = MqttClient_Publish(&s_client, &publish);
    if (rc != MQTT_CODE_SUCCESS) {
        dbg("[MQTT] publish -> %d (%s)\r\n",
            rc, MqttClient_ReturnCodeToString(rc));
        /* A failed publish means the session is suspect, not just this
         * message. Drop the connection so the state machine rebuilds it
         * rather than silently discarding everything from here on. */
        enter_backoff("publish");
        return false;
    }

    s_last_tx_ms = HAL_GetTick();
    return true;
}

bool MQTT_SVC_Ping(void)
{
    int rc;

    if (s_state != MQTT_SVC_ST_ONLINE) {
        return false;
    }

    rc = MqttClient_Ping(&s_client);
    if (rc != MQTT_CODE_SUCCESS) {
        dbg("[MQTT] ping -> %d\r\n", rc);
        return false;
    }

    s_last_tx_ms = HAL_GetTick();
    return true;
}

bool MQTT_SVC_IsOnline(void)
{
    return (s_state == MQTT_SVC_ST_ONLINE);
}

mqtt_svc_state_t MQTT_SVC_GetState(void)
{
    return s_state;
}

const char *MQTT_SVC_StateName(mqtt_svc_state_t st)
{
    switch (st) {
    case MQTT_SVC_ST_INIT:    return "INIT";
    case MQTT_SVC_ST_WIFI:    return "WIFI";
    case MQTT_SVC_ST_TLS:     return "TLS";
    case MQTT_SVC_ST_CONNECT: return "CONNECT";
    case MQTT_SVC_ST_ONLINE:  return "ONLINE";
    case MQTT_SVC_ST_BACKOFF: return "BACKOFF";
    default:                  return "?";
    }
}

/******************************************************************************
 *                          Private Functions                                 *
 ******************************************************************************/

static bool stage_wifi(void)
{
    char cmd[128];

    s_wifi_ready = false;

    (void)ATS_Command("AT+CWMODE=1", "OK", 2000U);

    dbg("[MQTT] joining \"%s\"\r\n", esp_config.wifi_ssid);

    (void)snprintf(cmd, sizeof(cmd), "AT+CWJAP=\"%s\",\"%s\"",
                   esp_config.wifi_ssid, esp_config.wifi_password);

    if (ATS_Command(cmd, "OK", MQTT_SVC_WIFI_TIMEOUT_MS) != ATS_OK) {
        dbg("[MQTT] CWJAP failed -- credentials, or a 5 GHz AP\r\n");
        return false;
    }

    (void)ATS_Command("AT+CIFSR", "OK", 3000U);

    s_wifi_ready = true;
    dbg("[MQTT] wifi associated\r\n");
    return true;
}

static bool stage_tls(void)
{
    uint32_t start;
    int      rc;

    /* Arm the identity check before connecting. The TLS callback refuses to
     * build a context without it, deliberately -- a context with no peer name
     * would verify the chain and then accept any host presenting it. */
    /* NOTE the asymmetry: identity is checked against the production NAME,
     * while the TCP connection is opened to ESP_MQTT_DIAL_HOST. On site the two
     * are the same string; on the bench the dial address is the laptop's IP
     * while the name stays the production one, so the certificate check still
     * runs through wolfSSL_check_domain_name() and still sends SNI. Verifying
     * whatever we happened to dial would quietly test the wrong branch. */
    MQTT_TRANSPORT_SetPeerAddress(esp_config.mqtt_broker_ip);

    dbg("[MQTT] TLS handshake: dial %s:%u, verify \"%s\"\r\n",
        ESP_MQTT_DIAL_HOST, (unsigned)ESP_TLS_MQTT_PORT,
        esp_config.mqtt_broker_ip);

    start = HAL_GetTick();
    do {
        /* Port comes from ESP_TLS_MQTT_PORT, not esp_config.mqtt_broker_port.
         * That field still holds the plaintext 1883 the AT path used, and
         * connecting TLS to it would fail in a thoroughly confusing way. */
        rc = MqttClient_NetConnect(&s_client,
                                   ESP_MQTT_DIAL_HOST,
                                   (word16)ESP_TLS_MQTT_PORT,
                                   MQTT_SVC_CONNECT_TIMEOUT_MS,
                                   1,                   /* use_tls */
                                   MQTT_TRANSPORT_TlsCb);
        /* CONTINUE means a read stalled mid-handshake; re-driving is normal. */
    } while ((rc == MQTT_CODE_CONTINUE) &&
             ((uint32_t)(HAL_GetTick() - start) < MQTT_SVC_TLS_DEADLINE_MS));

    if (rc != MQTT_CODE_SUCCESS) {
        dbg("[MQTT] handshake failed -> %d (%s) after %lu ms\r\n",
            rc, MqttClient_ReturnCodeToString(rc),
            (unsigned long)(HAL_GetTick() - start));

        /* The real wolfSSL reason is printed by wolfMQTT itself as
         * "[MQ] MqttSocket_TlsConnect Error ..." -- see WOLFMQTT_DEBUG_SOCKET in
         * user_settings.h. It cannot be read from here: MqttSocket_Disconnect()
         * frees the WOLFSSL object before control returns to this function. */

        if (MQTT_TRANSPORT_LastTlsError()[0] != '\0') {
            dbg("[MQTT]   %s\r\n", MQTT_TRANSPORT_LastTlsError());
        }

#if defined(TLS_POOL_PROFILE)
        /* Dump here as well as on success. A handshake that dies without a TLS
         * alert is the signature of an allocation failure rather than a
         * protocol fault, and the per-bucket table is the only way to tell
         * block starvation apart from a genuine shortage of bytes. */
        MQTT_TRANSPORT_DumpPool();
#endif
        return false;
    }

    dbg("[MQTT] TLS up in %lu ms, %s / %s\r\n",
        (unsigned long)(HAL_GetTick() - start),
        (s_client.tls.ssl != NULL)
            ? wolfSSL_get_version(s_client.tls.ssl) : "?",
        (s_client.tls.ssl != NULL)
            ? wolfSSL_get_cipher_name(s_client.tls.ssl) : "?");
    return true;
}

static bool stage_connect(void)
{
    MqttConnect   connect;
    MqttSubscribe subscribe;
    MqttTopic     topics[1];
    int           rc;

    /* ---- CONNECT ---- */
    (void)memset(&connect, 0, sizeof(connect));
    connect.keep_alive_sec = MQTT_PACKET_KEEPALIVE;
    connect.clean_session  = 1;
    connect.client_id      = esp_config.mqtt_client_id;
    connect.protocol_level = MQTT_CONNECT_PROTOCOL_LEVEL_4;   /* 3.1.1 */
    connect.username       = MQTT_PACKET_USERNAME;
    connect.password       = MQTT_PACKET_PASSWORD;

    rc = MqttClient_Connect(&s_client, &connect);
    if (rc != MQTT_CODE_SUCCESS) {
        dbg("[MQTT] CONNECT -> %d (%s)\r\n",
            rc, MqttClient_ReturnCodeToString(rc));
        return false;
    }
    if (connect.ack.return_code != 0) {
        dbg("[MQTT] broker refused CONNECT, code %d\r\n",
            connect.ack.return_code);
        return false;
    }
    dbg("[MQTT] connected as \"%s\"\r\n", esp_config.mqtt_client_id);

    /* ---- SUBSCRIBE ---- */
    (void)memset(&subscribe, 0, sizeof(subscribe));
    (void)memset(topics, 0, sizeof(topics));

    topics[0].topic_filter = ESP_MQTT_TOPIC_MAIN_SUBSCRIBE;
    topics[0].qos          = MQTT_QOS_0;

    subscribe.packet_id  = 2;
    subscribe.topic_count = 1;
    subscribe.topics     = topics;

    rc = MqttClient_Subscribe(&s_client, &subscribe);
    if (rc != MQTT_CODE_SUCCESS) {
        dbg("[MQTT] SUBSCRIBE -> %d (%s)\r\n",
            rc, MqttClient_ReturnCodeToString(rc));
        return false;
    }
    dbg("[MQTT] subscribed to %s\r\n", ESP_MQTT_TOPIC_MAIN_SUBSCRIBE);

#if defined(TLS_POOL_PROFILE)
    /* Printed here because this is the moment the peak has just been reached:
     * the handshake allocated the certificate chain and then released it. The
     * per-bucket peaks are what WOLFMEM_DIST should be rebuilt from. */
    MQTT_TRANSPORT_DumpPool();
#endif

    return true;
}

/**
 * @brief Tear the session down and schedule a retry
 *
 * @note Always goes through teardown(). Returning to BACKOFF without freeing
 *       the wolfSSL objects would leak blocks the pool cannot spare, and the
 *       symptom -- a second connection attempt failing where the first
 *       succeeded -- points nowhere near the cause.
 */
static void enter_backoff(const char *why)
{
    teardown();

    s_reconnects++;
    s_fail_streak++;
    s_backoff_at = HAL_GetTick();
    s_state      = MQTT_SVC_ST_BACKOFF;

    /* Re-associate after a few failures in a row. Skipping CWJAP normally
     * saves ~20 s per retry, but if the access point itself restarted then the
     * association is stale and every TLS attempt will fail at connect with
     * nothing to indicate why. Three strikes is cheap insurance against
     * retrying forever against a network we are no longer on. */
    if (s_fail_streak >= MQTT_SVC_REJOIN_AFTER) {
        if (s_wifi_ready) {
            dbg("[MQTT] %lu failures in a row -- forcing Wi-Fi re-join\r\n",
                (unsigned long)s_fail_streak);
        }
        s_wifi_ready  = false;
        s_fail_streak = 0U;
    }

    dbg("[MQTT] %s failed, backing off %lu ms\r\n",
        (why != NULL) ? why : "?", (unsigned long)s_backoff_ms);

    /* Double up to the ceiling. Keeps a broker that is down for hours from
     * being hammered, while a transient blip still recovers in a second. */
    s_backoff_ms <<= 1;
    if (s_backoff_ms > MQTT_SVC_BACKOFF_MAX_MS) {
        s_backoff_ms = MQTT_SVC_BACKOFF_MAX_MS;
    }
}

static void teardown(void)
{
    if (!s_client_init) {
        return;
    }

    /* Best-effort: if the link is already gone these just fail, which is fine.
     * What matters is that TlsCleanup runs unconditionally afterwards. */
    (void)MqttClient_NetDisconnect(&s_client);
    MQTT_TRANSPORT_TlsCleanup(&s_client);

    /* Reset inbound reassembly -- a half-received message from the dead
     * session must not be completed by the next one's first fragment. */
    s_in_len      = 0U;
    s_in_overflow = false;
    s_in_topic[0] = '\0';
}

/**
 * @brief wolfMQTT inbound message callback
 *
 * @details Called once per fragment. A payload larger than the buffers is
 *          truncated and dropped rather than partially dispatched -- handing a
 *          half message to the command parser is worse than losing it.
 */
static int msg_cb(MqttClient *client, MqttMessage *msg,
                  byte msg_new, byte msg_done)
{
    (void)client;

    if (msg == NULL) {
        return MQTT_CODE_SUCCESS;
    }

    if (msg_new != 0U) {
        uint32_t tlen = (uint32_t)msg->topic_name_len;

        s_in_len      = 0U;
        s_in_overflow = false;

        /* topic_name is not NUL-terminated and points into the rx buffer, so
         * it has to be copied before the next read overwrites it. */
        if (tlen >= sizeof(s_in_topic)) {
            tlen = sizeof(s_in_topic) - 1U;
            s_in_overflow = true;
        }
        (void)memcpy(s_in_topic, msg->topic_name, tlen);
        s_in_topic[tlen] = '\0';
    }

    if ((msg->buffer != NULL) && (msg->buffer_len > 0)) {
        uint32_t n = (uint32_t)msg->buffer_len;

        if ((s_in_len + n) >= sizeof(s_in_payload)) {
            n = (sizeof(s_in_payload) - 1U) - s_in_len;
            s_in_overflow = true;
        }
        if (n > 0U) {
            (void)memcpy(&s_in_payload[s_in_len], msg->buffer, n);
            s_in_len += n;
        }
    }

    if (msg_done != 0U) {
        s_in_payload[s_in_len] = '\0';

        if (s_in_overflow) {
            dbg("[MQTT] inbound too large (%lu B), dropped\r\n",
                (unsigned long)msg->total_len);
        } else if (s_msg_sink != NULL) {
            dbg("[MQTT] rx %s (%lu B)\r\n",
                s_in_topic, (unsigned long)s_in_len);
            /* Hand off rather than dispatch here. The sink is expected to
             * queue the work for another task -- running the command handlers
             * inline would stall this loop, and stalling this loop is exactly
             * what stops inbound records being drained. */
            s_msg_sink(s_in_topic, s_in_payload);
        } else {
            dbg("[MQTT] rx %s dropped -- no handler registered\r\n", s_in_topic);
        }

        s_in_len      = 0U;
        s_in_overflow = false;
    }

    return MQTT_CODE_SUCCESS;
}

/* ------------------------------ debug out ------------------------------- */

/**
 * @brief Blocking debug print on the log UART
 *
 * @note Not SYS_LogInfo(). That formats into a stack buffer and hands it to
 *       HAL_UART_Transmit_IT, which returns before the transfer finishes -- the
 *       buffer is then reused while the DMA/IT engine is still reading it.
 *       Harmless for short bursts, not something to rely on inside a
 *       connection state machine that prints on every transition.
 */
static void dbg(const char *fmt, ...)
{
#if MQTT_SVC_DEBUG
    va_list args;
    int     n;

    va_start(args, fmt);
    n = vsnprintf(s_print_buf, sizeof(s_print_buf), fmt, args);
    va_end(args);

    if (n > 0) {
        if ((size_t)n > sizeof(s_print_buf) - 1U) {
            n = (int)(sizeof(s_print_buf) - 1U);
        }
        (void)HAL_UART_Transmit(&huart6, (uint8_t *)s_print_buf,
                                (uint16_t)n, 1000U);
    }
#else
    (void)fmt;
#endif
}
