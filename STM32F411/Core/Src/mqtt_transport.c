/*******************************************************************************
 * @file    mqtt_transport.c
 * @brief   wolfMQTT network layer over the ESP-01 AT byte stream, with TLS
 *
 * @details See mqtt_transport.h for the design rationale, in particular why
 *          the TLS callback has to build the WOLFSSL_CTX itself.
 *
 * @version 1.0
 ******************************************************************************/

#include "mqtt_transport.h"

#if defined(ESP_USE_AT_STREAM) || defined(TLS_AT_STREAM_BRINGUP) || \
    defined(TLS_MQTT_BRINGUP)

#include "esp_at_stream.h"
#include "mqtt_ca_cert.h"
#include "wolfssl_port.h"
#include "main.h"
#include "stm32f4xx_hal.h"

#include <wolfssl/wolfcrypt/settings.h>
#include <wolfssl/ssl.h>

#include <stdio.h>
#include <stdarg.h>
#include <string.h>

/******************************************************************************
 *                             Module Config                                  *
 ******************************************************************************/

#ifndef MQTT_TRANSPORT_DEBUG
#define MQTT_TRANSPORT_DEBUG    1
#endif

#define MT_PRINT_BUF_SZ         192U
#define MT_ERR_BUF_SZ           128U

/** RFC 6066 maximum_fragment_length to request. 4096 matches the record
 *  ceiling this build was sized for; without it a server is entitled to send
 *  16 KB records, and reassembling one would need more than the whole static
 *  pool. Servers that do not implement the extension simply ignore it. */
#define MT_MAX_FRAGMENT         WOLFSSL_MFL_2_12

/* Pool profiling. wolfSSL offers no allocation hook, so the peak that
 * WOLFMEM_DIST has to be derived from can only be sampled -- and these two
 * callbacks are the only code that runs often enough during a handshake to
 * catch it. Compiled out unless a bring-up build asks for it, since in a
 * shipping image the numbers are never read. */
#if defined(TLS_POOL_PROFILE)
#define MT_POOL_SAMPLE()        ((void)WOLFSSL_PORT_PoolSample())
#else
#define MT_POOL_SAMPLE()        ((void)0)
#endif

/******************************************************************************
 *                          Private Variables                                 *
 ******************************************************************************/

extern UART_HandleTypeDef huart6;

static const char *s_peer_host;
static char        s_err[MT_ERR_BUF_SZ];
static char        s_print_buf[MT_PRINT_BUF_SZ];

/******************************************************************************
 *                         Private Prototypes                                 *
 ******************************************************************************/

/**
 * @brief Sink for wolfMQTT's PRINTF, redirected here by user_settings.h
 *
 * @note Shares s_print_buf with dbg(). Safe only because a single task owns
 *       the whole MQTT stack (SINGLE_THREADED is set for wolfSSL for the same
 *       reason). Blocking transmit, deliberately -- this runs mid-handshake and
 *       an interrupt-driven write would hand away a buffer still being filled.
 */
void MQTT_DebugPrintf(const char *fmt, ...)
{
    va_list args;
    int     n;

    va_start(args, fmt);
    n = vsnprintf(s_print_buf, sizeof(s_print_buf), fmt, args);
    va_end(args);

    /* The ONLINE loop reads with a short timeout several times a second, and
     * wolfMQTT reports every one of those idle timeouts ("Rc=-7",
     * MQTT_CODE_ERROR_TIMEOUT). They are the normal, healthy case and would
     * bury everything else, so they are dropped here. Every other line --
     * real reads and writes, and above all the TlsConnect error -- passes. */
    if ((n > 0) && (strstr(s_print_buf, "Rc=-7") != NULL)) {
        return;
    }

    if (n > 0) {
        if ((size_t)n > sizeof(s_print_buf) - 1U) {
            n = (int)(sizeof(s_print_buf) - 1U);
        }
        (void)HAL_UART_Transmit(&huart6, (uint8_t *)s_print_buf,
                                (uint16_t)n, 1000U);
    }
}

static void dbg(const char *fmt, ...);

static bool host_is_ipv4_literal(const char *host);

static int net_connect(void *ctx, const char *host, word16 port,
                       int timeout_ms);
static int net_read(void *ctx, byte *buf, int buf_len, int timeout_ms);
static int net_write(void *ctx, const byte *buf, int buf_len, int timeout_ms);
static int net_disconnect(void *ctx);

static int verify_cb(int preverify, WOLFSSL_X509_STORE_CTX *store);

/******************************************************************************
 *                          Public Functions                                  *
 ******************************************************************************/

int MQTT_TRANSPORT_NetInit(MqttNet *net)
{
    if (net == NULL) {
        return MQTT_CODE_ERROR_BAD_ARG;
    }

    (void)memset(net, 0, sizeof(*net));
    net->connect    = net_connect;
    net->read       = net_read;
    net->write      = net_write;
    net->disconnect = net_disconnect;
    net->context    = NULL;      /* the AT stream is a singleton */

    s_err[0] = '\0';
    return MQTT_CODE_SUCCESS;
}

void MQTT_TRANSPORT_SetPeerAddress(const char *host)
{
    s_peer_host = host;
}

int MQTT_TRANSPORT_TlsCb(MqttClient *client)
{
    int rc;

    if (client == NULL) {
        return WOLFSSL_FAILURE;
    }

    if (s_peer_host == NULL) {
        /* Refusing is the point. Continuing would hand wolfMQTT a context with
         * no identity check armed, and the session would come up looking
         * perfectly healthy against any host holding a CA-signed cert. */
        (void)snprintf(s_err, sizeof(s_err),
                       "peer address not set before connect");
        dbg("[TLS] FAIL: %s\r\n", s_err);
        return WOLFSSL_FAILURE;
    }

    dbg("[TLS] building context, verifying against %s\r\n", s_peer_host);

    /* Highest available, downgrading as needed. NO_OLD_TLS in user_settings.h
     * puts a hard floor under this at TLS 1.2, so "downgrade" cannot reach
     * anything broken. */
    client->tls.ctx = wolfSSL_CTX_new(wolfSSLv23_client_method());
    if (client->tls.ctx == NULL) {
        (void)snprintf(s_err, sizeof(s_err), "wolfSSL_CTX_new returned NULL");
        dbg("[TLS] FAIL: %s\r\n", s_err);
        MQTT_TRANSPORT_DumpPool();
        return WOLFSSL_FAILURE;
    }

    /* Trust anchor. DER, not PEM -- the array in mqtt_ca_cert.c is raw ASN.1
     * and WOLFSSL_FILETYPE_PEM here would fail with ASN_NO_PEM_HEADER. */
    rc = wolfSSL_CTX_load_verify_buffer(client->tls.ctx,
                                        mqtt_ca_cert_der,
                                        (long)MQTT_CA_CERT_DER_LEN,
                                        WOLFSSL_FILETYPE_ASN1);
    if (rc != WOLFSSL_SUCCESS) {
        (void)snprintf(s_err, sizeof(s_err),
                       "load_verify_buffer -> %d", rc);
        dbg("[TLS] FAIL: %s\r\n", s_err);
        return WOLFSSL_FAILURE;
    }
    dbg("[TLS] CA loaded, %u bytes DER\r\n", (unsigned)MQTT_CA_CERT_DER_LEN);

#if defined(TLS_LAB_CA)
    /* Second trust anchor for the bench broker. Loaded IN ADDITION to the
     * production CA: wolfSSL keeps a list, so either chain verifies and moving
     * between the two brokers needs no certificate change. Off in a release
     * build -- see mqtt_ca_cert.c. */
    rc = wolfSSL_CTX_load_verify_buffer(client->tls.ctx,
                                        mqtt_lab_ca_cert_der,
                                        (long)MQTT_LAB_CA_CERT_DER_LEN,
                                        WOLFSSL_FILETYPE_ASN1);
    if (rc != WOLFSSL_SUCCESS) {
        (void)snprintf(s_err, sizeof(s_err),
                       "load_verify_buffer(lab CA) -> %d", rc);
        dbg("[TLS] FAIL: %s\r\n", s_err);
        return WOLFSSL_FAILURE;
    }
    dbg("[TLS] LAB CA also trusted, %u bytes -- BENCH BUILD\r\n",
        (unsigned)MQTT_LAB_CA_CERT_DER_LEN);
#endif

    /* The whole reason this callback exists: wolfMQTT's default path would
     * set WOLFSSL_VERIFY_NONE here. */
    wolfSSL_CTX_set_verify(client->tls.ctx, WOLFSSL_VERIFY_PEER, verify_cb);

    client->tls.ssl = wolfSSL_new(client->tls.ctx);
    if (client->tls.ssl == NULL) {
        /* Almost always a pool layout problem rather than a genuine shortage:
         * the WOLFSSL struct is ~1 KB and needs a block of at least that size
         * to exist. Check the "total" column below before growing the pool. */
        (void)snprintf(s_err, sizeof(s_err),
                       "wolfSSL_new returned NULL (needs a >=1 KB block)");
        dbg("[TLS] FAIL: %s\r\n", s_err);
        MQTT_TRANSPORT_DumpPool();
        return WOLFSSL_FAILURE;
    }

    /* Identity -- the check that makes the CA above mean anything.
     *
     * The two APIs are NOT interchangeable, and picking the wrong one fails
     * even against a perfectly good certificate: check_ip_address() only
     * inspects iPAddress SANs, while check_domain_name() calls
     * CheckForAltNames with isIP=0, which skips every ASN_IP_TYPE entry. So
     * the choice has to follow the address we actually dialled rather than
     * being fixed at build time -- staging is a DNS name, the lab rig is still
     * an IP literal, and both have to keep working. */
    if (host_is_ipv4_literal(s_peer_host)) {
        rc = wolfSSL_check_ip_address(client->tls.ssl, s_peer_host);
        if (rc != WOLFSSL_SUCCESS) {
            (void)snprintf(s_err, sizeof(s_err),
                           "check_ip_address(%s) -> %d", s_peer_host, rc);
            dbg("[TLS] FAIL: %s\r\n", s_err);
            return WOLFSSL_FAILURE;
        }
        dbg("[TLS] identity: iPAddress SAN must cover %s\r\n", s_peer_host);
    }
    else {
        rc = wolfSSL_check_domain_name(client->tls.ssl, s_peer_host);
        if (rc != WOLFSSL_SUCCESS) {
            (void)snprintf(s_err, sizeof(s_err),
                           "check_domain_name(%s) -> %d", s_peer_host, rc);
            dbg("[TLS] FAIL: %s\r\n", s_err);
            return WOLFSSL_FAILURE;
        }
        dbg("[TLS] identity: dNSName SAN must cover %s\r\n", s_peer_host);

        /* SNI. Only meaningful for a name -- RFC 6066 forbids an IP literal in
         * server_name, so the literal branch above deliberately omits it.
         * Sending it matters as soon as the broker sits behind anything that
         * terminates TLS for more than one host: without SNI such a front end
         * serves its default certificate, and verification fails on a name
         * mismatch that looks exactly like a misissued certificate. */
        rc = wolfSSL_UseSNI(client->tls.ssl, WOLFSSL_SNI_HOST_NAME,
                            s_peer_host, (word16)strlen(s_peer_host));
        if (rc != WOLFSSL_SUCCESS) {
            (void)snprintf(s_err, sizeof(s_err), "UseSNI(%s) -> %d",
                           s_peer_host, rc);
            dbg("[TLS] FAIL: %s\r\n", s_err);
            return WOLFSSL_FAILURE;
        }
        dbg("[TLS] SNI set to %s\r\n", s_peer_host);
    }

    rc = wolfSSL_UseMaxFragment(client->tls.ssl, MT_MAX_FRAGMENT);
    if (rc != WOLFSSL_SUCCESS) {
        /* Not fatal: it only means we may have to buffer larger records. */
        dbg("[TLS] WARN: UseMaxFragment -> %d\r\n", rc);
    }

    dbg("[TLS] context ready, pool in use %lu B\r\n",
        (unsigned long)WOLFSSL_PORT_PoolSample());

    s_err[0] = '\0';
    return WOLFSSL_SUCCESS;
}

void MQTT_TRANSPORT_TlsCleanup(MqttClient *client)
{
    if (client == NULL) {
        return;
    }
    if (client->tls.ssl != NULL) {
        wolfSSL_free(client->tls.ssl);
        client->tls.ssl = NULL;
    }
    if (client->tls.ctx != NULL) {
        wolfSSL_CTX_free(client->tls.ctx);
        client->tls.ctx = NULL;
    }
}

const char *MQTT_TRANSPORT_LastTlsError(void)
{
    return s_err;
}

void MQTT_TRANSPORT_DumpPool(void)
{
    uint32_t idx;
    uint32_t blocks_total = 0U;
    uint32_t blocks_free  = 0U;
    uint32_t suggested    = 0U;

    dbg("[POOL] bucket   size  total   free   peak   need\r\n");

    for (idx = 0U; idx < WOLFSSL_PORT_POOL_BUCKETS; idx++) {
        uint32_t sz = 0U, total = 0U, avail = 0U;
        uint32_t peak, need;

        if (!WOLFSSL_PORT_PoolBucket(idx, &sz, &total, &avail)) {
            break;
        }
        if ((sz == 0U) && (total == 0U)) {
            continue;           /* unused size class */
        }

        peak = WOLFSSL_PORT_PoolPeakBlocks(idx);

        /* Suggested WOLFMEM_DIST entry. Headroom is deliberately weighted
         * towards the small classes: when one starves, wolfSSL_Malloc falls
         * upward and eats a larger block, so an under-provisioned 64 B class
         * can cascade into the handful of 16 KB blocks that actually matter.
         * Small blocks are cheap; big ones are not. */
        if (peak == 0U) {
            need = 1U;                          /* keep one, never zero out */
        } else if (sz <= 256U) {
            need = peak + (peak / 2U) + 2U;     /* ~50% plus a floor */
        } else if (sz <= 2048U) {
            need = peak + (peak / 4U) + 1U;     /* ~25% */
        } else {
            need = peak + 1U;                   /* one spare only */
        }

        /* A zero total is the signature of a pool too small to build the
         * configured layout -- flag it rather than leaving it to be spotted. */
        dbg("[POOL]   %lu   %6lu %6lu %6lu %6lu %6lu%s\r\n",
            (unsigned long)idx, (unsigned long)sz,
            (unsigned long)total, (unsigned long)avail,
            (unsigned long)peak, (unsigned long)need,
            (total == 0U) ? "   <-- NOT CREATED"
                          : ((peak >= total) ? "   <-- FULLY CONSUMED" : ""));

        blocks_total += total;
        blocks_free  += avail;
        suggested    += need * sz;
    }

    dbg("[POOL] %lu of %lu blocks free, %lu B in use of %lu (peak %lu)\r\n",
        (unsigned long)blocks_free, (unsigned long)blocks_total,
        (unsigned long)WOLFSSL_PORT_PoolSample(),
        (unsigned long)WOLFSSL_PORT_POOL_SIZE,
        (unsigned long)WOLFSSL_PORT_PoolHighWater());

    /* Padding covers wolfSSL's per-block bookkeeping and the alignment loss
     * wc_partition_static_memory takes while carving the pool largest-first.
     * Sizing to the bare sum reliably produces a layout one block short. */
    dbg("[POOL] suggested pool >= %lu B (%lu B of blocks + 12%% overhead)\r\n",
        (unsigned long)(suggested + (suggested / 8U)),
        (unsigned long)suggested);
    dbg("[POOL] 'peak' is a floor -- only allocations alive at a sample "
        "are counted\r\n");
}

/******************************************************************************
 *                          Private Functions                                 *
 ******************************************************************************/

/**
 * @brief Does this address look like a bare IPv4 literal?
 *
 * @details Used only to choose between the iPAddress and dNSName identity
 *          checks, so it does not need to be a validating parser -- octet
 *          ranges are irrelevant here, and wolfSSL rejects a malformed literal
 *          anyway. All it has to do is separate "digits and dots" from
 *          "anything a DNS name can contain", and no DNS name consists purely
 *          of digits and dots.
 *
 *          IPv6 is reported as a name, which is the safe direction: this build
 *          cannot match IPv6 SANs at all (MatchIPv6 is gated on
 *          !WOLFSSL_USER_IO, see internal.c), so it would fail either way, and
 *          failing the domain check gives the clearer error.
 *
 * @param host NUL-terminated address string, never NULL.
 * @return true for forms like "192.168.137.1", false for "vmc.example.com".
 */
static bool host_is_ipv4_literal(const char *host)
{
    uint32_t digits = 0U;
    uint32_t dots   = 0U;

    for (; *host != '\0'; host++) {
        if ((*host >= '0') && (*host <= '9')) {
            digits++;
        }
        else if (*host == '.') {
            if (digits == 0U) {
                return false;       /* empty octet: ".1.2.3" or "1..2.3" */
            }
            digits = 0U;
            dots++;
        }
        else {
            return false;           /* any other character: it is a name */
        }
    }

    return ((dots == 3U) && (digits > 0U));
}

/* --------------------------- MqttNet callbacks -------------------------- */

static int net_connect(void *ctx, const char *host, word16 port,
                       int timeout_ms)
{
    (void)ctx;

    dbg("[NET] connect %s:%u\r\n", host, (unsigned)port);

    if (ATS_TcpOpen(host, (uint16_t)port, (uint32_t)timeout_ms) != ATS_OK) {
        return MQTT_CODE_ERROR_NETWORK;
    }
    return MQTT_CODE_SUCCESS;
}

/**
 * @brief Read into wolfMQTT/wolfSSL
 *
 * @note Returning fewer bytes than asked for is legal and normal -- wolfSSL
 *       accumulates partial records itself. Returning 0 is NOT the same as an
 *       error: MqttSocket_TlsSocketReceive maps MQTT_CODE_ERROR_TIMEOUT to
 *       WOLFSSL_CBIO_ERR_WANT_READ, which is how a stalled read is meant to be
 *       reported. Reporting a hard error there would tear down a session that
 *       was merely waiting.
 */
static int net_read(void *ctx, byte *buf, int buf_len, int timeout_ms)
{
    int n;

    (void)ctx;

    if ((buf == NULL) || (buf_len <= 0)) {
        return MQTT_CODE_ERROR_BAD_ARG;
    }

    /* Bracket the call. wolfSSL allocates before asking for bytes and again
     * while parsing what came back, so sampling on both sides of the blocking
     * read catches more of the curve than either edge alone. */
    MT_POOL_SAMPLE();

    n = ATS_TcpRead(buf, (uint32_t)buf_len, (uint32_t)timeout_ms);

    MT_POOL_SAMPLE();

    if (n > 0) {
        return n;
    }
    if (n == 0) {
        return MQTT_CODE_ERROR_TIMEOUT;
    }

    /* A FIFO overflow is unrecoverable for TLS: the record stream has a hole
     * in it and every subsequent MAC check would fail anyway. */
    if (ATS_HasOverflowed()) {
        dbg("[NET] FATAL: receive FIFO overflowed\r\n");
    }
    return MQTT_CODE_ERROR_NETWORK;
}

static int net_write(void *ctx, const byte *buf, int buf_len, int timeout_ms)
{
    int n;

    (void)ctx;

    if ((buf == NULL) || (buf_len <= 0)) {
        return MQTT_CODE_ERROR_BAD_ARG;
    }

    MT_POOL_SAMPLE();

    n = ATS_TcpWrite(buf, (uint32_t)buf_len, (uint32_t)timeout_ms);
    if (n > 0) {
        return n;
    }
    dbg("[NET] write of %d B failed (%d)\r\n", buf_len, n);
    return MQTT_CODE_ERROR_NETWORK;
}

static int net_disconnect(void *ctx)
{
    (void)ctx;

    dbg("[NET] disconnect\r\n");
    (void)ATS_TcpClose();
    return MQTT_CODE_SUCCESS;
}

/* ---------------------------- verify callback --------------------------- */

/**
 * @brief Narrate certificate verification without changing its outcome
 *
 * @note Returns preverify unchanged. A verify callback that returns 1
 *       regardless is the classic way to accidentally disable validation
 *       while appearing to strengthen it, so this one only ever reports.
 */
static int verify_cb(int preverify, WOLFSSL_X509_STORE_CTX *store)
{
    /* The one sampling point that is not on a read/write boundary. Chain
     * verification is the most allocation-hungry phase of the handshake and it
     * runs entirely between two reads, so without this the true peak sits in
     * the gap the bracketing cannot see. */
    MT_POOL_SAMPLE();

#if MQTT_TRANSPORT_DEBUG
    if (store == NULL) {
        return preverify;
    }

    if (preverify == 1) {
        dbg("[TLS] cert depth %d ok: %s\r\n",
            store->error_depth,
            (store->domain != NULL) ? store->domain : "(no CN)");
    } else {
        const char *reason = wolfSSL_ERR_reason_error_string(
                                 (unsigned long)store->error);

        (void)snprintf(s_err, sizeof(s_err), "verify failed at depth %d: %s (%d)",
                       store->error_depth,
                       (reason != NULL) ? reason : "?",
                       store->error);
        dbg("[TLS] %s\r\n", s_err);
        dbg("[TLS]   subject: %s\r\n",
            (store->domain != NULL) ? store->domain : "(none)");
        dbg("[TLS]   -324 = cert not yet valid / expired -> check the clock\r\n");
        dbg("[TLS]   -188 = ASN no signer -> wrong CA in mqtt_ca_cert.c\r\n");
        dbg("[TLS]   -322 = name mismatch -> broker IP missing from cert SAN\r\n");
    }
#else
    (void)store;
#endif
    return preverify;
}

/* ------------------------------ debug out ------------------------------- */

static void dbg(const char *fmt, ...)
{
#if MQTT_TRANSPORT_DEBUG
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
#else
    (void)fmt;
#endif
}

#endif /* ESP_USE_AT_STREAM || TLS_AT_STREAM_BRINGUP || TLS_MQTT_BRINGUP */
