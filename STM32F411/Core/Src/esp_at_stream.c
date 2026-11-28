/*******************************************************************************
 * @file    esp_at_stream.c
 * @brief   Byte-stream transport over the ESP-01 AT interface
 *
 * @details
 * See esp_at_stream.h for the architecture rationale. This file implements it:
 *
 *   USART2 RX --(DMA1 Stream5 Ch4, circular, no interrupt)--> s_dma_buf
 *        |
 *        +-- ATS_Poll() in task context reads up to the hardware NDTR mark
 *              |
 *              +-- demux state machine
 *                    |-- SCAN        : building an AT text line
 *                    |-- IPD_LEN     : parsing the byte count after "+IPD,"
 *                    +-- IPD_DATA    : copying N raw bytes, no interpretation
 *
 * The DMA stream runs with NO interrupt enabled at the NVIC. Circular DMA plus
 * NDTR polling needs none, and that keeps this module from adding an IRQ
 * handler to stm32f4xx_it.c or fighting HAL_UART's state machine. The UART
 * peripheral itself keeps zero interrupts enabled here, so the existing
 * USART2_IRQHandler -> HAL_UART_IRQHandler(&huart2) is inert while this module
 * owns the port.
 *
 * @version 1.0
 ******************************************************************************/

#include "esp_at_stream.h"

#if defined(ESP_USE_AT_STREAM) || defined(TLS_AT_STREAM_BRINGUP)

#include "main.h"
#include "stm32f4xx_hal.h"

#include <stdio.h>
#include <stdarg.h>
#include <string.h>

/******************************************************************************
 *                             Module Config                                  *
 ******************************************************************************/

/** 1 = narrate every AT line and transport event on the debug UART.
 *  Costs roughly 5 ms per line at 115200 baud. That is well inside the ~89 ms
 *  the DMA buffer tolerates, so it is safe to leave on during bring-up. */
#ifndef ATS_DEBUG
#define ATS_DEBUG               1
#endif

/** Max payload bytes hex-dumped per event when ATS_DEBUG is on. TLS records
 *  are far too large to dump whole; the head of each one is enough to see
 *  that framing is right. */
#define ATS_DEBUG_DUMP_MAX      32U

#define ATS_PRINT_BUF_SZ        160U

/** Warn when the DMA buffer gets this close to being overwritten. Not fatal,
 *  but it means ATS_Poll() is not being called often enough and a real
 *  overrun is coming. */
#define ATS_DMA_WATERMARK       (ATS_DMA_BUF_SIZE - 128U)

/** How long HAL_UART_Transmit may block per chunk. Even a full 1 KB chunk is
 *  ~89 ms at 115200, so this is generous. */
#define ATS_TX_TIMEOUT_MS       500U

/** AT+CIPRECVDATA request size in pull mode. Kept under the ESP-01's own
 *  response limit and under the FIFO size. */
#define ATS_RECV_CHUNK          1024U

/******************************************************************************
 *                         Private Data Types                                 *
 ******************************************************************************/

typedef enum {
    DEMUX_SCAN = 0,     /**< accumulating an AT text line                    */
    DEMUX_IPD_LEN,      /**< parsing decimal length after a data prefix      */
    DEMUX_IPD_DATA      /**< copying raw payload bytes to the FIFO           */
} demux_state_t;

/******************************************************************************
 *                          Private Variables                                 *
 ******************************************************************************/

extern UART_HandleTypeDef huart2;   /* ESP-01 link, 115200 8N1              */
extern UART_HandleTypeDef huart6;   /* debug console                         */

/* ---- DMA receive ---- */
static DMA_HandleTypeDef s_hdma_rx;
static uint8_t           s_dma_buf[ATS_DMA_BUF_SIZE];
static uint32_t          s_dma_tail;

/* ---- demultiplexer ---- */
static demux_state_t s_state;
static char          s_line[ATS_LINE_MAX];
static uint32_t      s_line_len;
static uint32_t      s_ipd_len;        /**< length being parsed / remaining  */
static bool          s_ipd_is_recvdata;/**< payload came from +CIPRECVDATA   */

/* ---- AT line ring ---- */
static char     s_lines[ATS_LINE_COUNT][ATS_LINE_MAX];
static uint32_t s_line_head;
static uint32_t s_line_tail;
static uint32_t s_line_count;

/* ---- TCP receive FIFO ---- */
static uint8_t  s_fifo[ATS_TCP_FIFO_SIZE];
static uint32_t s_fifo_head;
static uint32_t s_fifo_tail;
static uint32_t s_fifo_count;

/* ---- link state ---- */
static bool          s_initialised;
static bool          s_linked;
static bool          s_overflowed;
static ats_rx_mode_t s_rx_mode;
static uint32_t      s_pending_recv;   /**< pull mode: bytes ESP is holding  */
static bool          s_pull_got_data;  /**< last CIPRECVDATA returned payload */
static uint32_t      s_ipd_notes;      /**< count of +IPD notifications seen  */

static char s_print_buf[ATS_PRINT_BUF_SZ];

/******************************************************************************
 *                         Private Prototypes                                 *
 ******************************************************************************/

static void        dbg(const char *fmt, ...);
static void        dbg_dump(const char *label, const uint8_t *buf, uint32_t len);

static ats_status_t dma_rx_start(void);
static uint32_t     dma_head(void);

static void        demux_byte(uint8_t b);
static void        line_push(const char *text);
static bool        line_pop(char *out, uint32_t out_sz);
static bool        line_endswith(const char *suffix);
static void        line_snoop(const char *text);

static void        fifo_put(uint8_t b);
static uint32_t    fifo_get(uint8_t *buf, uint32_t len);

static ats_status_t uart_send_raw(const uint8_t *buf, uint32_t len,
                                  uint32_t timeout_ms);
static bool        elapsed(uint32_t start, uint32_t timeout_ms);
static ats_status_t probe_rx_mode(void);
static ats_status_t pull_request(uint32_t want);

/******************************************************************************
 *                          Public Functions                                  *
 ******************************************************************************/

ats_status_t ATS_Init(void)
{
    ats_status_t st;
    uint32_t     attempt;

    s_state           = DEMUX_SCAN;
    s_line_len        = 0U;
    s_ipd_len         = 0U;
    s_ipd_is_recvdata = false;
    s_line_head       = 0U;
    s_line_tail       = 0U;
    s_line_count      = 0U;
    s_fifo_head       = 0U;
    s_fifo_tail       = 0U;
    s_fifo_count      = 0U;
    s_linked          = false;
    s_overflowed      = false;
    s_pending_recv    = 0U;
    s_rx_mode         = ATS_RX_MODE_PUSH;

    dbg("[ATS] init: DMA1 S5C4 -> USART2 RX, %lu B ring\r\n",
        (unsigned long)ATS_DMA_BUF_SIZE);

    st = dma_rx_start();
    if (st != ATS_OK) {
        dbg("[ATS] FAIL: DMA start\r\n");
        return st;
    }
    s_initialised = true;

    /* The module may be mid-boot, or mid-sentence from a previous session.
     * Give it a moment, then throw away whatever landed. */
    HAL_Delay(200U);
    ATS_Flush();

    /* Handshake. A cold ESP-01 can need several tries; each AT is cheap. */
    st = ATS_ERR_TIMEOUT;
    for (attempt = 0U; attempt < 5U; attempt++) {
        st = ATS_Command("AT", "OK", 1000U);
        if (st == ATS_OK) {
            break;
        }
        dbg("[ATS] AT attempt %lu failed (%d)\r\n",
            (unsigned long)(attempt + 1U), (int)st);
    }
    if (st != ATS_OK) {
        dbg("[ATS] FAIL: module not responding to AT\r\n");
        return st;
    }

    /* Echo off. With echo on, every command comes back as a line and the
     * response matcher can trip on the echo instead of the real answer. */
    (void)ATS_Command("ATE0", "OK", 1000U);

    (void)ATS_Command("AT+GMR", "OK", 2000U);   /* logged by the snooper */

    /* Single connection. Multiplexed mode prefixes every +IPD with a link id,
     * which this demux deliberately does not parse. */
    st = ATS_Command("AT+CIPMUX=0", "OK", 1000U);
    if (st != ATS_OK) {
        dbg("[ATS] WARN: CIPMUX=0 rejected, continuing\r\n");
    }

    (void)probe_rx_mode();

    dbg("[ATS] ready, rx mode = %s\r\n",
        (s_rx_mode == ATS_RX_MODE_PULL) ? "PULL (CIPRECVMODE=1)" : "PUSH (+IPD)");
    return ATS_OK;
}

void ATS_Poll(void)
{
    uint32_t head;
    uint32_t guard = 0U;

    if (!s_initialised) {
        return;
    }

    head = dma_head();

    /* Bounded so a saturated link cannot starve the caller forever. One full
     * buffer's worth per call is the most that can be pending anyway. */
    while ((s_dma_tail != head) && (guard < ATS_DMA_BUF_SIZE)) {
        demux_byte(s_dma_buf[s_dma_tail]);
        s_dma_tail = (s_dma_tail + 1U) % ATS_DMA_BUF_SIZE;
        guard++;
    }
}

ats_status_t ATS_Command(const char *cmd, const char *expect,
                         uint32_t timeout_ms)
{
    char     line[ATS_LINE_MAX];
    uint32_t start;
    size_t   len;

    if ((cmd == NULL) || !s_initialised) {
        return ATS_ERR_PARAM;
    }

    /* Drain first: a reply to the *previous* command must never be mistaken
     * for a reply to this one. */
    ATS_Poll();
    while (line_pop(line, sizeof(line))) {
        /* discarded, but still snooped for link state by demux_byte() */
    }

#if ATS_DEBUG
    dbg("[ATS] >> %s\r\n", cmd);
#endif

    len = strlen(cmd);
    if (uart_send_raw((const uint8_t *)cmd, (uint32_t)len,
                      ATS_TX_TIMEOUT_MS) != ATS_OK) {
        return ATS_ERR_UART;
    }
    if (uart_send_raw((const uint8_t *)"\r\n", 2U, ATS_TX_TIMEOUT_MS) != ATS_OK) {
        return ATS_ERR_UART;
    }

    if (expect == NULL) {
        return ATS_OK;      /* fire and forget */
    }

    start = HAL_GetTick();
    while (!elapsed(start, timeout_ms)) {
        ATS_Poll();

        while (line_pop(line, sizeof(line))) {
            if (strstr(line, expect) != NULL) {
                return ATS_OK;
            }
            /* Only treat these as terminal once we know they are not what the
             * caller asked for -- "ERROR" is a legitimate expect string when
             * probing for feature support. */
            if ((strstr(line, "ERROR") != NULL) ||
                (strstr(line, "FAIL")  != NULL)) {
                dbg("[ATS] command failed: %s\r\n", line);
                return ATS_ERR_FAILED;
            }
        }
    }

    dbg("[ATS] timeout after %lu ms waiting for \"%s\"\r\n",
        (unsigned long)timeout_ms, expect);
    return ATS_ERR_TIMEOUT;
}

ats_status_t ATS_TcpOpen(const char *host, uint16_t port, uint32_t timeout_ms)
{
    char         cmd[ATS_LINE_MAX];
    ats_status_t st;

    if ((host == NULL) || !s_initialised) {
        return ATS_ERR_PARAM;
    }

    /* A stale link would silently swallow the handshake. */
    (void)ATS_TcpClose();
    ATS_Flush();

    (void)snprintf(cmd, sizeof(cmd), "AT+CIPSTART=\"TCP\",\"%s\",%u",
                   host, (unsigned)port);

    st = ATS_Command(cmd, "OK", timeout_ms);
    if (st != ATS_OK) {
        /* "ALREADY CONNECTED" comes back as ERROR on some builds even though
         * the socket is in fact usable. Trust the snooped link flag. */
        if (s_linked) {
            dbg("[ATS] CIPSTART reported error but link is up\r\n");
        } else {
            dbg("[ATS] TCP open to %s:%u failed (%d)\r\n",
                host, (unsigned)port, (int)st);
            return st;
        }
    }

    s_linked = true;
    dbg("[ATS] TCP open  %s:%u\r\n", host, (unsigned)port);
    return ATS_OK;
}

ats_status_t ATS_TcpClose(void)
{
    if (!s_initialised) {
        return ATS_ERR_PARAM;
    }

    /* Drain first. The module often emits an unsolicited "CLOSED" just before
     * we get here -- after an MQTT DISCONNECT, say -- and issuing AT+CIPCLOSE
     * on an already-closed link answers ERROR, which looks like a fault in the
     * log when nothing is actually wrong. */
    ATS_Poll();

    if (s_linked) {
        (void)ATS_Command("AT+CIPCLOSE", "OK", 2000U);
    }
    s_linked       = false;
    s_pending_recv = 0U;
    dbg("[ATS] TCP closed\r\n");
    return ATS_OK;
}

int ATS_TcpWrite(const uint8_t *buf, uint32_t len, uint32_t timeout_ms)
{
    char         cmd[32];
    uint32_t     sent = 0U;
    ats_status_t st;

    if ((buf == NULL) || (len == 0U) || !s_initialised) {
        return -(int)ATS_ERR_PARAM;
    }
    if (!s_linked) {
        return -(int)ATS_ERR_CLOSED;
    }
    if (s_overflowed) {
        return -(int)ATS_ERR_OVERFLOW;
    }

    while (sent < len) {
        uint32_t chunk = len - sent;
        if (chunk > ATS_TX_CHUNK_MAX) {
            chunk = ATS_TX_CHUNK_MAX;
        }

        (void)snprintf(cmd, sizeof(cmd), "AT+CIPSEND=%lu",
                       (unsigned long)chunk);

        /* The module answers "OK" then emits a bare ">" prompt with no CRLF.
         * demux_byte() pushes that prompt as its own line so it can be waited
         * on exactly like any other response. */
        st = ATS_Command(cmd, ">", timeout_ms);
        if (st != ATS_OK) {
            dbg("[ATS] no send prompt for %lu B (%d)\r\n",
                (unsigned long)chunk, (int)st);
            return -(int)st;
        }

        if (uart_send_raw(&buf[sent], chunk, ATS_TX_TIMEOUT_MS) != ATS_OK) {
            return -(int)ATS_ERR_UART;
        }
#if ATS_DEBUG
        dbg_dump("[ATS] tx", &buf[sent], chunk);
#endif

        /* Wait for the module to acknowledge the payload itself. Skipping this
         * would let the next AT+CIPSEND arrive while the module is still in
         * data mode, which desynchronises the command channel permanently. */
        {
            char     line[ATS_LINE_MAX];
            uint32_t start = HAL_GetTick();
            bool     done  = false;

            while (!done && !elapsed(start, timeout_ms)) {
                ATS_Poll();
                while (line_pop(line, sizeof(line))) {
                    if (strstr(line, "SEND OK") != NULL) {
                        done = true;
                        break;
                    }
                    if ((strstr(line, "SEND FAIL") != NULL) ||
                        (strstr(line, "ERROR")     != NULL)) {
                        dbg("[ATS] send rejected: %s\r\n", line);
                        return -(int)ATS_ERR_FAILED;
                    }
                }
            }
            if (!done) {
                dbg("[ATS] no SEND OK for %lu B\r\n", (unsigned long)chunk);
                return -(int)ATS_ERR_TIMEOUT;
            }
        }

        sent += chunk;
    }

    return (int)sent;
}

int ATS_TcpRead(uint8_t *buf, uint32_t len, uint32_t timeout_ms)
{
    uint32_t start;
    uint32_t got;

    if ((buf == NULL) || (len == 0U) || !s_initialised) {
        return -(int)ATS_ERR_PARAM;
    }
    if (s_overflowed) {
        return -(int)ATS_ERR_OVERFLOW;
    }

    start = HAL_GetTick();
    do {
        ATS_Poll();

        if (s_fifo_count > 0U) {
            got = fifo_get(buf, len);
#if ATS_DEBUG
            dbg_dump("[ATS] rx", buf, got);
#endif
            return (int)got;
        }

        /* Pull mode: nothing is buffered locally, but the module may be
         * holding bytes for us. Ask for them. */
        if ((s_rx_mode == ATS_RX_MODE_PULL) && (s_pending_recv > 0U)) {
            (void)pull_request(s_pending_recv);
            continue;
        }

        if (!s_linked) {
            return -(int)ATS_ERR_CLOSED;
        }
    } while (!elapsed(start, timeout_ms));

    return 0;   /* nothing available; not an error */
}

uint32_t ATS_TcpAvailable(void)
{
    ATS_Poll();
    return s_fifo_count;
}

bool ATS_IsLinked(void)
{
    ATS_Poll();
    return s_linked;
}

ats_rx_mode_t ATS_GetRxMode(void)
{
    return s_rx_mode;
}

void ATS_Flush(void)
{
    if (!s_initialised) {
        return;
    }

    /* Discard whatever the DMA has already landed without decoding it. */
    s_dma_tail = dma_head();

    s_state           = DEMUX_SCAN;
    s_line_len        = 0U;
    s_ipd_len         = 0U;
    s_ipd_is_recvdata = false;
    s_line_head       = 0U;
    s_line_tail       = 0U;
    s_line_count      = 0U;
    s_fifo_head       = 0U;
    s_fifo_tail       = 0U;
    s_fifo_count      = 0U;
    s_pending_recv    = 0U;

    /* Clear the sticky overflow flag too. Without this the only way out of an
     * overflow is ATS_Init(), which makes a single lost burst permanently
     * fatal -- every later read and write returns ATS_ERR_OVERFLOW even though
     * the link is fine. Discarding the buffered bytes is exactly what makes
     * the flag safe to clear: there is no longer a hole in the stream because
     * there is no longer a stream. Callers must still rebuild whatever
     * connection was in progress, which is why this is only called on the
     * reconnect path. */
    s_overflowed      = false;
}

bool ATS_HasOverflowed(void)
{
    return s_overflowed;
}

/******************************************************************************
 *                          Private Functions                                 *
 ******************************************************************************/

/* ---------------------------- DMA receive ------------------------------- */

/**
 * @brief Configure DMA1 Stream 5 Channel 4 for circular USART2 RX
 * @note  No NVIC line is enabled. HAL_DMA_Start (not _IT) leaves the stream's
 *        interrupt sources off, so the transfer runs entirely in hardware and
 *        this module is the only thing that ever looks at NDTR.
 */
static ats_status_t dma_rx_start(void)
{
    __HAL_RCC_DMA1_CLK_ENABLE();

    s_hdma_rx.Instance                 = DMA1_Stream5;
    s_hdma_rx.Init.Channel             = DMA_CHANNEL_4;
    s_hdma_rx.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    s_hdma_rx.Init.PeriphInc           = DMA_PINC_DISABLE;
    s_hdma_rx.Init.MemInc              = DMA_MINC_ENABLE;
    s_hdma_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    s_hdma_rx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    s_hdma_rx.Init.Mode                = DMA_CIRCULAR;
    s_hdma_rx.Init.Priority            = DMA_PRIORITY_HIGH;
    s_hdma_rx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;

    if (HAL_DMA_DeInit(&s_hdma_rx) != HAL_OK) {
        return ATS_ERR_UART;
    }
    if (HAL_DMA_Init(&s_hdma_rx) != HAL_OK) {
        return ATS_ERR_UART;
    }

    /* Clear any stale RXNE/ORE so the first DMA request is a real byte. */
    (void)huart2.Instance->SR;
    (void)huart2.Instance->DR;

    s_dma_tail = 0U;
    (void)memset(s_dma_buf, 0, sizeof(s_dma_buf));

    if (HAL_DMA_Start(&s_hdma_rx,
                      (uint32_t)&huart2.Instance->DR,
                      (uint32_t)s_dma_buf,
                      ATS_DMA_BUF_SIZE) != HAL_OK) {
        return ATS_ERR_UART;
    }

    /* Hand the receiver over to DMA. */
    SET_BIT(huart2.Instance->CR3, USART_CR3_DMAR);

    return ATS_OK;
}

/** @brief Where the DMA has written up to, derived from the NDTR countdown */
static uint32_t dma_head(void)
{
    uint32_t remaining = __HAL_DMA_GET_COUNTER(&s_hdma_rx);
    uint32_t head;

    if (remaining > ATS_DMA_BUF_SIZE) {
        remaining = ATS_DMA_BUF_SIZE;   /* cannot happen; cheap to be sure */
    }
    head = ATS_DMA_BUF_SIZE - remaining;
    if (head >= ATS_DMA_BUF_SIZE) {
        head = 0U;
    }

#if ATS_DEBUG
    {
        uint32_t pending = (head >= s_dma_tail)
                         ? (head - s_dma_tail)
                         : (ATS_DMA_BUF_SIZE - s_dma_tail + head);
        if (pending > ATS_DMA_WATERMARK) {
            dbg("[ATS] WARN: %lu B pending, poll faster\r\n",
                (unsigned long)pending);
        }
    }
#endif

    return head;
}

/* ---------------------------- demultiplexer ----------------------------- */

/** @brief True if the line under construction ends with @p suffix */
static bool line_endswith(const char *suffix)
{
    size_t n = strlen(suffix);

    if ((size_t)s_line_len < n) {
        return false;
    }
    return (memcmp(&s_line[s_line_len - n], suffix, n) == 0);
}

/**
 * @brief Feed one received byte through the demux
 *
 * @note  This is the only place that decides whether a byte is protocol text
 *        or opaque payload. Everything downstream of the FIFO is binary safe
 *        because nothing below this point ever inspects payload content.
 */
static void demux_byte(uint8_t b)
{
    switch (s_state) {

    case DEMUX_IPD_DATA:
        fifo_put(b);
        s_ipd_len--;
        if (s_ipd_len == 0U) {
            s_state = DEMUX_SCAN;
        }
        return;

    case DEMUX_IPD_LEN:
        if ((b >= '0') && (b <= '9')) {
            uint32_t next = (s_ipd_len * 10U) + (uint32_t)(b - '0');
            if (next > 65535U) {
                dbg("[ATS] bogus IPD length, resyncing\r\n");
                s_state    = DEMUX_SCAN;
                s_line_len = 0U;
                return;
            }
            s_ipd_len = next;
            return;
        }
        if (b == ':') {
            /* Payload follows immediately on the wire. */
            if (s_ipd_len == 0U) {
                s_state = DEMUX_SCAN;
                return;
            }
            if (s_ipd_is_recvdata) {
                s_pending_recv = (s_pending_recv > s_ipd_len)
                               ? (s_pending_recv - s_ipd_len) : 0U;
                s_pull_got_data = true;
            }
#if ATS_DEBUG
            dbg("[ATS] payload %lu B\r\n", (unsigned long)s_ipd_len);
#endif
            s_state = DEMUX_IPD_DATA;
            return;
        }
        if ((b == '\r') || (b == '\n')) {
            /* No colon: this is a pull-mode notification telling us how much
             * the module is holding. Nothing to copy yet.
             *
             * The figure is the module's TOTAL buffered amount, not the bytes
             * that just arrived -- so it is assigned, never added. Logged on
             * hardware: "1460 B waiting" then "2503 B waiting" for a single
             * 2503-byte flight, and "271", "542", "568" drained by one 568-byte
             * pull. Summing them left ~2.3 KB of phantom bytes that no payload
             * could ever decrement, so every idle read fired AT+CIPRECVDATA in
             * a tight loop for the rest of the session, each answered with a
             * bare OK. Data still flowed, which is why it went unnoticed. */
            s_pending_recv = s_ipd_len;
            s_ipd_notes++;
#if ATS_DEBUG
            dbg("[ATS] %lu B waiting at module\r\n", (unsigned long)s_ipd_len);
#endif
            s_state    = DEMUX_SCAN;
            s_line_len = 0U;
            return;
        }
        /* Anything else means we mis-parsed. Fall back to text scanning. */
        s_state    = DEMUX_SCAN;
        s_line_len = 0U;
        return;

    case DEMUX_SCAN:
    default:
        break;
    }

    /* ---- DEMUX_SCAN ---- */

    if (b == '\n') {
        if (s_line_len > 0U) {
            s_line[s_line_len] = '\0';
            line_snoop(s_line);
            line_push(s_line);
        }
        s_line_len = 0U;
        return;
    }
    if (b == '\r') {
        return;                     /* CR is never part of the content */
    }

    /* The AT+CIPSEND prompt is a bare '>' with no terminator. Publishing it as
     * a line is what lets ATS_TcpWrite wait for it like any other response. */
    if ((b == '>') && (s_line_len == 0U)) {
        line_push(">");
        return;
    }

    if (s_line_len < (ATS_LINE_MAX - 1U)) {
        s_line[s_line_len++] = (char)b;
    } else {
        /* Overlong line: keep the tail, which is where the verdict lives. */
        (void)memmove(&s_line[0], &s_line[1], ATS_LINE_MAX - 2U);
        s_line[ATS_LINE_MAX - 2U] = (char)b;
    }

    /* Data prefixes are recognised mid-line because they are not preceded by
     * a newline when they follow another response on the same line. */
    if (line_endswith("+IPD,")) {
        s_ipd_len         = 0U;
        s_ipd_is_recvdata = false;
        s_line_len        = 0U;
        s_state           = DEMUX_IPD_LEN;
    } else if (line_endswith("+CIPRECVDATA,")) {
        s_ipd_len         = 0U;
        s_ipd_is_recvdata = true;
        s_line_len        = 0U;
        s_state           = DEMUX_IPD_LEN;
    }
}

/** @brief Track link state from unsolicited responses, and log everything */
static void line_snoop(const char *text)
{
#if ATS_DEBUG
    dbg("[ATS] << %s\r\n", text);
#endif

    if ((strstr(text, "CLOSED")           != NULL) ||
        (strstr(text, "WIFI DISCONNECT")  != NULL)) {
        if (s_linked) {
            dbg("[ATS] link down\r\n");
        }
        s_linked       = false;
        s_pending_recv = 0U;
    } else if ((strcmp(text, "CONNECT")   == 0) ||
               (strstr(text, "ALREADY CONNECTED") != NULL)) {
        s_linked = true;
    }
}

/* ---------------------------- AT line ring ------------------------------ */

static void line_push(const char *text)
{
    if (s_line_count >= ATS_LINE_COUNT) {
        /* Ring full: drop the oldest. Losing an old line is always better
         * than losing the one that just arrived. */
        s_line_tail = (s_line_tail + 1U) % ATS_LINE_COUNT;
        s_line_count--;
    }

    (void)strncpy(s_lines[s_line_head], text, ATS_LINE_MAX - 1U);
    s_lines[s_line_head][ATS_LINE_MAX - 1U] = '\0';
    s_line_head = (s_line_head + 1U) % ATS_LINE_COUNT;
    s_line_count++;
}

static bool line_pop(char *out, uint32_t out_sz)
{
    if (s_line_count == 0U) {
        return false;
    }

    (void)strncpy(out, s_lines[s_line_tail], out_sz - 1U);
    out[out_sz - 1U] = '\0';
    s_line_tail = (s_line_tail + 1U) % ATS_LINE_COUNT;
    s_line_count--;
    return true;
}

/* ---------------------------- TCP byte FIFO ----------------------------- */

static void fifo_put(uint8_t b)
{
    if (s_fifo_count >= ATS_TCP_FIFO_SIZE) {
        if (!s_overflowed) {
            /* Unrecoverable for TLS: one lost byte desynchronises the record
             * stream for good, so flag it rather than silently continuing. */
            dbg("[ATS] FATAL: RX FIFO overflow, stream integrity lost\r\n");
            s_overflowed = true;
        }
        return;
    }

    s_fifo[s_fifo_head] = b;
    s_fifo_head = (s_fifo_head + 1U) % ATS_TCP_FIFO_SIZE;
    s_fifo_count++;
}

static uint32_t fifo_get(uint8_t *buf, uint32_t len)
{
    uint32_t n = (len < s_fifo_count) ? len : s_fifo_count;
    uint32_t i;

    for (i = 0U; i < n; i++) {
        buf[i] = s_fifo[s_fifo_tail];
        s_fifo_tail = (s_fifo_tail + 1U) % ATS_TCP_FIFO_SIZE;
    }
    s_fifo_count -= n;
    return n;
}

/* ------------------------------ helpers --------------------------------- */

static ats_status_t uart_send_raw(const uint8_t *buf, uint32_t len,
                                  uint32_t timeout_ms)
{
    HAL_StatusTypeDef hs;

    /* Blocking on purpose. Single-owner threading means nothing else wants
     * the port, and it keeps the caller's buffer valid for the whole
     * transfer -- unlike the interrupt-driven path in SYS_Logger.c, which
     * hands a stack buffer to HAL_UART_Transmit_IT. */
    hs = HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)len, timeout_ms);
    return (hs == HAL_OK) ? ATS_OK : ATS_ERR_UART;
}

/** @brief Tick-wraparound-safe deadline test */
static bool elapsed(uint32_t start, uint32_t timeout_ms)
{
    return ((uint32_t)(HAL_GetTick() - start) >= timeout_ms);
}

/**
 * @brief Decide between push and pull reception at runtime
 *
 * @note  AT+CIPRECVMODE exists only on newer AT firmwares. Because the ESP-01
 *        image must not be reflashed, support is probed rather than assumed:
 *        if the command is rejected we simply stay in push mode, which every
 *        firmware supports.
 */
static ats_status_t probe_rx_mode(void)
{
    if (ATS_Command("AT+CIPRECVMODE=1", "OK", 1000U) == ATS_OK) {
        s_rx_mode = ATS_RX_MODE_PULL;
        dbg("[ATS] CIPRECVMODE supported, using pull mode\r\n");
    } else {
        s_rx_mode = ATS_RX_MODE_PUSH;
        dbg("[ATS] CIPRECVMODE not supported, using push mode\r\n");
    }
    return ATS_OK;
}

/** @brief Pull mode: ask the module to hand over up to @p want buffered bytes */
static ats_status_t pull_request(uint32_t want)
{
    char         cmd[32];
    ats_status_t st;
    uint32_t     notes_before;

    if (want > ATS_RECV_CHUNK) {
        want = ATS_RECV_CHUNK;
    }
    if (want > (ATS_TCP_FIFO_SIZE - s_fifo_count)) {
        want = ATS_TCP_FIFO_SIZE - s_fifo_count;
    }
    if (want == 0U) {
        return ATS_OK;
    }

    (void)snprintf(cmd, sizeof(cmd), "AT+CIPRECVDATA=%lu",
                   (unsigned long)want);

    s_pull_got_data = false;
    notes_before    = s_ipd_notes;
    st = ATS_Command(cmd, "OK", 2000U);

    /* A pull answered with OK and no "+CIPRECVDATA,<n>:" payload is the module
     * saying it holds nothing, whatever our counter believes. Trust it and
     * zero the counter, so that any future miscount -- a notification missed
     * during a busy moment, or one double-counted -- costs a single empty pull
     * instead of polling the module for the rest of the session. */
    if ((st == ATS_OK) && !s_pull_got_data && (s_ipd_notes == notes_before)) {
        /* ...unless a fresh "+IPD,<n>" arrived while the command was in
         * flight. That figure is newer than the empty answer and must win,
         * or the bytes it announces would sit at the module unclaimed until
         * something else happened to arrive. */
        s_pending_recv = 0U;
    }
    return st;
}

/* ------------------------------ debug out ------------------------------- */

static void dbg(const char *fmt, ...)
{
#if ATS_DEBUG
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

static void dbg_dump(const char *label, const uint8_t *buf, uint32_t len)
{
#if ATS_DEBUG
    uint32_t show = (len < ATS_DEBUG_DUMP_MAX) ? len : ATS_DEBUG_DUMP_MAX;
    uint32_t i;

    dbg("%s %lu B:", label, (unsigned long)len);
    for (i = 0U; i < show; i++) {
        dbg(" %02X", buf[i]);
    }
    dbg((show < len) ? " ...\r\n" : "\r\n");
#else
    (void)label; (void)buf; (void)len;
#endif
}

#endif /* ESP_USE_AT_STREAM || TLS_AT_STREAM_BRINGUP */
