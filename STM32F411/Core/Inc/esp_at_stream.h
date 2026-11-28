/*******************************************************************************
 * @file    esp_at_stream.h
 * @brief   Byte-stream transport over the ESP-01 AT interface
 *
 * @details
 * WHY THIS MODULE EXISTS
 * ----------------------
 * The original ESP8266_Handler.c decodes MQTT inside the UART RX interrupt: the
 * ISR byte-matches "+IPD,<n>:", pulls out topic and payload, and re-arms itself
 * with an exact expected length. That works for one hand-rolled protocol with
 * small fixed messages, and it cannot be made to work for TLS:
 *
 *   - TLS records are binary. The existing path null-terminates received data
 *     so strstr() can scan it (ESP8266_Handler.c:350), which corrupts any
 *     record containing a zero byte -- i.e. essentially all of them.
 *   - A TLS record does not arrive in one +IPD chunk. Reassembly across chunk
 *     boundaries is required, and an ISR that must know the length up front
 *     cannot do it.
 *   - wolfSSL calls a blocking-style read/write callback from task context.
 *     There must be a buffer between the wire and that callback.
 *
 * So this module replaces the receive architecture with the conventional one:
 * DMA moves bytes into a circular buffer with no CPU involvement, and a
 * demultiplexer running in TASK context splits that stream into two things:
 *
 *      AT response lines  ---> line ring    (consumed by ATS_Command)
 *      +IPD payload bytes ---> TCP RX FIFO  (consumed by ATS_TcpRead)
 *
 * Nothing above this layer knows the transport is AT commands. That is the
 * whole point: mqtt_transport.c can then be four thin callbacks.
 *
 * THREADING
 * ---------
 * Single owner. Exactly one task may call the ATS_* functions. There are no
 * locks and none are needed, which is also what lets wolfSSL be built
 * SINGLE_THREADED. ATS_Poll() must be called from that same task.
 *
 * The one exception is the DMA controller, which writes into s_dma_buf with no
 * synchronisation at all. That is safe because DMA only ever writes and the
 * consumer only ever reads, with the hardware NDTR register as the single
 * source of truth for the boundary.
 *
 * @version 1.0
 ******************************************************************************/

#ifndef ESP_AT_STREAM_H
#define ESP_AT_STREAM_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/******************************************************************************
 *                             Module Config                                  *
 ******************************************************************************/

/** Circular DMA landing buffer. Must absorb whatever arrives between two
 *  ATS_Poll() calls. At 115200 baud that is ~11.5 bytes/ms, so 1 KB tolerates
 *  a ~89 ms scheduling gap before the DMA wraps over unread data. */
#define ATS_DMA_BUF_SIZE        1024U

/** TCP receive FIFO. Sized above the 4096-byte TLS record limit
 *  (WOLFSSL_SSL_MAX_CONTENT_LEN) so a whole record plus its header can be held
 *  while wolfSSL is still consuming the previous one. Overflow is unrecoverable
 *  for TLS -- a single lost byte desynchronises the record stream and the
 *  session cannot continue -- so this is deliberately generous. */
#define ATS_TCP_FIFO_SIZE       4608U

/** AT response line ring. Lines are short ("OK", "ERROR", "CONNECT", "+IPD"
 *  headers are consumed separately), but several can queue up while a command
 *  is being processed. */
#define ATS_LINE_MAX            96U
#define ATS_LINE_COUNT          10U

/** Largest single AT+CIPSEND. The ESP-01 accepts up to 2048, but smaller
 *  chunks fail faster and recover more cleanly, and TLS records get fragmented
 *  by the write path anyway. */
#define ATS_TX_CHUNK_MAX        1024U

/******************************************************************************
 *                          Public Data Types                                 *
 ******************************************************************************/

typedef enum {
    ATS_OK = 0,
    ATS_ERR_PARAM,          /**< bad argument                                */
    ATS_ERR_UART,           /**< HAL rejected a UART/DMA operation           */
    ATS_ERR_TIMEOUT,        /**< expected response never arrived             */
    ATS_ERR_FAILED,         /**< module answered ERROR / FAIL                */
    ATS_ERR_CLOSED,         /**< TCP link is not open                        */
    ATS_ERR_OVERFLOW        /**< RX FIFO overran; stream integrity lost      */
} ats_status_t;

/** Passive-receive capability, probed once at init via AT+GMR / AT+CIPRECVMODE.
 *  Push mode requires reassembling unsolicited +IPD chunks; pull mode lets us
 *  ask for data only when we want it, which is far more robust. */
typedef enum {
    ATS_RX_MODE_PUSH = 0,   /**< unsolicited "+IPD,<len>:<data>"             */
    ATS_RX_MODE_PULL        /**< AT+CIPRECVMODE=1, data fetched on demand    */
} ats_rx_mode_t;

/******************************************************************************
 *                      Public Function Prototypes                            *
 ******************************************************************************/

/**
 * @brief Bring up DMA reception and probe the module
 * @note  Must be called BEFORE any FreeRTOS task starts using the stream, and
 *        AFTER MX_USART2_UART_Init(). Do not mix with the legacy
 *        HAL_UART_Receive_IT path on USART2 -- they fight over the same
 *        peripheral.
 */
ats_status_t ATS_Init(void);

/**
 * @brief Move bytes from the DMA buffer through the demultiplexer
 * @note  Call often from the owning task. Everything else in this module calls
 *        it internally while waiting, so an explicit call is only needed when
 *        idling.
 */
void ATS_Poll(void);

/**
 * @brief Send an AT command and wait for an expected substring
 * @param cmd         Command WITHOUT trailing CRLF (added here)
 * @param expect      Substring that means success, e.g. "OK". NULL = fire and
 *                    forget.
 * @param timeout_ms  Give up after this long
 * @return ATS_OK, ATS_ERR_FAILED if "ERROR"/"FAIL" arrived first, else timeout
 */
ats_status_t ATS_Command(const char *cmd, const char *expect,
                         uint32_t timeout_ms);

/** @brief Open a TCP connection (CIPMUX=0, single link) */
ats_status_t ATS_TcpOpen(const char *host, uint16_t port, uint32_t timeout_ms);

/** @brief Close the TCP connection. Safe to call when already closed. */
ats_status_t ATS_TcpClose(void);

/**
 * @brief Write bytes to the open TCP link, fragmenting as needed
 * @return Bytes written, or a negative ats_status_t on failure
 * @note   Binary safe. No NUL termination, no string scanning of payload.
 */
int ATS_TcpWrite(const uint8_t *buf, uint32_t len, uint32_t timeout_ms);

/**
 * @brief Read up to len bytes from the TCP receive FIFO
 * @param timeout_ms 0 = return immediately with whatever is buffered
 * @return Bytes read (may be < len), or a negative ats_status_t on failure
 */
int ATS_TcpRead(uint8_t *buf, uint32_t len, uint32_t timeout_ms);

/** @brief Bytes currently sitting in the TCP receive FIFO */
uint32_t ATS_TcpAvailable(void);

/** @brief True while the module reports the TCP link as up */
bool ATS_IsLinked(void);

/** @brief Which receive mode the probe settled on */
ats_rx_mode_t ATS_GetRxMode(void);

/**
 * @brief Drop any buffered AT lines and TCP bytes, and clear the overflow flag
 * @note  Use before starting a handshake so stale data cannot be mistaken for
 *        part of the new session.
 * @note  This is the only way out of an overflow short of ATS_Init(). Call it
 *        on the reconnect path, never mid-session: it discards bytes that a
 *        TLS record may be waiting on.
 */
void ATS_Flush(void);

/** @brief True once the FIFO has overflowed; the link must be torn down
 *  @note  Sticky until ATS_Flush() or ATS_Init(). A hole in the byte stream is
 *         unrecoverable for TLS -- every later MAC check would fail -- so the
 *         flag deliberately outlives the event that caused it. */
bool ATS_HasOverflowed(void);

#ifdef __cplusplus
}
#endif

#endif /* ESP_AT_STREAM_H */
