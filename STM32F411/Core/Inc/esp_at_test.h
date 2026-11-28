/*******************************************************************************
 * @file    esp_at_test.h
 * @brief   Bring-up harness for the esp_at_stream transport (milestone M2.0)
 *
 * @details
 * WHAT THIS PROVES
 * ----------------
 * That the new receive architecture -- circular DMA, task-context demux, a
 * binary-safe TCP FIFO -- actually carries a real protocol on real hardware,
 * BEFORE wolfMQTT and wolfSSL are stacked on top of it.
 *
 * It does that by speaking MQTT 3.1.1 by hand over plaintext port 1883:
 * CONNECT, CONNACK, PUBLISH, DISCONNECT. Hand-rolled deliberately -- if this
 * passes, any later failure is unambiguously in wolfMQTT or in TLS, not in the
 * transport. That is the whole value of the checkpoint.
 *
 * Everything is narrated on the debug UART (USART6 @ 115200), including a hex
 * dump of every packet in both directions, so a failure can be diagnosed from
 * the log alone without a logic analyser.
 *
 * HOW TO RUN IT
 * -------------
 *   1. Add TLS_AT_STREAM_BRINGUP to the project's preprocessor symbols.
 *   2. Set ATS_TEST_SSID / ATS_TEST_PASS below to the hotspot credentials.
 *   3. Start mosquitto on the host, then flash and watch USART6.
 *
 * While TLS_AT_STREAM_BRINGUP is defined this harness OWNS USART2, so the
 * legacy ESP8266_Handler path is not started. The two cannot coexist: one
 * drives the port with DMA, the other with HAL_UART_Receive_IT.
 *
 * @version 1.0
 ******************************************************************************/

#ifndef ESP_AT_TEST_H
#define ESP_AT_TEST_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/******************************************************************************
 *                             Module Config                                  *
 ******************************************************************************/

/* Access point the ESP-01 should join. Override from the build if preferred;
 * these are the Windows Mobile Hotspot defaults used in the lab. */
#ifndef ATS_TEST_SSID
#define ATS_TEST_SSID       "LAPTOP"
#endif
#ifndef ATS_TEST_PASS
#define ATS_TEST_PASS       "01289878405"
#endif

/* Broker. Defaults to whatever ESP8266_Handler.h already points at, so the
 * lab address lives in exactly one place. */
#ifndef ATS_TEST_BROKER
#define ATS_TEST_BROKER     ESP_DEFAULT_MQTT_BROKER
#endif
#ifndef ATS_TEST_PORT
#define ATS_TEST_PORT       ESP_DEFAULT_MQTT_PORT
#endif

#define ATS_TEST_CLIENT_ID  "STM32-ATS-TEST"
#define ATS_TEST_TOPIC      "vmc/test/bringup"
#define ATS_TEST_PAYLOAD    "hello from esp_at_stream"

/******************************************************************************
 *                      Public Function Prototypes                            *
 ******************************************************************************/

/**
 * @brief Run the full transport bring-up sequence
 * @return true if every stage passed
 * @note   Blocking, and can take ~30 s if the AP is slow to associate. Call
 *         from main() before the scheduler starts, like CRYPTO_SELFTEST_Run().
 */
bool ESP_AT_TEST_Run(void);

/**
 * @brief True if the transport is up and the ESP-01 has joined the AP
 * @note  Reported separately from the pass/fail verdict on purpose: the
 *        plaintext MQTT round trip can fail (broker not listening on 1883,
 *        say) while the radio is perfectly healthy, and in that case the TLS
 *        harness can still run. Tying the two together would make one broken
 *        listener block the milestone that matters.
 */
bool ESP_AT_TEST_NetworkReady(void);

#ifdef __cplusplus
}
#endif

#endif /* ESP_AT_TEST_H */
