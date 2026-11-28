/*******************************************************************************
 * @file    mqtt_tls_test.h
 * @brief   End-to-end TLS + wolfMQTT bring-up harness (milestone M3)
 *
 * @details
 * WHAT THIS PROVES
 * ----------------
 * The whole stack, on target, against the lab broker:
 *
 *      wolfMQTT  ->  wolfSSL (TLS 1.2/1.3, P-256)  ->  esp_at_stream  ->  ESP-01
 *
 * Milestone M2 (esp_at_test.c) already showed the transport carries MQTT in
 * the clear. This adds the two things that were missing: a real TLS handshake
 * with certificate verification, and wolfMQTT instead of hand-rolled packets.
 * Running M2 first is what makes an M3 failure interpretable -- if plaintext
 * passed and this fails, the fault is in TLS, not in the radio or the wiring.
 *
 * The run also reports peak static-pool usage, which is the number that
 * decides whether WOLFSSL_PORT_POOL_SIZE is right. It is a measurement this
 * milestone exists to produce, not a diagnostic.
 *
 * NEGATIVE TESTING
 * ----------------
 * A handshake that succeeds proves less than it looks like. Passing this test
 * does NOT show that a bad certificate would be rejected -- for that, see the
 * negative checks listed at the end of the run, which must be performed by
 * pointing the firmware at a deliberately wrong broker. A build that trusts
 * everything passes the positive test perfectly.
 *
 * HOW TO RUN IT
 * -------------
 *   1. Add TLS_MQTT_BRINGUP to the project's preprocessor symbols.
 *   2. Make sure mosquitto is listening on 8883 with the generated server
 *      certificate, and that the broker address is in that cert's SAN list.
 *   3. Flash and watch USART6 @ 115200.
 *
 * @version 1.0
 ******************************************************************************/

#ifndef MQTT_TLS_TEST_H
#define MQTT_TLS_TEST_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/******************************************************************************
 *                             Module Config                                  *
 ******************************************************************************/

/* Broker address. MUST appear in the server certificate's SAN list or the
 * identity check will (correctly) reject the connection. */
#ifndef MQTT_TLS_TEST_BROKER
#define MQTT_TLS_TEST_BROKER    ESP_DEFAULT_MQTT_BROKER
#endif
#ifndef MQTT_TLS_TEST_PORT
#define MQTT_TLS_TEST_PORT      ESP_TLS_MQTT_PORT
#endif

#define MQTT_TLS_TEST_CLIENT_ID "STM32-TLS-TEST"
#define MQTT_TLS_TEST_TOPIC     "vmc/test/tls"
#define MQTT_TLS_TEST_PAYLOAD   "hello over TLS from STM32F411"

/******************************************************************************
 *                      Public Function Prototypes                            *
 ******************************************************************************/

/**
 * @brief Run the full TLS + MQTT bring-up sequence
 * @param network_ready true if ATS_Init() and the Wi-Fi join have already
 *                      happened (i.e. the M2 harness ran first)
 * @return true if the handshake, CONNACK and publish all succeeded
 * @note   Blocking, and can take ~30 s. Call from main() before the scheduler
 *         starts, like CRYPTO_SELFTEST_Run().
 */
bool MQTT_TLS_TEST_Run(bool network_ready);

#ifdef __cplusplus
}
#endif

#endif /* MQTT_TLS_TEST_H */
