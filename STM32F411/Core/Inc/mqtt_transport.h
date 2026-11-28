/*******************************************************************************
 * @file    mqtt_transport.h
 * @brief   wolfMQTT network layer over the ESP-01 AT byte stream, with TLS
 *
 * @details
 * This is the seam between wolfMQTT and the hardware. wolfMQTT wants four
 * function pointers that look like a socket; esp_at_stream.c provides exactly
 * that, so the whole layer is thin by design:
 *
 *      MqttNet.connect     -> ATS_TcpOpen
 *      MqttNet.read        -> ATS_TcpRead
 *      MqttNet.write       -> ATS_TcpWrite
 *      MqttNet.disconnect  -> ATS_TcpClose
 *
 * TLS sits above that and is owned by wolfMQTT's own mqtt_socket.c: it calls
 * wolfSSL_connect and routes the record layer back through the same four
 * callbacks. What this module contributes is the MqttTlsCb, which builds the
 * WOLFSSL_CTX before wolfMQTT would build a default one.
 *
 * WHY THE CALLBACK MUST BUILD THE CTX ITSELF
 * ------------------------------------------
 * If the callback leaves client->tls.ctx NULL, wolfMQTT creates a context and
 * then calls wolfSSL_CTX_set_verify(ctx, WOLFSSL_VERIFY_NONE, 0)
 * (mqtt_socket.c:444). That would negotiate a perfectly healthy encrypted
 * session with an entirely unauthenticated peer -- encryption without
 * authentication, which is worth very little against an attacker who can
 * reach the network. So the callback constructs the context, loads the trust
 * anchor and sets WOLFSSL_VERIFY_PEER itself.
 *
 * IDENTITY CHECKING
 * -----------------
 * The broker is addressed by IP literal, so identity is checked with
 * wolfSSL_check_ip_address() against the certificate's iPAddress SANs.
 * See the WOLFSSL_IP_ALT_NAME note in user_settings.h for why the
 * domain-name API cannot be used here.
 *
 * @version 1.0
 ******************************************************************************/

#ifndef MQTT_TRANSPORT_H
#define MQTT_TRANSPORT_H

#include <stdint.h>
#include <stdbool.h>

#include "wolfmqtt/mqtt_client.h"

#ifdef __cplusplus
extern "C" {
#endif

/******************************************************************************
 *                             Module Config                                  *
 ******************************************************************************/

/** wolfMQTT packet buffers. MQTT control packets here are tiny (a CONNECT is
 *  ~30 bytes, a publish a few hundred); 1 KB leaves generous headroom without
 *  competing with the TLS pool. */
#define MQTT_TRANSPORT_TX_BUF_SZ    1024
#define MQTT_TRANSPORT_RX_BUF_SZ    1024

/******************************************************************************
 *                      Public Function Prototypes                            *
 ******************************************************************************/

/**
 * @brief Populate a MqttNet with the ESP-01 AT stream callbacks
 * @param net Structure to fill; must outlive the MqttClient
 * @return MQTT_CODE_SUCCESS or a wolfMQTT error code
 * @note   Does not touch the radio. ATS_Init() and the Wi-Fi join must already
 *         have happened.
 */
int MQTT_TRANSPORT_NetInit(MqttNet *net);

/**
 * @brief wolfMQTT TLS setup callback -- pass as the cb argument of
 *        MqttClient_NetConnect()
 * @param client The client being connected
 * @return WOLFSSL_SUCCESS on success
 * @note   Builds the WOLFSSL_CTX and WOLFSSL, loads the CA from
 *         mqtt_ca_cert.c, enables peer verification and arms the identity
 *         check against the host set by MQTT_TRANSPORT_SetPeerAddress().
 *         Whether that check inspects iPAddress or dNSName SANs -- and whether
 *         SNI is sent -- follows the form of the address itself.
 */
int MQTT_TRANSPORT_TlsCb(MqttClient *client);

/**
 * @brief Record which address the certificate must be valid for
 * @param host DNS name ("vmc.silicon-mind.com") or IPv4 literal
 *             ("192.168.137.1"). Must stay valid until connect. The form
 *             decides which SAN type is matched, so it has to be the address
 *             actually dialled -- not an equivalent for it.
 * @note   Call before MqttClient_NetConnect(). Without it the TLS callback has
 *         nothing to check identity against and will refuse to continue,
 *         rather than silently accepting any certificate the CA signed.
 */
void MQTT_TRANSPORT_SetPeerAddress(const char *host);

/** @brief Release the WOLFSSL/WOLFSSL_CTX owned by the TLS callback */
void MQTT_TRANSPORT_TlsCleanup(MqttClient *client);

/** @brief Human-readable summary of the last TLS failure, or "" if none */
const char *MQTT_TRANSPORT_LastTlsError(void);

/**
 * @brief Print the static pool's per-bucket occupancy on the debug UART
 * @note  This is the diagnostic for any allocation failure. The static
 *        allocator runs out of BLOCKS in a size class long before it runs out
 *        of bytes, so "pool 60% free" and "allocation failed" are not
 *        contradictory -- only the per-bucket table distinguishes them.
 *        A total of 0 in any row means the pool is too small for the
 *        WOLFMEM_BUCKETS layout in user_settings.h.
 */
void MQTT_TRANSPORT_DumpPool(void);

#ifdef __cplusplus
}
#endif

#endif /* MQTT_TRANSPORT_H */
