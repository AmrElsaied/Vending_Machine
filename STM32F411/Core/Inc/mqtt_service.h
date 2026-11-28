/*******************************************************************************
 * @file    mqtt_service.h
 * @brief   TLS MQTT connection service -- owns the wolfMQTT session
 *
 * @details Replaces the AT-command MQTT path in ESP8266_Handler.c with a
 *          wolfSSL/wolfMQTT session carried over esp_at_stream. The ESP-01 is
 *          used as a raw TCP pipe and never sees plaintext.
 *
 *          Named mqtt_service rather than mqtt_client because wolfMQTT already
 *          ships a mqtt_client.c; two objects with the same basename in one
 *          link is a trap worth avoiding.
 *
 * @warning SINGLE-THREADED. Every function here must be called from the same
 *          task -- espCommunicationTask. wolfMQTT keeps its own tx/rx buffers
 *          and partial-packet state in MqttClient, and esp_at_stream requires
 *          its poll to come from one context. Calling MQTT_SVC_Publish() from
 *          another task will corrupt a transfer in progress. Other tasks reach
 *          this through espPublishQueue, which is what they already do.
 ******************************************************************************/

#ifndef MQTT_SERVICE_H
#define MQTT_SERVICE_H

#include <stdbool.h>
#include <stdint.h>

/** Connection states, in the order they are normally traversed. */
typedef enum {
    MQTT_SVC_ST_INIT = 0,   /**< transport and wolfSSL not yet up            */
    MQTT_SVC_ST_WIFI,       /**< associating with the access point           */
    MQTT_SVC_ST_TLS,        /**< TCP open + TLS handshake                    */
    MQTT_SVC_ST_CONNECT,    /**< MQTT CONNECT / SUBSCRIBE                    */
    MQTT_SVC_ST_ONLINE,     /**< session live, draining inbound              */
    MQTT_SVC_ST_BACKOFF     /**< waiting before the next attempt             */
} mqtt_svc_state_t;

/**
 * @brief Inbound message sink
 * @param topic   NUL-terminated topic
 * @param message NUL-terminated payload
 * @note Called from the owning task, inside MQTT_SVC_Poll(). Keep it short --
 *       time spent here is time inbound records are not being drained. Handing
 *       the work to another task is the intended pattern.
 */
typedef void (*mqtt_svc_msg_cb_t)(const char *topic, const char *message);

/**
 * @brief Register the inbound message sink
 * @param cb Sink, or NULL to discard inbound messages
 * @note Set this before MQTT_SVC_Poll() first reaches ONLINE, or the first
 *       retained message the broker sends on subscribe will be dropped.
 */
void MQTT_SVC_SetMessageHandler(mqtt_svc_msg_cb_t cb);

/**
 * @brief One-time setup -- entropy, static pool, AT transport, wolfMQTT client
 * @return true on success; false leaves the service permanently in INIT
 * @note Safe to call more than once. Does not connect; the first
 *       MQTT_SVC_Poll() starts that.
 */
bool MQTT_SVC_Init(void);

/**
 * @brief Drive the connection state machine one step
 *
 * @details Must be called regularly -- roughly every 250 ms. The interval is
 *          not a comfort setting: in AT pull mode, bytes the module has
 *          received sit in its buffer until something reads them, and TLS 1.3
 *          sends records nobody asked for (NewSessionTicket after the
 *          handshake, KeyUpdate later) alongside MQTT PINGRESP. Leave those
 *          unread for long enough and the module's buffer fills, which stalls
 *          the record stream and eventually drops the session.
 *
 * @note Blocks for up to a few seconds while connecting. That is deliberate --
 *       there is nothing to publish while offline, and the MDB tasks run at a
 *       higher priority and are unaffected.
 */
void MQTT_SVC_Poll(void);

/**
 * @brief Publish, if the session is live
 * @param topic   NUL-terminated topic
 * @param message NUL-terminated payload
 * @param qos     0 or 1
 * @return true if the broker accepted it; false if offline or the send failed
 * @note A false return drops the message. Callers that need delivery should
 *       re-queue; the existing espPublishQueue callers treat publishes as
 *       best-effort, which is unchanged from the AT implementation.
 */
bool MQTT_SVC_Publish(const char *topic, const char *message, uint8_t qos);

/** @brief true when the MQTT session is established */
bool MQTT_SVC_IsOnline(void);

/** @brief Current state, for logging */
mqtt_svc_state_t MQTT_SVC_GetState(void);

/** @brief Human-readable name for a state */
const char *MQTT_SVC_StateName(mqtt_svc_state_t st);

/**
 * @brief Send an MQTT PINGREQ to keep the session alive
 * @return true if the broker answered
 * @note Only needed if the caller wants to force one. MQTT_SVC_Poll() already
 *       pings on its own schedule.
 */
bool MQTT_SVC_Ping(void);

#endif /* MQTT_SERVICE_H */
