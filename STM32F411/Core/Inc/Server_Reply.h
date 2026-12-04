/*******************************************************************************
 * @file    Server_Reply.h
 * @author  Amr Mohamed
 * @brief   Header file for the server reply module
 *
 * @details
 * Single entry point for publishing a reply to the server on the main publish
 * topic (QoS 1). Each reply type has a compile-time enable switch, and a
 * master switch disables all replies.
 *
 * Format rule: fields are separated by ':'. When a reply carries a session id,
 * the session id is always the LAST field and nothing comes after it. Any
 * reason or status field goes before the session id.
 *
 * @version 1.0
 * @date    2026-11-28
 ******************************************************************************/

#ifndef SERVER_REPLY_H_
#define SERVER_REPLY_H_

/******************************************************************************
 *                                Includes                                    *
 ******************************************************************************/
#include <stdint.h>
#include <stdbool.h>

/******************************************************************************
 *                             Module Config                                  *
 ******************************************************************************/
/* Each switch can be overridden from the compiler command line (-D...) */
#ifndef SRV_REPLY_ENABLE_ALL
#define SRV_REPLY_ENABLE_ALL                 1   /* master switch: 0 = send nothing */
#endif
#ifndef SRV_REPLY_EN_ACTIVATION_ACK
#define SRV_REPLY_EN_ACTIVATION_ACK          1
#endif
#ifndef SRV_REPLY_EN_ACTIVATION_REJECTED
#define SRV_REPLY_EN_ACTIVATION_REJECTED     1
#endif
#ifndef SRV_REPLY_EN_ACTIVATION_FAILED
#define SRV_REPLY_EN_ACTIVATION_FAILED       1
#endif
#ifndef SRV_REPLY_EN_ORDER_SUMMARY
#define SRV_REPLY_EN_ORDER_SUMMARY           1
#endif
#ifndef SRV_REPLY_EN_STATUS
#define SRV_REPLY_EN_STATUS                  1
#endif
#ifndef SRV_REPLY_EN_ALIVE
#define SRV_REPLY_EN_ALIVE                   1
#endif
#ifndef SRV_REPLY_EN_UNKNOWN
#define SRV_REPLY_EN_UNKNOWN                 1
#endif

/******************************************************************************
 *                          Macros & Constants                                *
 ******************************************************************************/

/******************************************************************************
 *                          Type Definitions                                  *
 ******************************************************************************/
typedef enum {
    SRV_REPLY_ACTIVATION_ACK,       /* "ACTIVATION_ACK:<sid>" */
    SRV_REPLY_ACTIVATION_REJECTED,  /* "ACTIVATION_REJECTED:BUSY:<sid>" or "ACTIVATION_REJECTED:INVALID:<sid>" */
    SRV_REPLY_ACTIVATION_FAILED,    /* "ACTIVATION_FAILED:NOT_ENABLED:<sid>" */
    SRV_REPLY_ORDER_SUMMARY,        /* "ORDER_SUMMARY:<item>:<price>:<SUCCESS|FAILURE|TIMEOUT>:<sid>" */
    SRV_REPLY_STATUS,               /* "STATUS:READY:<sid>" */
    SRV_REPLY_ALIVE,                /* "ALIVE" */
    SRV_REPLY_UNKNOWN,              /* "unknownTopic" */
    SRV_REPLY_MAX                   /* must be last */
} srv_reply_id_t;

/******************************************************************************
 *                      Public Function Prototypes                           *
 ******************************************************************************/
/**
 * @brief Format a reply and queue it for publishing on the main publish topic (QoS 1)
 *
 * Non-blocking: no mutex and no delay, safe to call from any task (not from an ISR).
 * The payload is formatted into a local buffer of ESP_TASK_MAX_MESSAGE_LEN bytes.
 * If the text does not fit, nothing is sent (a truncated reply would corrupt the
 * trailing session id) and an error is logged.
 *
 * How to add a new reply:
 *   1. Add an enum value to srv_reply_id_t (before SRV_REPLY_MAX).
 *   2. Add a SRV_REPLY_EN_xxx switch in Module Config.
 *   3. Add a row to the table in Server_Reply.c.
 *   4. Call SRV_Reply() with the new id.
 *
 * @param id  Reply type
 * @param fmt printf-style format of the payload (session id, if any, is the last field)
 * @return true if the reply was queued; false if disabled, the arguments are bad,
 *         the payload was truncated, or the publish queue is full (errors are logged)
 */
bool SRV_Reply(srv_reply_id_t id, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

#endif /* SERVER_REPLY_H_ */
