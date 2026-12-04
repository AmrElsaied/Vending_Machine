/*******************************************************************************
 * @file    Server_Reply.c
 * @author  Amr Mohamed
 * @brief   Source file for the server reply module
 *
 * @details
 * Formats and queues replies to the server through ESP_RequestPublish().
 * Each reply type can be switched off at compile time.
 *
 * @version 1.0
 * @date    2026-11-28
 ******************************************************************************/

/******************************************************************************
 *                                Includes                                    *
 ******************************************************************************/
#include "Server_Reply.h"
#include <stdio.h>
#include <stdarg.h>
#include "ESP8266_Handler.h"
#include "system_tasks.h"
#include "SYS_Logger.h"

/******************************************************************************
 *                             Module Config                                  *
 ******************************************************************************/

/******************************************************************************
 *                            Private Macros                                  *
 ******************************************************************************/
#define SRV_REPLY_QOS       1U      /* QoS used for every server reply */

/******************************************************************************
 *                         Private Data Types                                 *
 ******************************************************************************/
typedef struct {
    bool enabled;               /* Reply is compiled in */
    const char *name;           /* Name used in debug logs */
} srv_reply_entry_t;

/******************************************************************************
 *                          Private Variables                                 *
 ******************************************************************************/
#define SRV_REPLY_ENTRY(sw, str) { .enabled = ((SRV_REPLY_ENABLE_ALL) != 0) && ((sw) != 0), .name = (str) }

/* Indexed by srv_reply_id_t */
static const srv_reply_entry_t srv_reply_table[] = {
    [SRV_REPLY_ACTIVATION_ACK]      = SRV_REPLY_ENTRY(SRV_REPLY_EN_ACTIVATION_ACK,      "ACTIVATION_ACK"),
    [SRV_REPLY_ACTIVATION_REJECTED] = SRV_REPLY_ENTRY(SRV_REPLY_EN_ACTIVATION_REJECTED, "ACTIVATION_REJECTED"),
    [SRV_REPLY_ACTIVATION_FAILED]   = SRV_REPLY_ENTRY(SRV_REPLY_EN_ACTIVATION_FAILED,   "ACTIVATION_FAILED"),
    [SRV_REPLY_ORDER_SUMMARY]       = SRV_REPLY_ENTRY(SRV_REPLY_EN_ORDER_SUMMARY,       "ORDER_SUMMARY"),
    [SRV_REPLY_STATUS]              = SRV_REPLY_ENTRY(SRV_REPLY_EN_STATUS,              "STATUS"),
    [SRV_REPLY_ALIVE]               = SRV_REPLY_ENTRY(SRV_REPLY_EN_ALIVE,               "ALIVE"),
    [SRV_REPLY_UNKNOWN]             = SRV_REPLY_ENTRY(SRV_REPLY_EN_UNKNOWN,             "UNKNOWN"),
};

_Static_assert(sizeof(srv_reply_table) / sizeof(srv_reply_table[0]) == SRV_REPLY_MAX,
               "srv_reply_table must have one row per srv_reply_id_t value");

/******************************************************************************
 *                         Private Prototypes                                 *
 ******************************************************************************/

/******************************************************************************
 *                           Public Functions                                 *
 ******************************************************************************/
bool SRV_Reply(srv_reply_id_t id, const char *fmt, ...)
{
    if (((unsigned int)id >= (unsigned int)SRV_REPLY_MAX) || (fmt == NULL))
    {
        ESP_LOG_ERROR(SRV_REPLY_ERROR_BAD_ARGS, (uint16_t)id, 0);
        return false;
    }

    if (!srv_reply_table[id].enabled)
    {
        ESP_PRINT_INFO("[SRV] reply %s disabled, not sent\r\n", srv_reply_table[id].name);
        return false;
    }

    char buf[ESP_TASK_MAX_MESSAGE_LEN];
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    if ((len < 0) || ((size_t)len >= sizeof(buf)))
    {
        /* Do not publish a truncated reply: it would corrupt the trailing session id */
        ESP_LOG_ERROR(SRV_REPLY_ERROR_TRUNCATED, (uint16_t)id, 0);
        return false;
    }

    if (!ESP_RequestPublish(topic_handlers[ESP_TOPIC_MAIN_PUBLISH].topic_pattern, buf, SRV_REPLY_QOS))
    {
        ESP_LOG_ERROR(SRV_REPLY_ERROR_QUEUE_FULL, (uint16_t)id, 0);
        return false;
    }

    return true;
}
