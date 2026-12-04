/*******************************************************************************
 * @file    system_tasks.c
 * @author  Amr Mohamed
 * @brief   Source file for the system tasks module
 *
 * @details
 * Implements task management and scheduling functionality for the
 * vending machine control system, handling system-level operations.
 *
 * @version 1.0
 * @date    2025-08-08
 ******************************************************************************/

/******************************************************************************
 *                                Includes                                    *
 ******************************************************************************/
#include "system_tasks.h"
#include "MDB_Handler.h"
#include "queue.h"
#include "ESP8266_Handler.h"
#include <string.h>
#include "SYS_Logger.h"
#include "Periodic_Task_Manager.h"
#include "VendReq_Manager.h"
#if defined(TLS_MQTT_INTEGRATION)
#include "mqtt_service.h"
#endif

/******************************************************************************
 *                             Module Config                                  *
 ******************************************************************************/
#define ESP_PUBLISH_QUEUE_SIZE          (10)        /* Max pending publish requests */
#if defined(TLS_MQTT_INTEGRATION)
#define ESP_INBOUND_QUEUE_SIZE          (3)         /* Max pending inbound MQTT messages */
#endif

#if defined(TLS_MQTT_INTEGRATION)
/* How often espCommunicationTask drives the TLS session.
 *
 * This replaced a 40-second blocking queue wait, and the difference matters:
 * in AT pull mode nothing arrives until the STM32 asks for it, and TLS 1.3
 * sends records unprompted (NewSessionTicket after the handshake, KeyUpdate
 * later) alongside MQTT PINGRESP. Left unread for 40 s at a time those pile up
 * in the module's buffer and eventually stall the record stream -- a failure
 * that only shows after minutes to hours of uptime, which is the worst kind to
 * find in the field. */
#define ESP_TLS_POLL_INTERVAL_MS        (250U)
#endif

/******************************************************************************
 *                            Private Macros                                  *
 ******************************************************************************/

/******************************************************************************
 *                         Private Data Types                                 *
 ******************************************************************************/
#if defined(TLS_MQTT_INTEGRATION)
/* One inbound MQTT message, copied by value through espInboundQueue */
typedef struct {
    char topic[ESP_TASK_MAX_TOPIC_LEN];             /* MQTT topic */
    char message[MAX_MESSAGE_BUFFER_SIZE];          /* MQTT payload */
} ESP_InboundMsg_t;
#endif

/******************************************************************************
 *                          Private Variables                                 *
 ******************************************************************************/
static QueueHandle_t espPublishQueue = NULL;       /* Queue for publish requests */
#if defined(TLS_MQTT_INTEGRATION)
static QueueHandle_t espInboundQueue = NULL;       /* Queue for inbound MQTT messages */
#endif

/******************************************************************************
 *                           Public Variables                                 *
 ******************************************************************************/
TaskHandle_t mdbRxTaskHandle = NULL;                /* Handle for MDB receive task */
TaskHandle_t mdbCMDProcessTaskHandle = NULL;        /* Handle for MDB command processing task */
TaskHandle_t espCommunicationTaskHandle = NULL;           /* Handle for ESP publish task */
TaskHandle_t espMqttProcessTaskHandle = NULL;    /* Handle for ESP MQTT message processing task */
TaskHandle_t periodicMainTaskHandle = NULL;       /* Handle for periodic main task */
/******************************************************************************
 *                      Private Function Prototypes                           *
 ******************************************************************************/
static void mdbRxTask(void *argument);
static void mdbCMDProcessTask(void *argument);
static void espCommunicationTask(void *argument);
static void espMqttProcessTask(void *argument);
static void PeriodicMainTask(void *argument);

static uint8_t safe_string_copy(char* dest, const char* src, uint8_t dest_size);
static uint8_t safe_strlen(const char* str, uint8_t max_len);
/******************************************************************************
 *                      Public Function Definitions                           *
 ******************************************************************************/

/**
 * @brief Creates all system tasks for the vending machine operation
 * 
 * See system_tasks.h for detailed documentation
 */
void System_TaskCreate(void)
{
    /* Create ESP publish request queue */
    espPublishQueue = xQueueCreate(ESP_PUBLISH_QUEUE_SIZE, sizeof(ESP_PublishRequest_t));
    if (espPublishQueue == NULL) {
        /* Queue creation failed - handle error */
        ESP_LOG_CRITICAL_ERROR(SYSTASK_ERROR_QUEUE_CREATION_FAILED, NO_DATA_PRESENT, NO_CONTEXT_PRESENT);
    }

#if defined(TLS_MQTT_INTEGRATION)
    /* Create inbound MQTT message queue (espCommunicationTask -> espMqttProcessTask) */
    espInboundQueue = xQueueCreate(ESP_INBOUND_QUEUE_SIZE, sizeof(ESP_InboundMsg_t));
    if (espInboundQueue == NULL) {
        /* Queue creation failed - handle error */
        ESP_LOG_CRITICAL_ERROR(SYSTASK_ERROR_QUEUE_CREATION_FAILED, NO_DATA_PRESENT, NO_CONTEXT_PRESENT);
    }
#endif

    /* Stack size is in WORDS (not bytes) for xTaskCreate.     */

    xTaskCreate(
        mdbRxTask,                 									/* task function                   */
        "mdbRxTask",               									/* name (for trace)                */
        384,              									        /* stack size in WORDS             */
        NULL,                    									/* no pvParameters                 */
        configMAX_PRIORITIES-3,  									/* priority (just below max)       */
        &mdbRxTaskHandle);         									/* return handle                   */

    if(mdbRxTaskHandle == NULL) {
        /* Task creation failed - handle error */
        ESP_LOG_CRITICAL_ERROR(SYSTASK_ERROR_TASK_CREATION_FAILED, configMAX_PRIORITIES-3, NO_CONTEXT_PRESENT);
    }

    xTaskCreate(
        mdbCMDProcessTask,                 							/* task function                   */
        "mdbCMDProcessTask",               							/* name (for trace)                */
        384,              									    	/* stack size in WORDS             */
        NULL,                    									/* no pvParameters                 */
        configMAX_PRIORITIES-2,  									/* priority (just below max)       */
        &mdbCMDProcessTaskHandle);         							/* return handle                   */

    if(mdbCMDProcessTaskHandle == NULL) {
        /* Task creation failed - handle error */
        ESP_LOG_CRITICAL_ERROR(SYSTASK_ERROR_TASK_CREATION_FAILED, configMAX_PRIORITIES-2, NO_CONTEXT_PRESENT);
    }

    /* 2048 words (8 KB), raised from 600. This task owns the TLS session, and
     * wolfSSL's ECC path is far deeper than anything else in this firmware --
     * sp_256_ecc_mulmod_fast_8 alone takes ~4 KB in a single frame, which the
     * old 2400-byte stack could not have survived. The handshake only ran
     * before because the bring-up harness executed on the main stack, ahead of
     * the scheduler. Verify with uxTaskGetStackHighWaterMark after a
     * handshake rather than trusting this number. */
    xTaskCreate(
        espCommunicationTask,
        "espCommunicationTask",
        2048,                                                      /* stack size in WORDS -- see note above */
        NULL,
        configMAX_PRIORITIES-4,
        &espCommunicationTaskHandle);       				        /* return handle                   */
        
    if(espCommunicationTaskHandle == NULL) {
        /* Task creation failed - handle error */
        ESP_LOG_CRITICAL_ERROR(SYSTASK_ERROR_TASK_CREATION_FAILED, configMAX_PRIORITIES-4, NO_CONTEXT_PRESENT);

    }

     xTaskCreate(
        espMqttProcessTask,
        "espMqttProcessTask",
        512,                                    /* Stack size in WORDS */
        NULL,
        configMAX_PRIORITIES-5,                 /* Lower priority than ESP communication task */
        &espMqttProcessTaskHandle);
        
    if(espMqttProcessTaskHandle == NULL) {
        /* Task creation failed - handle error */
        ESP_LOG_CRITICAL_ERROR(SYSTASK_ERROR_TASK_CREATION_FAILED, configMAX_PRIORITIES-5, NO_CONTEXT_PRESENT);
    }

    xTaskCreate(
        PeriodicMainTask,
        "PeriodicMainTask",
        512,                                    /* Stack size in WORDS */
        NULL,
        configMAX_PRIORITIES-10,                 /* Lower priority than ESP MQTT task */
        &periodicMainTaskHandle);
    if(periodicMainTaskHandle == NULL) {
        /* Task creation failed - handle error */
        ESP_LOG_CRITICAL_ERROR(SYSTASK_ERROR_TASK_CREATION_FAILED, configMAX_PRIORITIES-10, NO_CONTEXT_PRESENT);
    }
}

/**
 * @brief Request ESP publish operation from other tasks (optimized with memcpy)
 */
bool ESP_RequestPublish(const char* topic, const char* message, uint8_t qos)
{
    if (topic == NULL || message == NULL || espPublishQueue == NULL) {
        return false;
    }
    
    ESP_PublishRequest_t request;
    
    /* Fast string copying with memcpy - much better than strncpy */
    safe_string_copy(request.topic, topic, ESP_TASK_MAX_TOPIC_LEN);
    safe_string_copy(request.message, message, ESP_TASK_MAX_MESSAGE_LEN);
    
    request.qos = qos;
    
    /* Send to queue (non-blocking) */
    return (xQueueSend(espPublishQueue, &request, 0) == pdPASS);
}
/**
 * @brief Get number of pending publish requests
 */
uint32_t ESP_GetPendingPublishCount(void)
{
    if (espPublishQueue == NULL) {
        return 0;
    }
    return (uint32_t)uxQueueMessagesWaiting(espPublishQueue);
}
/******************************************************************************
 *                      Private Function Definitions                          *
 ******************************************************************************/
/**
 * @brief MDB receive task that processes incoming MDB communication data
 * 
 * @details This task is responsible for handling all incoming MDB protocol 
 *          communications. It waits for notifications from the UART ISR,
 *          checks for timeout conditions, and processes received data words.
 *          The task implements timeout detection to reset the communication
 *          state if no messages are received within the MDB_BUS_TIMEOUT period.
 *
 * @param argument Task parameter (unused in this implementation)
 *
 * @note This task has a high priority (configMAX_PRIORITIES-3) and uses 384 words
 *       of stack space. It operates by waiting for notifications from the UART
 *       interrupt service routine, then reading and processing data from the 
 *       MDB ring buffer.
 *
 * @warning This task must not be blocked for extended periods as it would
 *          cause MDB communication failures. The timeout detection mechanism
 *          helps recover from communication errors by resetting the state machine
 *          when messages are interrupted.
 */
static void mdbRxTask(void *argument)
{
    uint16_t word;
    TickType_t lastCallTick = xTaskGetTickCount();
    MDB_StartUARTReceive();   /* Start MDB UART reception */
    for (;;)
    {
        /* Wait until ISR "gives" a token (see ISR code). */
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        TickType_t nowTick = xTaskGetTickCount();
        if ((nowTick - lastCallTick) > mdb_config.bus_timeout) // 10 ms interval exceeded
        {
            MDB_BusManager.RXBuffer_index = 0;
            MDB_StateManager.CMD_RX_StateHandler = CMD_RX_READY;           
            MDB_StateManager.CMD_Process_StateHandler = CMD_PROCESS_READY; 
        }
        lastCallTick = nowTick;

        while (mdbRing_pop(&rxRing, &word))
        {
            MDB_ReceiveCommand(word);
        }
    }
}

/**
 * @brief MDB command processing task that handles received commands
 * 
 * @details This task is responsible for processing MDB commands once they have
 *          been fully received by the mdbRxTask. It waits for notifications
 *          containing the command index, then calls MDB_HandleCommand to process
 *          the command and generate appropriate responses. This separation of
 *          reception and processing allows for better task prioritization and
 *          prevents blocking the reception of new commands during processing.
 *
 * @param argument Task parameter (unused in this implementation)
 *
 * @note This task has a higher priority than the mdbRxTask (configMAX_PRIORITIES-2)
 *       but uses less stack space (256 words). The higher priority ensures command
 *       processing takes precedence once a complete command has been received.
 *       The task blocks indefinitely until notified by the mdbRxTask with a
 *       command index.
 *
 * @warning Command processing must be efficient to avoid missing subsequent
 *          commands. The MDB_HandleCommand function should not block or perform
 *          excessively long operations.
 */
static void mdbCMDProcessTask(void *argument)
{
    uint32_t CMD_Index;                       /* 32‑bit matches notify type   */

    for (;;)
    {
        /* Block until rxTask notifies us with an index value */
        xTaskNotifyWait(0,                		/* don't clear bits          */
                    UINT32_MAX,                	/* clear all bits          */
                    &CMD_Index,             	/* returns the cmd index     */
                    portMAX_DELAY);

        /* Handle & respond */
        MDB_HandleCommand(MDB_BusManager.MDB_RXbuffer,
                          CMD_Index);
        /* notification value auto‑overwritten next time; nothing to clear */
    }
}
/**
 * @brief Combined ESP communication task handling both publish requests and ping
 * 
 * @details This task handles two types of operations:
 *          1. Process publish requests from other tasks via queue
 *          2. Send ping requests if no activity for 40 seconds
 *          
 *          The task waits for publish requests with a 40-second timeout.
 *          If timeout occurs (no publish activity), it sends a ping.
 *          If a publish request is received, it processes the request immediately.
 *
 * @param argument Task parameter (unused)
 *
 * @note Priority: configMAX_PRIORITIES-4 (lower than MDB tasks)
 *       Stack: 512 words to handle queue operations and ESP communication
 *       Timeout: 40 seconds - triggers ping if no publish activity
 *
 * @warning Ensure ESP_Publish and PingREQ functions are non-blocking or have
 *          appropriate timeouts to prevent blocking other operations.
 */
#if defined(TLS_MQTT_INTEGRATION)

/**
 * @brief Inbound sink for the TLS MQTT service
 *
 * @details Copies topic and payload into an ESP_InboundMsg_t and posts it to
 *          espInboundQueue (non-blocking) for espMqttProcessTask. Keeping that
 *          split means the command handlers run at their old priority in
 *          their own task, and the TLS loop stays free to keep draining the
 *          socket. The queue carries each message by value, so a second
 *          message can never overwrite one that is still being processed.
 *          If the queue is NULL or full the message is dropped and
 *          ESP_ERROR_INBOUND_QUEUE_FULL is logged.
 *
 * @note Runs in espCommunicationTask context, inside MQTT_SVC_Poll().
 *       Never blocks (timeout 0). Does not touch g_mqtt_topic/g_mqtt_message.
 */
static void tls_mqtt_message_sink(const char *topic, const char *message)
{
    if ((topic == NULL) || (message == NULL)) {
        return;
    }

    ESP_InboundMsg_t item;

    (void)safe_string_copy(item.topic,   topic,   ESP_TASK_MAX_TOPIC_LEN);
    (void)safe_string_copy(item.message, message, MAX_MESSAGE_BUFFER_SIZE);

    if ((espInboundQueue == NULL) || (xQueueSend(espInboundQueue, &item, 0) != pdPASS)) {
        ESP_LOG_ERROR(ESP_ERROR_INBOUND_QUEUE_FULL, NO_DATA_PRESENT, NO_CONTEXT_PRESENT);
    }
}

static void espCommunicationTask(void *argument)
{
    ESP_PublishRequest_t publishRequest;
    const TickType_t     xPollInterval = pdMS_TO_TICKS(ESP_TLS_POLL_INTERVAL_MS);
    bool                 reported      = false;

    (void)argument;

    MQTT_SVC_SetMessageHandler(tls_mqtt_message_sink);
    (void)MQTT_SVC_Init();

    for (;;)
    {
        /* Drive the connection. Handles the handshake, the keep-alive ping,
         * reconnection with backoff, and draining inbound records. */
        MQTT_SVC_Poll();

        if (MQTT_SVC_IsOnline())
        {
            /* Non-blocking drain. A blocking receive here would defeat the
             * whole point of the short poll interval. */
            while (xQueueReceive(espPublishQueue, &publishRequest, 0) == pdPASS)
            {
                if (!MQTT_SVC_Publish(publishRequest.topic,
                                      publishRequest.message,
                                      publishRequest.qos))
                {
                    /* The session just dropped. This message is lost -- same
                     * best-effort semantics the AT path had -- and anything
                     * still queued stays queued for the next connection. */
                    break;
                }
            }

            /* One-shot: the number that says whether the 8 KB stack was the
             * right call. Printed after the first successful session, when the
             * ECC path has actually run. */
            if (!reported)
            {
                /* Blocking transmit -- NOT SYS_LogInfo(). SYS_LogInfo hands its
                 * buffer to HAL_UART_Transmit_IT on USART6, and this build has
                 * no USART6_IRQHandler, so that transfer never completes:
                 * huart6 stays BUSY_TX forever and every later blocking log
                 * call returns HAL_BUSY without sending a byte. The firmware
                 * keeps running with a dead log. This exact line did that on
                 * 2026-10-06, the moment the first session came up, which is
                 * why the inbound [RX] trace never appeared and why this report
                 * itself was never once seen. */
                extern UART_HandleTypeDef huart6;
                char line[64];
                int  n = snprintf(line, sizeof(line),
                                  "[INFO] TLS task stack: %lu of 2048 words unused\r\n",
                                  (unsigned long)uxTaskGetStackHighWaterMark(NULL));

                if (n > 0) {
                    if (n >= (int)sizeof(line)) {
                        n = (int)sizeof(line) - 1;
                    }
                    (void)HAL_UART_Transmit(&huart6, (uint8_t *)line,
                                            (uint16_t)n, 1000U);
                }
                reported = true;
            }
        }

        vTaskDelay(xPollInterval);
    }
}

#else   /* legacy AT-command MQTT path */

static void espCommunicationTask(void *argument)
{
    ESP_PublishRequest_t publishRequest;
    const TickType_t xTimeout = pdMS_TO_TICKS(ESP_PING_TIMEOUT_MS); /* 40 seconds */

    for (;;)
    {
        /* Wait for publish request or timeout after 40 seconds */
        if (xQueueReceive(espPublishQueue, &publishRequest, xTimeout) == pdPASS)
        {

            /* Call ESP publish function */
            ESP_Publish(publishRequest.topic, publishRequest.message, publishRequest.qos);

        }
        else
        {
            /* Timeout occurred - no publish requests for 40 seconds */
            PingREQ();

        }

        /* Optional: Yield to other tasks */
        taskYIELD();
    }
}

#endif  /* TLS_MQTT_INTEGRATION */

/**
 * @brief ESP MQTT message processing task
 * 
 * @details TLS build: blocks on espInboundQueue; each received item (topic +
 *          payload, posted by tls_mqtt_message_sink) is passed to
 *          ESP_ProcessMQTTMessage. The global buffers are not used.
 *          Legacy AT build: waits for a notification from ESP_UART_RxCallback,
 *          processes g_mqtt_topic/g_mqtt_message and then resets them.
 *
 * @param argument Task parameter (unused)
 *
 * @note Priority: configMAX_PRIORITIES-5 (lower than communication tasks)
 *       Stack: 512 words for message processing operations
 *       This task blocks indefinitely until a message is queued (TLS) or
 *       notified by the UART callback (legacy)
 *
 * @warning The task processes messages in the order they are received.
 *          Processing should be efficient to avoid message loss.
 */
static void espMqttProcessTask(void *argument)
{
#if defined(TLS_MQTT_INTEGRATION)
    static ESP_InboundMsg_t item;   /* static: single consumer, keeps task stack small */

    for (;;)
    {
        if (xQueueReceive(espInboundQueue, &item, portMAX_DELAY) == pdPASS)
        {
            ESP_ProcessMQTTMessage(item.topic, item.message);
        }
    }
#else
    for (;;)
    {
        /* Wait for notification from ESP_UART_RxCallback */
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        
        /* Process the MQTT message using global buffers */
        ESP_ProcessMQTTMessage(g_mqtt_topic, g_mqtt_message);
        
        /* Clear message buffers after processing */
        ResetMessageBuffer();
    }
#endif
}

/**
 * @brief Calculate string length with maximum limit (optimized)
 */
static uint8_t safe_strlen(const char* str, uint8_t max_len)
{
    uint8_t len = 0;
    while (len < max_len && str[len] != '\0') {
        len++;
    }
    return len;
}
/**
 * @brief Fast and safe string copy using memcpy with length calculation
 * @param dest Destination buffer
 * @param src Source string
 * @param dest_size Maximum destination buffer size (including null terminator)
 * @return Actual length copied (excluding null terminator)
 */
static uint8_t safe_string_copy(char* dest, const char* src, uint8_t dest_size)
{
    if (dest_size == 0) return 0;
    
    // Calculate actual source length (bounded by destination size)
    uint8_t src_len = safe_strlen(src, dest_size - 1);
    
    // Copy exact number of bytes using memcpy (fast!)
    if (src_len > 0) {
        memcpy(dest, src, src_len);
    }
    
    // Ensure null termination
    dest[src_len] = '\0';
    
    return src_len;
}

/**
 * @brief Main periodic task (10ms period)
 * Handles all periodic operations: button, monitoring, LED control, etc.
 */
static void PeriodicMainTask(void *argument)
{
    
    /* Initialize managers */
    PERIODIC_TASK_Init();
    // SYSTEM_MONITOR_Init();
    
    /* Register periodic modules */
    periodic_task_config_t button_config = {
        .module_id = PERIODIC_MODULE_BUTTON,
        .callback = BUTTON_PeriodicCallback,
        .period_ms = 100,    /* Every 100ms for fast debouncing */
        .enabled = true
    };
    PERIODIC_TASK_Register(&button_config);
    
    // periodic_task_config_t monitor_config = {
    //     .module_id = PERIODIC_MODULE_SYSTEM_MONITOR,
    //     .callback = PERIODIC_TASK_CommunicationMonotoringCallback,
    //     .period_ms = 50,    /* Every 50ms for monitoring */
    //     .enabled = true
    // };
    // PERIODIC_TASK_Register(&monitor_config);

    /* Register LED callback (50ms) */
    periodic_task_config_t comm_config = {
        .module_id = PERIODIC_MODULE_COMMUNICATION,
        .callback = PERIODIC_TASK_CommunicationMonotoringCallback,
        .period_ms = 1000,    /* Every 1000ms for LED update */
        .enabled = true
    };
    PERIODIC_TASK_Register(&comm_config);

    /* Register vend request timeout check (enable / selection / guard) */
    periodic_task_config_t vendreq_config = {
        .module_id = PERIODIC_MODULE_VEND_REQ,
        .callback = VendReq_PeriodicCallback,
        .period_ms = VENDREQ_TICK_PERIOD_MS,
        .enabled = true
    };
    PERIODIC_TASK_Register(&vendreq_config);

    /* Main task loop */
    for (;;) {
        /* Execute all registered periodic tasks */
        PERIODIC_TASK_Execute();
        
        /* Sleep for base period */
        vTaskDelay(pdMS_TO_TICKS(PERIODIC_TASK_BASE_PERIOD_MS));
    }
}

