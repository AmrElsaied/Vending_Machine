/*******************************************************************************
 * @file    VendReq_Manager.c
 * @author  Amr Mohamed
 * @brief   Source file for the vend request manager (server request layer)
 *
 * @details
 * Implements the request layer state machine of
 * DOCs/Design_Vend_Request_Control.md (§5):
 *
 *   REQ_IDLE --accept--> REQ_WAIT_ENABLE --POLL in ENABLED--> REQ_WAIT_SELECT
 *   REQ_WAIT_SELECT --VEND REQUEST--> REQ_VENDING
 *   REQ_WAIT_SELECT / REQ_VENDING --cancel consumed--> REQ_ENDING
 *   REQ_VENDING --DENY acknowledged--> REQ_ENDING
 *   any session state --SESSION COMPLETE / session left--> REQ_DONE (ORDER_SUMMARY)
 *   REQ_DONE --MDB ENABLED--> REQ_IDLE (STATUS:READY:<sid>)
 *   timeouts: enable (R3), selection (R2), guard (any session state)
 *
 * Concurrency rules (§10):
 *   - s_req is only touched inside taskENTER_CRITICAL()/taskEXIT_CRITICAL().
 *   - Critical sections only copy a few bytes; no reply is sent inside one.
 *   - Replies are sent after the critical section from local copies.
 *   - This module never changes the MDB state itself.
 *
 * @version 1.0
 * @date    2026-11-28
 ******************************************************************************/

/******************************************************************************
 *                                Includes                                    *
 ******************************************************************************/
#include "VendReq_Manager.h"
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "ESP8266_Handler.h"
#include "Server_Reply.h"

/******************************************************************************
 *                            Private Macros                                  *
 ******************************************************************************/
#define VENDREQ_SEC_TO_TICKS(sec)   pdMS_TO_TICKS((uint32_t)(sec) * 1000U)

/* pdMS_TO_TICKS multiplies by configTICK_RATE_HZ in 32 bits: keep sec * 1000 * HZ < 2^32 */
#define VENDREQ_MAX_TIMEOUT_SEC     (0xFFFFFFFFUL / (1000UL * (uint32_t)configTICK_RATE_HZ))
_Static_assert(VEND_SELECT_TIMEOUT_SEC <= VENDREQ_MAX_TIMEOUT_SEC, "VEND_SELECT_TIMEOUT_SEC too large");
_Static_assert(VEND_ENABLE_TIMEOUT_SEC <= VENDREQ_MAX_TIMEOUT_SEC, "VEND_ENABLE_TIMEOUT_SEC too large");
_Static_assert(VEND_GUARD_TIMEOUT_SEC  <= VENDREQ_MAX_TIMEOUT_SEC, "VEND_GUARD_TIMEOUT_SEC too large");

/******************************************************************************
 *                         Private Data Types                                 *
 ******************************************************************************/
typedef enum {
    REQ_IDLE = 0,           /* No request active */
    REQ_WAIT_ENABLE,        /* Accepted, waiting for a POLL while MDB is ENABLED */
    REQ_WAIT_SELECT,        /* Session started, waiting for the user to select */
    REQ_VENDING,            /* VEND REQUEST received, approve/deny/vend in progress */
    REQ_ENDING,             /* Session cancel requested, waiting for SESSION COMPLETE */
    REQ_DONE                /* ORDER_SUMMARY sent, waiting for MDB to return to ENABLED */
} vendreq_state_t;

typedef enum {
    DEADLINE_NONE = 0,
    DEADLINE_ENABLE,        /* VEND_ENABLE_TIMEOUT_SEC (REQ_WAIT_ENABLE) */
    DEADLINE_SELECT,        /* VEND_SELECT_TIMEOUT_SEC (REQ_WAIT_SELECT in SESSION_IDLE) */
    DEADLINE_GUARD          /* VEND_GUARD_TIMEOUT_SEC (any other session state) */
} vendreq_deadline_t;

typedef struct {
    vendreq_state_t    state;
    uint16_t           amount;
    char               sid[MAX_SESSION_ID_SIZE];
    vendreq_deadline_t deadline_kind;
    TickType_t         deadline_start;
    TickType_t         deadline_ticks;
    vendreq_cancel_t   cancel_pending;      /* Raised, not yet consumed by a POLL */
    bool               timed_out;           /* Session cancelled by the selection timeout */
    bool               vended;              /* A vend succeeded in this session (kept even if
                                             * the VMC sends another VEND REQUEST afterwards) */
    bool               ready_pending;       /* STATUS:READY still to be sent for ready_sid */
    char               ready_sid[MAX_SESSION_ID_SIZE];
} vendreq_ctx_t;

/* Data for one ORDER_SUMMARY, copied out of the critical section */
typedef struct {
    bool        send;
    uint8_t     item_id_h;
    uint8_t     item_id_l;
    uint8_t     price;
    const char *status;
    char        sid[MAX_SESSION_ID_SIZE];
} vendreq_summary_t;

/******************************************************************************
 *                          Private Variables                                 *
 ******************************************************************************/
static vendreq_ctx_t s_req;                 /* Zero-initialised: REQ_IDLE */

/******************************************************************************
 *                         Private Prototypes                                 *
 ******************************************************************************/
static void copy_sid(char *dst, const char *src);
static void arm_deadline_locked(vendreq_deadline_t kind);
static bool deadline_expired_locked(TickType_t now);
static bool is_session_req_state(vendreq_state_t state);
static bool is_mdb_session_state(Peripheral_State_t state);
static void close_locked(vendreq_summary_t *summary);
static void release_locked(void);
static void send_summary(const vendreq_summary_t *summary);
static void try_send_ready(void);

/******************************************************************************
 *                          Public Functions                                  *
 ******************************************************************************/
bool VendReq_TryAccept(uint16_t amount, const char *session_id)
{
    bool accepted = false;

    if ((session_id == NULL) || (session_id[0] == '\0')) {
        return false;
    }

    taskENTER_CRITICAL();
    if (s_req.state == REQ_IDLE) {
        s_req.state          = REQ_WAIT_ENABLE;
        s_req.amount         = amount;
        copy_sid(s_req.sid, session_id);
        s_req.cancel_pending = VENDREQ_CANCEL_NONE;
        s_req.timed_out      = false;
        s_req.ready_pending  = false;   /* Server moved on: drop an old pending READY */
        arm_deadline_locked(DEADLINE_ENABLE);
        accepted = true;
    }
    taskEXIT_CRITICAL();

    if (!accepted) {
        (void)SRV_Reply(SRV_REPLY_ACTIVATION_REJECTED, "ACTIVATION_REJECTED:BUSY:%s", session_id);
    }
    return accepted;
}

bool VendReq_TryStartSession(uint16_t *amount)
{
    bool start = false;
    char sid[MAX_SESSION_ID_SIZE];

    if (amount == NULL) {
        return false;
    }

    taskENTER_CRITICAL();
    if ((s_req.state == REQ_WAIT_ENABLE) && !deadline_expired_locked(xTaskGetTickCount())) {
        s_req.state          = REQ_WAIT_SELECT;
        s_req.cancel_pending = VENDREQ_CANCEL_NONE;
        s_req.timed_out      = false;
        s_req.vended         = false;
        arm_deadline_locked(DEADLINE_GUARD);    /* Becomes SELECT on entering SESSION_IDLE */
        *amount = s_req.amount;
        copy_sid(sid, s_req.sid);
        start = true;
    }
    taskEXIT_CRITICAL();

    if (start) {
        (void)SRV_Reply(SRV_REPLY_ACTIVATION_ACK, "ACTIVATION_ACK:%s", sid);
    }
    return start;
}

void VendReq_OnVendRequest(void)
{
    taskENTER_CRITICAL();
    if (s_req.state == REQ_WAIT_SELECT) {
        s_req.state = REQ_VENDING;
        /* A VEND REQUEST must be answered: a timeout cancel that the next POLL
         * has not consumed yet is dropped (§6.3). */
        if (s_req.cancel_pending == VENDREQ_CANCEL_TIMEOUT) {
            s_req.cancel_pending = VENDREQ_CANCEL_NONE;
        }
        arm_deadline_locked(DEADLINE_GUARD);
    }
    taskEXIT_CRITICAL();
}

void VendReq_RequestCancel(vendreq_cancel_t reason)
{
    taskENTER_CRITICAL();
    if ((s_req.state == REQ_WAIT_SELECT) || (s_req.state == REQ_VENDING)) {
        s_req.cancel_pending = reason;
        if (reason == VENDREQ_CANCEL_AFTER_VEND) {
            s_req.vended = true;
        }
    }
    taskEXIT_CRITICAL();
}

bool VendReq_ConsumeCancel(void)
{
    bool cancel = false;

    taskENTER_CRITICAL();
    if (((s_req.state == REQ_WAIT_SELECT) || (s_req.state == REQ_VENDING))
        && (s_req.cancel_pending != VENDREQ_CANCEL_NONE)) {
        s_req.timed_out      = (s_req.cancel_pending == VENDREQ_CANCEL_TIMEOUT);
        s_req.cancel_pending = VENDREQ_CANCEL_NONE;
        s_req.state          = REQ_ENDING;
        arm_deadline_locked(DEADLINE_GUARD);
        cancel = true;
    }
    taskEXIT_CRITICAL();

    return cancel;
}

void VendReq_OnSessionComplete(void)
{
    vendreq_summary_t summary = { .send = false };

    taskENTER_CRITICAL();
    if (is_session_req_state(s_req.state)) {
        close_locked(&summary);
    }
    taskEXIT_CRITICAL();

    send_summary(&summary);
}

void VendReq_OnMdbStateChange(Peripheral_State_t old_state, Peripheral_State_t new_state)
{
    vendreq_summary_t summary = { .send = false };

    taskENTER_CRITICAL();
    /* Credit is shown: start the selection timeout (R2) */
    if ((old_state == STATE_START_SESSION) && (new_state == STATE_SESSION_IDLE)
        && (s_req.state == REQ_WAIT_SELECT)) {
        arm_deadline_locked(DEADLINE_SELECT);
    }

    /* VEND DENIED acknowledged: the session is being closed */
    if ((old_state == STATE_DENY_VEND_REQ) && (new_state == STATE_CANCEL_SESSION)
        && (s_req.state == REQ_VENDING)) {
        s_req.state = REQ_ENDING;
        arm_deadline_locked(DEADLINE_GUARD);
    }

    /* Session left without SESSION COMPLETE (RESET, 01D5, 01D7): close it (P7) */
    if (is_mdb_session_state(old_state) && !is_mdb_session_state(new_state)
        && is_session_req_state(s_req.state)) {
        close_locked(&summary);
    }

    /* Machine back to ENABLED: release the finished request */
    if ((new_state == STATE_ENABLED) && (s_req.state == REQ_DONE)) {
        release_locked();
    }
    taskEXIT_CRITICAL();

    send_summary(&summary);

    if (new_state == STATE_ENABLED) {
        try_send_ready();
    }
}

void VendReq_PeriodicCallback(uint32_t delta_ms)
{
    vendreq_summary_t summary = { .send = false };
    bool enable_failed = false;
    char sid[MAX_SESSION_ID_SIZE];

    (void)delta_ms;

    taskENTER_CRITICAL();
    if (deadline_expired_locked(xTaskGetTickCount())) {
        switch (s_req.state) {
            case REQ_WAIT_ENABLE:
                /* R3: the machine was not enabled in time */
                copy_sid(sid, s_req.sid);
                enable_failed = true;
                release_locked();
                break;

            case REQ_WAIT_SELECT:
                if (s_req.deadline_kind == DEADLINE_SELECT) {
                    /* R2: no selection; cancel at the next POLL in SESSION_IDLE */
                    s_req.cancel_pending = VENDREQ_CANCEL_TIMEOUT;
                    arm_deadline_locked(DEADLINE_GUARD);
                } else {
                    /* Guard: session never reached / left SESSION_IDLE */
                    close_locked(&summary);
                    release_locked();
                }
                break;

            case REQ_VENDING:
            case REQ_ENDING:
                /* Guard: VMC stopped answering in the middle of the session */
                close_locked(&summary);
                release_locked();
                break;

            case REQ_DONE:
                /* Guard: ORDER_SUMMARY already sent, MDB never came back to ENABLED */
                release_locked();
                break;

            case REQ_IDLE:
            default:
                s_req.deadline_kind = DEADLINE_NONE;
                break;
        }
    }
    taskEXIT_CRITICAL();

    if (enable_failed) {
        (void)SRV_Reply(SRV_REPLY_ACTIVATION_FAILED, "ACTIVATION_FAILED:NOT_ENABLED:%s", sid);
    }
    send_summary(&summary);
    try_send_ready();
}

/******************************************************************************
 *                          Private Functions                                 *
 ******************************************************************************/
/**
 * @brief Bounded copy of a session id (always NUL terminated)
 */
static void copy_sid(char *dst, const char *src)
{
    size_t i = 0U;

    while ((i < (MAX_SESSION_ID_SIZE - 1U)) && (src[i] != '\0')) {
        dst[i] = src[i];
        i++;
    }
    dst[i] = '\0';
}

/**
 * @brief Arm the request deadline (call inside a critical section)
 */
static void arm_deadline_locked(vendreq_deadline_t kind)
{
    uint32_t seconds;

    switch (kind) {
        case DEADLINE_ENABLE: seconds = VEND_ENABLE_TIMEOUT_SEC; break;
        case DEADLINE_SELECT: seconds = VEND_SELECT_TIMEOUT_SEC; break;
        case DEADLINE_GUARD:  seconds = VEND_GUARD_TIMEOUT_SEC;  break;
        case DEADLINE_NONE:
        default:
            s_req.deadline_kind = DEADLINE_NONE;
            return;
    }

    s_req.deadline_kind  = kind;
    s_req.deadline_start = xTaskGetTickCount();
    s_req.deadline_ticks = VENDREQ_SEC_TO_TICKS(seconds);
}

/**
 * @brief Check the armed deadline (call inside a critical section)
 * @note  Unsigned subtraction handles tick counter wrap-around.
 */
static bool deadline_expired_locked(TickType_t now)
{
    return (s_req.deadline_kind != DEADLINE_NONE)
        && ((TickType_t)(now - s_req.deadline_start) >= s_req.deadline_ticks);
}

/**
 * @brief Request states that belong to a started MDB session
 */
static bool is_session_req_state(vendreq_state_t state)
{
    return (state == REQ_WAIT_SELECT) || (state == REQ_VENDING) || (state == REQ_ENDING);
}

/**
 * @brief MDB cashless states that belong to a session
 */
static bool is_mdb_session_state(Peripheral_State_t state)
{
    switch (state) {
        case STATE_START_SESSION:
        case STATE_SESSION_IDLE:
        case STATE_APPROVE_VEND_REQ:
        case STATE_DENY_VEND_REQ:
        case STATE_VEND_PROCESS:
        case STATE_CANCEL_SESSION:
            return true;
        default:
            return false;
    }
}

/**
 * @brief Close the started session: prepare ORDER_SUMMARY, go to REQ_DONE
 * @note  Call inside a critical section, only when is_session_req_state().
 */
static void close_locked(vendreq_summary_t *summary)
{
    const Vending_Item_Data_t *item = &Vending_Item_Data;
    bool timeout = s_req.timed_out || (s_req.cancel_pending == VENDREQ_CANCEL_TIMEOUT);

    summary->send      = true;
    summary->item_id_h = item->Req_Item_ID_Hbyte;
    summary->item_id_l = item->Req_Item_ID_Lbyte;
    summary->price     = item->Res_Item_Price_Lbyte;
    if (s_req.vended) {
        /* Dispensed: SUCCESS even if a later VEND REQUEST reset Vend_Item_State */
        summary->status = "SUCCESS";
    } else if (timeout) {
        summary->status = "TIMEOUT";
    } else if (item->Vend_Item_State == VEND_ITEM_SUCCESS) {
        summary->status = "SUCCESS";
    } else {
        summary->status = "FAILURE";
    }
    copy_sid(summary->sid, s_req.sid);

    s_req.state          = REQ_DONE;
    s_req.cancel_pending = VENDREQ_CANCEL_NONE;
    arm_deadline_locked(DEADLINE_GUARD);
}

/**
 * @brief Release the busy lock and mark READY pending (call inside a critical section)
 */
static void release_locked(void)
{
    copy_sid(s_req.ready_sid, s_req.sid);
    s_req.ready_pending  = true;
    s_req.state          = REQ_IDLE;
    s_req.cancel_pending = VENDREQ_CANCEL_NONE;
    s_req.timed_out      = false;
    s_req.vended         = false;
    s_req.deadline_kind  = DEADLINE_NONE;
}

/**
 * @brief Send a prepared ORDER_SUMMARY (outside any critical section)
 * @note  Format kept identical to the original (item id printed as %d%d).
 */
static void send_summary(const vendreq_summary_t *summary)
{
    if (summary->send) {
        (void)SRV_Reply(SRV_REPLY_ORDER_SUMMARY, "ORDER_SUMMARY:%d%d:%d:%s:%s",
                        summary->item_id_h,
                        summary->item_id_l,
                        summary->price,
                        summary->status,
                        summary->sid);
    }
}

/**
 * @brief Send the pending STATUS:READY:<sid> if no request is active and MDB is ENABLED
 */
static void try_send_ready(void)
{
    bool send = false;
    char sid[MAX_SESSION_ID_SIZE];

    taskENTER_CRITICAL();
    if (s_req.ready_pending && (s_req.state == REQ_IDLE)
        && (MDB_GetCashlessState() == STATE_ENABLED)) {
        copy_sid(sid, s_req.ready_sid);
        s_req.ready_pending = false;
        send = true;
    }
    taskEXIT_CRITICAL();

    if (send) {
        (void)SRV_Reply(SRV_REPLY_STATUS, "STATUS:READY:%s", sid);
    }
}
