/*******************************************************************************
 * @file    VendReq_Manager.h
 * @author  Amr Mohamed
 * @brief   Header file for the vend request manager (server request layer)
 *
 * @details
 * The vend request manager owns the server vend request that sits ABOVE the
 * MDB cashless state machine: the busy lock, the amount and session id of the
 * active request, the enable / selection / guard timeouts, the pending session
 * cancel, and the "ready" notification sent to the server when a request has
 * finished.
 *
 * Design: DOCs/Design_Vend_Request_Control.md
 *
 * Callers:
 *   - espMqttProcessTask : VendReq_TryAccept()
 *   - MDB tasks          : VendReq_TryStartSession(), VendReq_OnVendRequest(),
 *                          VendReq_RequestCancel(), VendReq_ConsumeCancel(),
 *                          VendReq_OnSessionComplete(), VendReq_OnMdbStateChange()
 *   - PeriodicMainTask   : VendReq_PeriodicCallback()
 *
 * All functions are task-safe (short critical sections) and non-blocking.
 * None of them may be called from an ISR.
 *
 * @version 1.0
 * @date    2026-11-28
 ******************************************************************************/

#ifndef VENDREQ_MANAGER_H_
#define VENDREQ_MANAGER_H_

/******************************************************************************
 *                                Includes                                    *
 ******************************************************************************/
#include <stdint.h>
#include <stdbool.h>
#include "MDB_Handler.h"

/******************************************************************************
 *                             Module Config                                  *
 ******************************************************************************/
/* R2: the user must select an item within this time after the credit is shown
 *     (BEGIN SESSION acknowledged). On expiry the session is cancelled and
 *     ORDER_SUMMARY reports TIMEOUT. */
#ifndef VEND_SELECT_TIMEOUT_SEC
#define VEND_SELECT_TIMEOUT_SEC     60U
#endif

/* R3: an accepted request must be started (machine ENABLED and polled) within
 *     this time, otherwise it is dropped with ACTIVATION_FAILED:NOT_ENABLED. */
#ifndef VEND_ENABLE_TIMEOUT_SEC
#define VEND_ENABLE_TIMEOUT_SEC     30U
#endif

/* Safety: releases the busy lock if the VMC stops answering in the middle of a
 *     session. Must be longer than the slowest real vend. */
#ifndef VEND_GUARD_TIMEOUT_SEC
#define VEND_GUARD_TIMEOUT_SEC      300U
#endif

/* Period of VendReq_PeriodicCallback() (timeout resolution) */
#ifndef VENDREQ_TICK_PERIOD_MS
#define VENDREQ_TICK_PERIOD_MS      100U
#endif

/******************************************************************************
 *                          Type Definitions                                  *
 ******************************************************************************/
/**
 * @brief Reason for asking the VMC to end the current session
 */
typedef enum {
    VENDREQ_CANCEL_NONE = 0,        /* No cancel pending */
    VENDREQ_CANCEL_AFTER_VEND,      /* Vend finished, close the session */
    VENDREQ_CANCEL_TIMEOUT          /* No selection within VEND_SELECT_TIMEOUT_SEC */
} vendreq_cancel_t;

/******************************************************************************
 *                              Public API                                    *
 ******************************************************************************/
/**
 * @brief Try to accept a new vend request from the server
 *
 * @details If no request is active, the request is stored and the enable
 *          timeout is started. Otherwise nothing is stored and
 *          "ACTIVATION_REJECTED:BUSY:<sid>" is sent with the rejected sid.
 *
 * @param amount     Requested credit
 * @param session_id Session id of the request (NUL terminated)
 * @return true if accepted, false if rejected (busy) or bad arguments
 */
bool VendReq_TryAccept(uint16_t amount, const char *session_id);

/**
 * @brief Start a session for the accepted request (POLL while STATE_ENABLED)
 *
 * @details Succeeds only if a request is waiting and its enable timeout has
 *          not expired. On success "ACTIVATION_ACK:<sid>" is sent.
 *
 * @param amount Out: credit to load into the session
 * @return true if the caller must start the session (BEGIN SESSION)
 */
bool VendReq_TryStartSession(uint16_t *amount);

/**
 * @brief A VEND REQUEST was received while the session is idle
 * @note  Stops the selection timeout and clears a timeout cancel that the
 *        next POLL has not consumed yet (the vend must be answered).
 */
void VendReq_OnVendRequest(void);

/**
 * @brief Ask for the current session to be ended at the next POLL in SESSION_IDLE
 * @param reason Cancel reason
 */
void VendReq_RequestCancel(vendreq_cancel_t reason);

/**
 * @brief Consume a pending cancel (POLL while STATE_SESSION_IDLE)
 * @return true if the caller must move the MDB state to STATE_CANCEL_SESSION
 */
bool VendReq_ConsumeCancel(void);

/**
 * @brief The VMC sent SESSION COMPLETE (SESSION_IDLE or CANCEL_SESSION)
 * @note  Sends ORDER_SUMMARY once for the active request.
 */
void VendReq_OnSessionComplete(void);

/**
 * @brief Hook called on every MDB cashless state change
 * @param old_state Previous state
 * @param new_state New state (already applied)
 */
void VendReq_OnMdbStateChange(Peripheral_State_t old_state, Peripheral_State_t new_state);

/**
 * @brief Periodic timeout check (register with PERIODIC_TASK_Register)
 * @param delta_ms Time since the last call (unused, ticks are used instead)
 */
void VendReq_PeriodicCallback(uint32_t delta_ms);

#endif /* VENDREQ_MANAGER_H_ */
