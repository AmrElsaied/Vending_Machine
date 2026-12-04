# Design: Vend Request Control (busy lock, timeouts, ready status)

| | |
|---|---|
| Status | **Implemented** (phases 1–4), builds clean. **Not yet tested on hardware** (§14). |
| Branch | `TLS_Integration` |
| Date | 2026-11-28 |
| Scope | `STM32F411/Core`, TLS MQTT build (`TLS_MQTT_INTEGRATION`) |

---

## 1. Goal

The device receives vend requests (`ACTIVATION:<amount>:<session_id>`) from the server over MQTT. It acts as the MDB cashless device toward the VMC. This change adds four behaviours:

| # | Requirement |
|---|---|
| R1 | While a request is being handled, every other vend request is ignored until the current one has finished. |
| R2 | If the session started but the user does not select an item, the session is cancelled after `VEND_SELECT_TIMEOUT_SEC`. |
| R3 | If a request was received but the machine cannot be enabled, the request is dropped after `VEND_ENABLE_TIMEOUT_SEC`. |
| R4 | When a request has finished and the device is ready for a new one, it tells the server. The message carries that request's session id. |

It also adds one general mechanism that the reviewer asked for:

| # | Requirement |
|---|---|
| R5 | Every reply to the server can be enabled or disabled from one place with a `#define`. This covers existing replies and future ones. |

## 2. Decisions taken in discussion

| # | Question | Decision |
|---|---|---|
| D1 | How is a busy request handled? | It is ignored, and the reply `ACTIVATION_REJECTED:BUSY:<sid>` is sent. Every reply goes to the one publish topic and can be switched on or off (R5). |
| D2 | What are the new message names? | `ACTIVATION_REJECTED`, `ACTIVATION_FAILED` and `STATUS:READY:<sid>` are accepted. There is no `STATUS:NOT_READY` (D12). |
| D3 | How is the selection timeout reported? | It is reported in `ORDER_SUMMARY` with the new status value `TIMEOUT`. |
| D4 | What happens to a request that arrives while the machine is not enabled? | It is accepted and **waits** up to `VEND_ENABLE_TIMEOUT_SEC`. It is not rejected immediately. |
| D5 | What are the default timeout values? | `VEND_SELECT_TIMEOUT_SEC = 60` and `VEND_ENABLE_TIMEOUT_SEC = 30`. |
| D6 | What is in scope? | **Confirmed.** The session-end fixes P5 and P7 are **in**, because without them the busy lock can stay locked for ever. The inbound message queue P8 is **in**, because it protects R1. The `ORDER_SUMMARY` item-id format (`%d%d`) is **out**, because changing it changes a server-visible field; it gets a separate change. |
| D7 | What do `0x01D5` and `0x01D7` do? | Both continue to mean "enable", as today. |
| D8 | What is the guard timeout? | `VEND_GUARD_TIMEOUT_SEC = 300` (5 minutes). |
| D9 | Are new VEND_PROCESS sub-commands handled (VEND FAILURE, VEND CANCEL)? | **No.** No new sub-commands are added. If the VMC leaves the device in VEND_PROCESS, the guard timeout (D8) releases the request. |
| D10 | What is the reply format rule? | `<sid>` is always the **last** field of a reply. Nothing follows it. |
| D11 | Is a request that fails to parse rejected? | **Yes.** The reply is `ACTIVATION_REJECTED:INVALID:<sid>`, sent only if a session id can be recovered from the message (§9.1). |
| D12 | Can the device send a reply with no session id? | **No.** The server communicates per session id, so every request-related reply carries the sid of the request it is about. This means: no status at boot, no `NOT_READY`, and no status publish on MQTT reconnect. `STATUS:READY:<sid>` is sent **once per request**, when that request has finished. This covers every ending, including every timeout, because the device always holds the sid of the request it is finishing. |

## 3. How the system behaves today (baseline)

### 3.1 Tasks

| Task | Prio | Role |
|---|---|---|
| USART1 ISR | n/a | Pushes each 9-bit MDB word into `rxRing` ([MDB_Handler.c:294](../Core/Src/MDB_Handler.c#L294)). |
| `mdbCMDProcessTask` | MAX-2 (54) | Runs the command handlers, builds the reply and sends it with `HAL_UART_Transmit_IT`. |
| `mdbRxTask` | MAX-3 (53) | Assembles commands from the words. Processes the VMC ACK and applies any state change that was waiting for that ACK ([MDB_Handler.c:335](../Core/Src/MDB_Handler.c#L335)). |
| `espCommunicationTask` | MAX-4 (52) | Runs MQTT and drains `espPublishQueue`, which has 10 entries. |
| `espMqttProcessTask` | MAX-5 (51) | Parses server messages and calls `handle_vend_request_topic`. |
| `PeriodicMainTask` | MAX-10 (46) | Runs the 100 ms periodic callbacks (button and LED). |

### 3.2 Sequence today

```
Setup:  INACTIVE -RESET-> RESET -POLL/"JUST RESET"-> INIT -SETUP/0074 (+ACK)-> DISABLED -01D5-> ENABLED

Server: ACTIVATION:<amt>:<sid>  -> g_session_id, balance_setValue = amt, vend flag = ENABLE   (no checks)

1. POLL while ENABLED and flag == ENABLE
       -> publish ACTIVATION_ACK:<sid>, state = START_SESSION, balance = amt, flag = IDLE
       -> the same POLL replies BEGIN SESSION (0x03 + funds) -> after the ACK: SESSION_IDLE
2. VEND REQUEST (0076/01FF) in SESSION_IDLE -> APPROVE_VEND_REQ (price <= balance) or DENY_VEND_REQ
3a. POLL in APPROVE -> VEND APPROVED (0x05) -> after the ACK: VEND_PROCESS
    VEND SUCCESS (0076/017F) -> SESSION_IDLE, result = SUCCESS, balance = 0, flag = DISABLE (internal)
3b. POLL in DENY -> VEND DENIED (0x06) -> after the ACK: CANCEL_SESSION
4. POLL in SESSION_IDLE with flag DISABLE -> CANCEL_SESSION
   Every POLL in CANCEL_SESSION -> SESSION CANCEL REQUEST (0x04)
5. SESSION COMPLETE (0076/00BF) in CANCEL_SESSION -> END SESSION (0x07),
   publish ORDER_SUMMARY:<item>:<price>:<SUCCESS|FAILURE>:<sid> -> after the ACK: ENABLED
   (nothing tells the server the device is ready again)
```

### 3.3 Problems this design must solve

| # | Problem | Where |
|---|---|---|
| P1 | A second `ACTIVATION` overwrites `g_session_id`, the amount and the flag, even in the middle of a session. The running session's `ORDER_SUMMARY` then carries the **new** session id. | [ESP8266_Handler.c:1196-1207](../Core/Src/ESP8266_Handler.c#L1196-L1207) |
| P2 | Nothing in the firmware ends a session when the user does not select an item. | n/a |
| P3 | A request made while the device is not ENABLED waits **for ever**. When the machine is enabled later, a session starts with the old credit. | [MDB_Handler.c:663](../Core/Src/MDB_Handler.c#L663) |
| P4 | No ready status is ever sent. The `SYSTEM:ENABLED` publish is commented out, and nothing is sent after an MQTT reconnect. | [MDB_Handler.c:1227](../Core/Src/MDB_Handler.c#L1227) |
| P5 | When the VMC ends the session in SESSION_IDLE (customer cancel or VMC timeout), the device returns to ENABLED and publishes **nothing**. If this happens right after a vend success, the SUCCESS result is lost **and** the `DISABLE` flag stays set, which cancels the next session as soon as it starts. | [MDB_Handler.c:1104-1108](../Core/Src/MDB_Handler.c#L1104-L1108) |
| P6 | VEND FAILURE and VEND CANCEL are not handled in VEND_PROCESS. The device stays in that state, with no timeout. **Not changed (D9).** Only the request layer is recovered, by the guard timeout. | [MDB_Handler.c:1134](../Core/Src/MDB_Handler.c#L1134) |
| P7 | `RESET`, `01D5` and `01D7` change the state from **any** state, so a running session is dropped silently. | [MDB_Handler.c:603](../Core/Src/MDB_Handler.c#L603), [:826](../Core/Src/MDB_Handler.c#L826), [:842](../Core/Src/MDB_Handler.c#L842) |
| P8 | Inbound messages go through the global buffers `g_mqtt_topic` and `g_mqtt_message` with no queue. The writer task (prio 52) can overwrite them while the parser task (prio 51) is still reading. Notifications also collapse into one, so a message can be lost. | [system_tasks.c:323-335](../Core/Src/system_tasks.c#L323-L335), [:454-467](../Core/Src/system_tasks.c#L454-L467) |
| P9 | `Vend_Item_State` is never reset when a session starts. A session that ends without a vend can report the **previous** session's result. | [MDB_Handler.c:1092](../Core/Src/MDB_Handler.c#L1092) |

> **Key risk:** R1 adds a busy lock. **Every** way a session can end must release it, or the device stays BUSY for ever. For this reason P5, P7 and a guard timeout are part of this change. The guard timeout also covers P6.

---

## 4. Design overview

Two new small modules are added. They follow the project's existing module style: a `Module Config` section in the header, a public API and private functions.

| Module | Responsibility |
|---|---|
| `VendReq_Manager.c/.h` | Owns the **request layer**. It holds the server request state, the amount and session id, the deadlines, the cancel request and the pending READY. |
| `Server_Reply.c/.h` | The **only** way to send a reply to the server. Each reply type has its own `#define` enable switch (R5). |

The MDB state machine (`Cashless_StateHandler`) stays as it is. The request layer sits **above** it and talks to it through a few hook calls (§7).

```
 ESP task ──TryAccept()──►┌──────────────────────┐◄──hooks── MDB tasks (POLL, 0076, state change)
                          │   VendReq_Manager    │
 Periodic task ─Tick()───►│ (request state, sid, │──► Server_Reply ──► espPublishQueue ──► MQTT
                          │  deadlines, READY)   │
                          └──────────────────────┘
```

---

## 5. Request layer state machine

### 5.1 States

| State | Meaning | Deadline armed |
|---|---|---|
| `REQ_IDLE` | No request is active. | none |
| `REQ_WAIT_ENABLE` | A request was accepted. The device is waiting for a POLL while the MDB state is `STATE_ENABLED`. | `VEND_ENABLE_TIMEOUT_SEC` (R3) |
| `REQ_WAIT_SELECT` | The session has started (BEGIN SESSION) and is waiting for the user to select. | `VEND_GUARD_TIMEOUT_SEC` until SESSION_IDLE is entered, then `VEND_SELECT_TIMEOUT_SEC` (R2) |
| `REQ_VENDING` | A VEND REQUEST was received. Approve or deny and the vend are in progress. | `VEND_GUARD_TIMEOUT_SEC` |
| `REQ_ENDING` | The device asked to end the session (after a vend, a deny or a timeout) and is waiting for SESSION COMPLETE. | `VEND_GUARD_TIMEOUT_SEC` |
| `REQ_DONE` | `ORDER_SUMMARY` has been sent. The device is waiting for the MDB state to return to `STATE_ENABLED`. | `VEND_GUARD_TIMEOUT_SEC` |

"Busy" means any state other than `REQ_IDLE`.

### 5.2 Transitions

| From | Event (caller) | Action | To |
|---|---|---|---|
| `REQ_IDLE` | `VendReq_TryAccept(amt, sid)` (ESP task) | Store amt and sid, arm `T_ENABLE`. | `REQ_WAIT_ENABLE` |
| any ≠ IDLE | `VendReq_TryAccept()` | Store nothing. Reply `ACTIVATION_REJECTED:BUSY:<new sid>`. | unchanged |
| `REQ_WAIT_ENABLE` | `VendReq_TryStartSession()` (POLL handler, MDB = ENABLED) | Return amt. Reply `ACTIVATION_ACK:<sid>`. Reset `Vending_Item_Data` (fixes P9). Clear the cancel request. Arm the guard. | `REQ_WAIT_SELECT` |
| `REQ_WAIT_ENABLE` | `T_ENABLE` expired (periodic task) | Reply `ACTIVATION_FAILED:NOT_ENABLED:<sid>`. Mark READY pending for `<sid>` (§8). Clear the request. | `REQ_IDLE` |
| `REQ_WAIT_SELECT` | MDB enters `SESSION_IDLE` from `START_SESSION` (state hook) | Arm `T_SELECT`. | unchanged |
| `REQ_WAIT_SELECT` | `T_SELECT` expired (periodic task) | Set `cancel_pending = CANCEL_TIMEOUT`. The MDB side acts on it at the next POLL. | unchanged |
| `REQ_WAIT_SELECT` | `VendReq_OnVendRequest()` (0076/01FF in SESSION_IDLE) | Disarm `T_SELECT`, **clear a pending timeout cancel** (see §6.3), arm the guard. | `REQ_VENDING` |
| `REQ_WAIT_SELECT` / `REQ_VENDING` | `VendReq_ConsumeCancel()` returns true (POLL in SESSION_IDLE) | MDB → `CANCEL_SESSION`. Arm the guard. | `REQ_ENDING` |
| `REQ_VENDING` | VEND SUCCESS (0076/017F) | `VendReq_RequestCancel(CANCEL_AFTER_VEND)`. This **replaces** the `vend_request_current_state = DISABLE` flag. | unchanged (it becomes `REQ_ENDING` at the next POLL) |
| `REQ_VENDING` | DENY ACKed (MDB → `CANCEL_SESSION`) | Arm the guard. | `REQ_ENDING` |
| `REQ_WAIT_SELECT` / `REQ_VENDING` / `REQ_ENDING` | `VendReq_OnSessionComplete()` (0076/00BF in `SESSION_IDLE` **or** `CANCEL_SESSION`) | `VendReq_Close(reason)`: reply `ORDER_SUMMARY`. | `REQ_DONE` |
| `REQ_WAIT_SELECT` / `REQ_VENDING` / `REQ_ENDING` | MDB leaves the session states other than by SESSION COMPLETE, through RESET, `01D5` or `01D7` (state hook, fixes P7) | `VendReq_Close(reason)`. | `REQ_DONE` |
| `REQ_DONE` | MDB enters `STATE_ENABLED` (state hook) | Release the lock. Mark READY pending for `<sid>`. It is sent immediately, because MDB is ENABLED (§8). | `REQ_IDLE` |
| `REQ_WAIT_SELECT` / `REQ_VENDING` / `REQ_ENDING` / `REQ_DONE` | Guard expired (periodic task) | If `ORDER_SUMMARY` was not sent yet, `VendReq_Close(reason)`. Release the lock. Mark READY pending for `<sid>` (§8). **The MDB state is not touched** (§6.4). | `REQ_IDLE` |

Here are the session states, the close reason, and how idempotency works:

- **Session states.** In this design, the MDB states `START_SESSION`, `SESSION_IDLE`, `APPROVE_VEND_REQ`, `DENY_VEND_REQ`, `VEND_PROCESS` and `CANCEL_SESSION` are the "session states".
- **Close reason.**
  - If a vend succeeded in this session (VEND SUCCESS seen), the reason is `SUCCESS`. This holds even if the VMC sends another VEND REQUEST afterwards, which resets `Vend_Item_State` and is denied with balance 0.
  - Otherwise, if the session was cancelled by `CANCEL_TIMEOUT`, the reason is `TIMEOUT`.
  - Otherwise it is `SUCCESS` when `Vending_Item_Data.Vend_Item_State == VEND_ITEM_SUCCESS`, and `FAILURE` in all other cases.
- **Idempotency.** `VendReq_Close()` does something only in `REQ_WAIT_SELECT`, `REQ_VENDING` or `REQ_ENDING`.
  - A late or repeated MDB event therefore cannot send a second `ORDER_SUMMARY`.
  - It also cannot close a **newer** request that is still in `REQ_WAIT_ENABLE`.

---

## 6. Timeouts (R2, R3, guard)

### 6.1 Configuration (`VendReq_Manager.h`, Module Config)

```c
#define VEND_SELECT_TIMEOUT_SEC     60U    /* R2: user must select within this time    */
#define VEND_ENABLE_TIMEOUT_SEC     30U    /* R3: machine must become ENABLED in time  */
#define VEND_GUARD_TIMEOUT_SEC      300U   /* safety: VMC stops answering mid-session (5 min) */
#define VENDREQ_TICK_PERIOD_MS      100U   /* periodic check period                    */
```

The design needs `VEND_GUARD_TIMEOUT_SEC` even though nobody asked for it, because it guarantees the busy lock is always released. It has to be longer than the slowest real vend on the machine. It is set to 300 s (5 minutes) per review (D8).

### 6.2 Where the timeouts are checked

- **`VendReq_PeriodicCallback(delta_ms)`.** This new callback is registered in `PeriodicMainTask` ([system_tasks.c:509](../Core/Src/system_tasks.c#L509)), in the same way as the button callback. It runs with `.period_ms = VENDREQ_TICK_PERIOD_MS` and uses a new `PERIODIC_MODULE_VEND_REQ` value.
  - It compares `xTaskGetTickCount()` against the deadline, which is stored in ticks. The comparison uses unsigned subtraction, so tick wrap-around is handled.
  - Resolution is ±100 ms. That is enough for timeouts measured in seconds.
- **Not in the POLL handler.** In the R3 case the VMC may not be polling at all, so a check there would never run.
- **No MDB state changes from the periodic task.** For R2, it only sets `cancel_pending`. The MDB task acts on that flag at the next POLL, so the MDB state keeps one writer and the MDB reply timing does not change.

### 6.3 Race: selection timeout against VEND REQUEST

The timeout can expire just as the user presses a button, before the next POLL arrives.

- **VEND REQUEST arrives first.** The timeout cancel is cleared and the vend goes ahead. Under MDB rules the device has to answer a VEND REQUEST with approve or deny, and it may only ask to cancel while the session is idle.
- **POLL arrives first.** The device goes to `CANCEL_SESSION`, and a later VEND REQUEST is rejected as it is today.

### 6.4 Guard expiry

The lock is released and `ORDER_SUMMARY` is sent if it has not been sent yet. The MDB state machine is **not** forced anywhere.

- If the VMC has stopped responding, it sends RESET when it recovers. The normal setup sequence then runs and leads to `STATE_ENABLED`, and the pending `STATUS:READY:<sid>` is sent at that point.
- Because a pending READY is sent only in `STATE_ENABLED` (§8), the server is not told "ready" while the MDB side is still stuck.

---

## 7. Changes in the MDB state machine (hook points)

All MDB changes are small calls into `VendReq_Manager`. The MDB reply contents and the order of the bus messages do not change.

| Location | Change |
|---|---|
| POLL handler, [MDB_Handler.c:663-682](../Core/Src/MDB_Handler.c#L663-L682) | Replace the `GetVendReq_State()` checks. In `STATE_ENABLED`, `if (VendReq_TryStartSession(&amt))` → `START_SESSION` with `Set_CurBalance(amt)`. The `ACTIVATION_ACK` reply moves into VendReq. In `STATE_SESSION_IDLE`, `if (VendReq_ConsumeCancel())` → `STATE_CANCEL_SESSION`. |
| 0076/01FF in SESSION_IDLE, [:1086](../Core/Src/MDB_Handler.c#L1086) | Call `VendReq_OnVendRequest()`. |
| 0076/017F in VEND_PROCESS, [:1130](../Core/Src/MDB_Handler.c#L1130) | Replace `Internal_VendReq_Change(DISABLE)` with `VendReq_RequestCancel(CANCEL_AFTER_VEND)`. |
| 0076/00BF in SESSION_IDLE, [:1104](../Core/Src/MDB_Handler.c#L1104) (fixes P5) | Call `VendReq_OnSessionComplete()`. The MDB reply is unchanged. |
| 0076/00BF in CANCEL_SESSION, [:1146-1161](../Core/Src/MDB_Handler.c#L1146-L1161) | Replace the inline `snprintf` + `ESP_RequestPublish` with `VendReq_OnSessionComplete()`. That function builds `ORDER_SUMMARY` with the **request's** session id, not `g_session_id`. |
| `MDB_StateChangeHandler`, [:1223](../Core/Src/MDB_Handler.c#L1223) | Call `VendReq_OnMdbStateChange(old, new)`. This one hook drives the following: arming `T_SELECT` on `START_SESSION → SESSION_IDLE`; moving to `REQ_ENDING` on `DENY → CANCEL_SESSION`; closing on session-state → non-session-state (fixes P7); `REQ_DONE → REQ_IDLE` on entering `ENABLED`; and sending a pending READY on entering `ENABLED` (§8). |
| `MDB_Handler.h` | Declare `Peripheral_State_t MDB_GetCashlessState(void);`. The function exists today but is not declared. Remove `vend_req_state_t`, `GetVendReq_State`, `SetVendReq_State`, `Internal_VendReq_Change*` and `balance_setValue`, because the request layer replaces them. |

`MDB_StateChangeHandler` is called from both MDB tasks, because the ACK path runs in `mdbRxTask`. The VendReq hooks are therefore written to be safe from any task (§10).

### 7.1 Impact on the existing MDB state transitions

This design adds **no** new MDB states, **no** new transitions and **no** new or changed bus replies. These are left exactly as they are:

- every reply word and every ACK handling
- all setup transitions (RESET, INIT, DISABLED, ENABLED)
- the VEND REQUEST approve/deny decision
- the deny path
- the handling of SESSION COMPLETE in SESSION_IDLE and in CANCEL_SESSION
- the forced RESET / `01D5` / `01D7` behaviour
- the unhandled sub-commands in VEND_PROCESS (D9)

**Two existing transitions keep their from-state, their to-state and their reply, but get a different trigger:**

| # | Transition (today's row) | Trigger today | Trigger after this change | Effect |
|---|---|---|---|---|
| C1 | `ENABLED` → `START_SESSION` on POLL ([MDB_Handler.c:663-672](../Core/Src/MDB_Handler.c#L663-L672)) | `vend_request_current_state == ENABLE`. This flag never expires. | `VendReq_TryStartSession()` returns true. That needs a request in `REQ_WAIT_ENABLE` whose `T_ENABLE` has not expired. | An expired (R3) request no longer starts a session later. The balance comes from the request context instead of `balance_setValue`. |
| C2 | `SESSION_IDLE` → `CANCEL_SESSION` on POLL ([MDB_Handler.c:673-678](../Core/Src/MDB_Handler.c#L673-L678)) | `vend_request_current_state == DISABLE`. It is set only after VEND SUCCESS, and it is **never cleared** if the session ends another way. | `VendReq_ConsumeCancel()` returns true. It is set after VEND SUCCESS (as today) **or** by the selection timeout (R2, new). It is cleared at the start of every session. | Adds the R2 timeout trigger. Removes the bug where an old `DISABLE` cancelled the next session as soon as it started (P5). |

**Not MDB transitions, but changes in what the code does alongside them:**

- `Vending_Item_Data` is reset when a session starts (P9).
- `ORDER_SUMMARY` is published from `VendReq_OnSessionComplete()` or the state hook, not inline. In SESSION_IDLE it is now also published on SESSION COMPLETE, and on RESET / `01D5` / `01D7` during a session (P5, P7).
- When the guard timeout expires, only the request layer is reset. The MDB state is not touched.

---

## 8. Ready status (R4)

**Rule:** every accepted request ends with exactly **one** `STATUS:READY:<sid>`, where `<sid>` is that request's session id (D12). It is sent when **both** of these are true:

1. the request has been released (the request layer is back in `REQ_IDLE`), and
2. the MDB state is `STATE_ENABLED`, so a new request could really start a session.

**Mechanism.** When a request is released, VendReq stores its sid as the *pending READY* (`ready_sid`, plus a `ready_pending` flag).

- If MDB is already `STATE_ENABLED`, the reply is sent at once.
- Otherwise it is sent by the state hook when MDB next enters `STATE_ENABLED`.

| Request ended by | When `STATUS:READY:<sid>` is sent |
|---|---|
| Normal end, deny, selection timeout (R2), VMC cancel (P5) | When the END SESSION ACK returns MDB to `ENABLED`, right after `ORDER_SUMMARY`. |
| RESET / `01D5` / `01D7` during the session (P7) | When the setup sequence (or the forced enable) brings MDB to `ENABLED`. |
| Enable timeout (R3) | After `ACTIVATION_FAILED:NOT_ENABLED:<sid>`, as soon as the machine actually reaches `ENABLED`. This tells the server that a retry can now succeed. |
| Guard timeout | When MDB reaches `ENABLED`. If it is already there, immediately. |

Here is how the pending READY is cleared, and what is never sent:

- **A new request clears it.** If a new request is accepted while a READY is still pending (the server did not wait for it), the pending READY is dropped. The server is talking about the new sid now, and that request ends with its own READY.
- **Only one pending READY.** Only the last released sid is kept.
- **Never sent:**
  - no status at boot
  - no status at MQTT reconnect
  - no `NOT_READY`

  None of these would have a session id to carry (D12). At boot the server simply sends a request. If the machine is not able to take it, the server gets `ACTIVATION_FAILED:NOT_ENABLED:<sid>`, then `STATUS:READY:<sid>` once it is.
- **Connection drops.** Replies queued while MQTT is offline stay in `espPublishQueue` (10 entries) and are delivered after reconnect, so a READY produced during an outage is not lost unless the queue overflows.

---

## 9. Server replies (R5)

### 9.1 Reply set (one topic: `ESP_MQTT_TOPIC_MAIN_PUBLISH`, QoS 1)

| Reply ID | Payload | Sent when | New? |
|---|---|---|---|
| `SRV_REPLY_ACTIVATION_ACK` | `ACTIVATION_ACK:<sid>` | The session starts (BEGIN SESSION). | existing |
| `SRV_REPLY_ACTIVATION_REJECTED` | `ACTIVATION_REJECTED:BUSY:<sid>` | A valid request arrives while busy. `<sid>` is the **rejected** request's id. | new |
| `SRV_REPLY_ACTIVATION_REJECTED` | `ACTIVATION_REJECTED:INVALID:<sid>` | An `ACTIVATION:` message fails to parse (bad or missing amount, bad format). `<sid>` is the text after the **last** `:`, used only if it is non-empty and shorter than `MAX_SESSION_ID_SIZE`. If no sid can be recovered, **nothing is sent**, only a log line (D12). A message that fails to parse never affects the active request, even while busy. | new (D11) |
| `SRV_REPLY_ACTIVATION_FAILED` | `ACTIVATION_FAILED:NOT_ENABLED:<sid>` | `T_ENABLE` expired. | new |
| `SRV_REPLY_ORDER_SUMMARY` | `ORDER_SUMMARY:<item>:<price>:<SUCCESS\|FAILURE\|TIMEOUT>:<sid>` | The session closed. | existing, adds `TIMEOUT` |
| `SRV_REPLY_STATUS` | `STATUS:READY:<sid>` | The request `<sid>` has finished and the machine is ENABLED. See §8. | new |
| `SRV_REPLY_ALIVE` | `ALIVE` | A `ping` is received. | existing |
| `SRV_REPLY_UNKNOWN` | `unknownTopic` | An unknown topic or keyword is received. | existing |

**Format rule (D10):** fields are separated by `:`. When a reply carries a session id, `<sid>` is **always the last field**, and nothing comes after it. Any reason or status field goes before `<sid>`. Future replies must follow the same rule.

On `TIMEOUT`, no item was selected, so the item and price fields are `0` and the payload is `ORDER_SUMMARY:00:0:TIMEOUT:<sid>`. The `<item>` format is the existing `%d%d` and is not changed here (D6).

### 9.2 Enable switches (`Server_Reply.h`, Module Config)

```c
#define SRV_REPLY_ENABLE_ALL                 1   /* master switch: 0 = send nothing */
#define SRV_REPLY_EN_ACTIVATION_ACK          1
#define SRV_REPLY_EN_ACTIVATION_REJECTED     1
#define SRV_REPLY_EN_ACTIVATION_FAILED       1
#define SRV_REPLY_EN_ORDER_SUMMARY           1
#define SRV_REPLY_EN_STATUS                  1
#define SRV_REPLY_EN_ALIVE                   1
#define SRV_REPLY_EN_UNKNOWN                 1
```

### 9.3 API and table

```c
typedef enum {
    SRV_REPLY_ACTIVATION_ACK,
    SRV_REPLY_ACTIVATION_REJECTED,
    SRV_REPLY_ACTIVATION_FAILED,
    SRV_REPLY_ORDER_SUMMARY,
    SRV_REPLY_STATUS,
    SRV_REPLY_ALIVE,
    SRV_REPLY_UNKNOWN,
    SRV_REPLY_MAX                       /* must be last */
} srv_reply_id_t;

/* Formats the payload and queues it on the publish topic if this reply is enabled.
 * Returns true if queued; false if disabled, the queue is full, or the args are bad (logged). */
bool SRV_Reply(srv_reply_id_t id, const char *fmt, ...);
```

The C file holds one `const` table indexed by `srv_reply_id_t`, with `{ enabled, name }` per entry. It is built from the switches above. A `_Static_assert` checks that the table size equals `SRV_REPLY_MAX`.

**To add a future reply:** add one enum value, one `#define` and one table row, then call `SRV_Reply()`.

Every existing direct `ESP_RequestPublish(...)` call for a server reply is replaced. There are 4 of them: [MDB_Handler.c:668](../Core/Src/MDB_Handler.c#L668), [:1161](../Core/Src/MDB_Handler.c#L1161), and [ESP8266_Handler.c:1250, 1260, 1270](../Core/Src/ESP8266_Handler.c#L1250). `ESP_RequestPublish` is still used internally by `SRV_Reply`.

Other rules for `SRV_Reply`:

- **Buffer.** It formats into a local buffer of `ESP_TASK_MAX_MESSAGE_LEN` (128 bytes). If the text would be truncated, it logs an error and does **not** send. A truncated reply would cut off the trailing `<sid>`. The longest reply (`ORDER_SUMMARY` with a 44-character sid) is about 80 bytes.
- **Queue full.** If `xQueueSend` fails, it logs the error. Today this failure is ignored with no log.
- **Disabled reply.** A disabled reply only logs at debug level. It does not change device behaviour; for example, a busy request is still ignored when `ACTIVATION_REJECTED` is disabled.

---

## 10. Concurrency and timing rules

1. **One owner of the request data.** Only `VendReq_Manager.c` reads or writes its context:
   - the state
   - the amount
   - `session_id[MAX_SESSION_ID_SIZE]`
   - the deadline
   - `cancel_pending`
   - the summary-sent flag
   - the pending READY (`ready_pending`, `ready_sid`)

   `g_session_id` and `balance_setValue` are no longer used by the vend logic.
2. **Short critical sections.** Every check-and-set on the context happens inside `taskENTER_CRITICAL()` / `taskEXIT_CRITICAL()`, for example IDLE → WAIT_ENABLE, WAIT_ENABLE → WAIT_SELECT against T_ENABLE expiry, and the deadline checks. The longest work inside one is a copy of at most 45 bytes, a few microseconds. That is well below one MDB word time (about 1.15 ms at 9600 baud), so the USART1 ISR at NVIC priority 5 is masked only briefly.
3. **No publishing inside a critical section.** The data needed for a reply is copied out first, and `SRV_Reply()` is called after `taskEXIT_CRITICAL()`.
4. **Parse before lock.** `handle_vend_request_topic` parses into **local** variables.
   - If parsing fails, it sends `INVALID` (if a sid can be recovered) and returns.
   - Otherwise it calls `VendReq_TryAccept()`.

   A rejected or invalid message therefore never touches the active session's data (fixes P1).
5. **MDB reply timing is not changed.**
   - The new hook calls are O(1).
   - `SRV_Reply` (`vsnprintf` + a non-blocking queue send) runs at the same points where the code already runs `snprintf` + `ESP_RequestPublish` today.
   - The POLL → reply time must be measured on the logic analyser before and after the change (§12).
6. **Stack.** `vsnprintf` runs in `mdbCMDProcessTask` and `mdbRxTask`, which have 384 words each. Check `uxTaskGetStackHighWaterMark()` after testing and raise the stack if fewer than 64 words are left.
   - Static estimate from the `.su` files, for the deepest new path (ACK → `MDB_ChangeState` → `VendReq_OnMdbStateChange` → `STATUS:READY` in `mdbRxTask`): about 830 bytes of 1536.
7. **Known, accepted ordering windows.** Replies are sent after the critical section, so two replies queued from different tasks at nearly the same instant can be queued in swapped order:
   - A `STATUS:READY:<old sid>` can be queued just after a new request was accepted.
   - In the guard case, `ORDER_SUMMARY` can be queued after `STATUS:READY` for the same sid.

   Both need two events within microseconds of each other (for example, a guard expiry exactly when the VMC returns to ENABLED). Each reply is still correct for its own sid. Not fixed, to keep replies out of critical sections.

---

## 11. Inbound message queue (P8)

The goal is to stop a second server message from corrupting the one being parsed.

1. **Replace the global buffers with a queue.** `g_mqtt_topic` / `g_mqtt_message` plus `xTaskNotifyGive` are replaced, **on the TLS path**, by `espInboundQueue`. It holds 3 items of `{ char topic[64]; char message[128]; }`.
   - 64 bytes for the topic is enough: the subscribe topic `server-publish/<uuid>` is 51 characters.
   - This adds about 600 bytes of FreeRTOS heap, out of `configTOTAL_HEAP_SIZE` = 24 KB. Free heap is checked with `xPortGetFreeHeapSize()` after a TLS handshake.
2. **Producer.** `tls_mqtt_message_sink` ([system_tasks.c:323](../Core/Src/system_tasks.c#L323)) uses `xQueueSend(..., 0)`. If the queue is full, it logs and drops the message.
3. **Consumer.** `espMqttProcessTask` ([system_tasks.c:454](../Core/Src/system_tasks.c#L454)) uses `xQueueReceive(..., portMAX_DELAY)`, then calls `ESP_ProcessMQTTMessage(item.topic, item.message)`. `ResetMessageBuffer()` is no longer called on this path.
4. **Legacy path left as is.** The legacy AT path (`#else`) writes the globals from the ISR ([ESP8266_Handler.c:775-794](../Core/Src/ESP8266_Handler.c#L775-L794)) and is not changed. It is not the shipped build, and copying 192 bytes inside an ISR is not acceptable.

---

## 12. Sequences after the change

**S1: normal vend**
```
Server ACTIVATION:500:A  -> TryAccept OK                       REQ_WAIT_ENABLE (T_ENABLE 30 s)
POLL (ENABLED)           -> ACTIVATION_ACK:A, BEGIN SESSION    REQ_WAIT_SELECT
ACK                      -> SESSION_IDLE                       T_SELECT 60 s armed
VEND REQUEST             -> approve                            REQ_VENDING
... VEND APPROVED, VEND SUCCESS -> RequestCancel(AFTER_VEND)
POLL (SESSION_IDLE)      -> CANCEL_SESSION, SESSION CANCEL REQ REQ_ENDING
SESSION COMPLETE         -> END SESSION, ORDER_SUMMARY:..:SUCCESS:A   REQ_DONE
ACK                      -> ENABLED                            REQ_IDLE -> STATUS:READY:A
```

**S2: busy (R1).** While S1 is in any state other than `REQ_IDLE`, `ACTIVATION:300:B` arrives. The device sends `ACTIVATION_REJECTED:BUSY:B`. The amount, sid `A` and the timers are unchanged.

**S3: no selection (R2).**
```
... SESSION_IDLE, T_SELECT expires -> cancel_pending = TIMEOUT
POLL -> CANCEL_SESSION (SESSION CANCEL REQ)                         REQ_ENDING
SESSION COMPLETE -> END SESSION, ORDER_SUMMARY:00:0:TIMEOUT:A       REQ_DONE
ACK -> ENABLED -> STATUS:READY:A                                    REQ_IDLE
```

**S4: machine not enabled (R3).** `ACTIVATION:500:A` arrives while MDB is `DISABLED`, `INIT`, or has no bus. The request waits in `REQ_WAIT_ENABLE`. After 30 s the device sends `ACTIVATION_FAILED:NOT_ENABLED:A` and goes to `REQ_IDLE`, with READY pending for `A`. When MDB later reaches `ENABLED`, the device sends `STATUS:READY:A`, and the old request does **not** start.

**S5: the machine is enabled before T_ENABLE expires.** The first POLL in `ENABLED` starts the session, as in S1.

**S6: customer or VMC cancels before selecting (P5).** SESSION COMPLETE arrives in `SESSION_IDLE`. The device sends END SESSION and `ORDER_SUMMARY:00:0:FAILURE:A`. After the ACK it goes to `ENABLED` and sends `STATUS:READY:A`.

**S7: VMC RESET in the middle of a session (P7).** The state hook sees session state → `RESET`. The device sends `ORDER_SUMMARY:...:<SUCCESS if already vended, else FAILURE>:A` and moves to `REQ_DONE`. The setup sequence then brings MDB to `ENABLED`, and the device sends `STATUS:READY:A`.

**S8: VMC stops answering mid-vend, or leaves the device in VEND_PROCESS (P6).** The guard expires after 300 s. The device sends `ORDER_SUMMARY:...:FAILURE:A` and goes to `REQ_IDLE`, with READY pending for `A`. `STATUS:READY:A` is sent when the VMC recovers and MDB reaches `ENABLED`.

**S9: MQTT drops during a session.** The session continues on the MDB side. `ORDER_SUMMARY:...:A` and `STATUS:READY:A` are queued and delivered after reconnect. Nothing extra is published at reconnect (D12).

**S10: invalid request (D11).**
- `ACTIVATION:abc:C` → `ACTIVATION_REJECTED:INVALID:C`.
- `ACTIVATION:500` (no sid) → no reply, log only.

In both cases the active request, if any, is not affected.

---

## 13. File-by-file change list

| File | Change |
|---|---|
| `Core/Inc/VendReq_Manager.h`, `Core/Src/VendReq_Manager.c` | **New.** Timeouts config, request state, API (`TryAccept`, `TryStartSession`, `OnVendRequest`, `RequestCancel`, `ConsumeCancel`, `OnSessionComplete`, `OnMdbStateChange`, `PeriodicCallback`), pending-READY rule. |
| `Core/Inc/Server_Reply.h`, `Core/Src/Server_Reply.c` | **New.** Reply IDs, enable switches, `SRV_Reply()`. |
| `Core/Src/MDB_Handler.c`, `Core/Inc/MDB_Handler.h` | Hook calls from §7. No new sub-command cases (D9). Remove the old vend-flag API. Declare `MDB_GetCashlessState`. |
| `Core/Src/ESP8266_Handler.c` | `handle_vend_request_topic`: parse into locals. On failure, send `INVALID` with the recovered sid (D11). On success, call `VendReq_TryAccept()`. Remove the TODO. `ping` and unknown-topic replies go through `SRV_Reply`. |
| `Core/Src/system_tasks.c` | Inbound queue (§11). Register `VendReq_PeriodicCallback`. |
| `Core/Inc/Periodic_Task_Manager.h` | Add `PERIODIC_MODULE_VEND_REQ` before `PERIODIC_MODULE_MAX`. |
| `DOCs/MDB_Handler.md`, `DOCs/ESP8266_Handler.md` | Update the server protocol section, which is stale today (it mentions `VEND_REQ_APPROVED`). Link to this design. |

New `.c` files must be added to the STM32CubeIDE build. Files under `Core/Src` are picked up automatically by the managed build; check this after the first build.

### Implementation order (one coder at a time; several phases touch `ESP8266_Handler.c`)

1. `Server_Reply` module, and route the existing 4 replies through it. Behaviour does not change.
2. Inbound queue (P8).
3. `VendReq_Manager` plus the MDB hooks, covering R1, R2, R3, D11, P5, P7 and P9, plus the guard.
4. Pending `STATUS:READY:<sid>` (R4).

---

## 14. Test plan (bench, with the VMC or an MDB simulator)

| # | Test | Expected |
|---|---|---|
| T1 | Normal vend (S1) | Same MDB traffic as today. Replies in order: `ACTIVATION_ACK:A`, `ORDER_SUMMARY ... SUCCESS:A`, `STATUS:READY:A`. |
| T2 | Second ACTIVATION at each request-layer state | `ACTIVATION_REJECTED:BUSY:<sid2>`. `ORDER_SUMMARY` still carries sid1. |
| T3 | No selection | Cancel after 60 s ±0.2 s. Then `ORDER_SUMMARY ... TIMEOUT:A`, then `STATUS:READY:A`. |
| T4 | Select at 59.9 s (race) | The vend completes normally, with no cancel. |
| T5 | ACTIVATION with the VMC unplugged or before enable | `ACTIVATION_FAILED:NOT_ENABLED:<sid>` after 30 s. Plug in the VMC afterwards: `STATUS:READY:<sid>`, and **no** session starts. |
| T6 | ACTIVATION, then the machine is enabled after 10 s | The session starts normally. |
| T7 | Customer presses cancel on the machine before selecting | `ORDER_SUMMARY ... FAILURE:A`, `STATUS:READY:A`. The next request works (checks P5 and the stale DISABLE flag). |
| T8 | VMC RESET mid-session | `ORDER_SUMMARY ...:A`, then `STATUS:READY:A` after setup. |
| T9 | VMC disconnected mid-vend | Guard expiry after 300 s and `ORDER_SUMMARY ... FAILURE:A`. Reconnect the VMC: `STATUS:READY:A` after setup. |
| T10 | Wi-Fi off during a session, then on | `ORDER_SUMMARY` and `STATUS:READY` for that sid are delivered after reconnect. Nothing is published at boot or at reconnect itself. |
| T11 | Each `SRV_REPLY_EN_*` = 0, and `SRV_REPLY_ENABLE_ALL` = 0 | That reply (or every reply) is not published. Device behaviour is unchanged. |
| T12 | Timing | The POLL → reply time on the logic analyser is no worse than before. Stack high-water marks and free heap are logged. |
| T13 | Regression on the transitions in §7.1 | Every MDB reply and transition outside C1 and C2 is byte-identical to a bus capture taken before the change. |
| T14 | Invalid requests (S10), sent both while idle and while busy | `ACTIVATION_REJECTED:INVALID:<sid>` when a sid can be recovered, otherwise no reply. The active request is unchanged. |
| T15 | New request sent while a READY is still pending (after an R3 timeout, machine still down) | The new request is accepted. The old pending READY is never sent. The new request ends with its own replies. |

---

## 15. Open items for review

None. Every item was closed in review:

- the guard value (D8: 300 s)
- the VEND_PROCESS sub-commands (D9: not added)
- the scope (D6: confirmed)
- the position of `<sid>` (D10: last field)
- the reject on parse failure (D11: yes)
- no reply without a session id (D12)

## 16. Out of scope (noted, not changed)

- The `ORDER_SUMMARY` item-id format `%d%d` is ambiguous (H=1, L=23 and H=12, L=3 both give `123`). Only the low byte of the price is sent.
- In the default branches, `01D5` / `01D7` / RESET still force the state. This change only reports and recovers the session (P7); it does not change the VMC protocol behaviour.
- In the TLS build the communication LED does not blink, because `esp_current_status` is never set to `ESP_STATUS_MQTT_CONNECTED` there.
- `HAL_UART_Transmit_IT` return values are ignored, and `MDB_RXbuffer` writes are not bounds-checked.
- The Wi-Fi and MQTT credentials are in the source tree.
- An amount above `Max_balance` (244) is still capped silently by `Set_CurBalance` ([MDB_Handler.c:556](../Core/Src/MDB_Handler.c#L556)) and is not treated as `INVALID`. It could become an `ACTIVATION_REJECTED:INVALID:<sid>` case later.
