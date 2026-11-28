# Bugfix: MQTT QoS 0 Message Payload Truncated (First 2 Characters Dropped)

## Problem

When an MQTT message is published at **QoS 0** (e.g. `ACTIVATION:300:94b30fbd-91cf-4421-a127-395c5b5cf3c3`),
the first two characters of the payload were silently dropped, resulting in `TIVATION:...` being received
instead of `ACTIVATION:...`. This caused `handle_vend_request_topic()` to never be called because the
keyword match `"ACTIVATION:"` failed.

**Root Cause:**
In the MQTT PUBLISH packet format, a 2-byte **Packet Identifier** field follows the topic string —
but this field is **only present for QoS 1 and QoS 2**. For QoS 0 it does not exist.

The old code had a hardcoded `+2` offset in `espMqttProcessTask` to skip these bytes unconditionally,
which always skipped the first 2 bytes of the actual payload on QoS 0 messages.

---

## Fix: Two Files Must Be Changed

---

### File 1: `Core/Src/ESP8266_Handler.c`

**Location:** Inside `ESP_UART_RxCallback()`, in the `ESP_STATE_RECEIVING_PAYLOAD` block.

#### Step 1 — Replace the old header-skip block

**FIND this exact code:**
```c
		// 1. Ignore the first two bytes and check length
		if (current_payload_len < 4) {
			parse_ok = false;
		}

		if (parse_ok) {
			payload_ptr += 2; // Skip first two bytes
			current_payload_len -= 2;
```

**REPLACE WITH:**
```c
		// 1. Read QoS from fixed header byte, then skip fixed header + remaining length byte
		if (current_payload_len < 4) {
			parse_ok = false;
		}

		if (parse_ok) {
			uint8_t mqtt_qos = (payload_ptr[0] >> 1) & 0x03; // bits 2:1 of fixed header
			payload_ptr += 2; // Skip fixed header and remaining length byte
			current_payload_len -= 2;
```

---

#### Step 2 — Replace the message extraction block (after topic is extracted)

**FIND this exact code:**
```c
				payload_ptr += topic_len; // Move past the original topic string length
				current_payload_len -= topic_len;

				// 5. Extract and Store the Message (as String) in Global Buffer
				uint16_t message_len = current_payload_len;
```

**REPLACE WITH:**
```c
				payload_ptr += topic_len; // Move past the original topic string length
				current_payload_len -= topic_len;

				// Skip 2-byte Packet Identifier only present for QoS 1 and QoS 2
				if (mqtt_qos > 0) {
					if (current_payload_len < 2) {
						parse_ok = false;
					} else {
						payload_ptr += 2;
						current_payload_len -= 2;
					}
				}

				// 5. Extract and Store the Message (as String) in Global Buffer
				uint16_t message_len = current_payload_len;
```

---

### File 2: `Core/Src/system_tasks.c`

**Location:** Inside `espMqttProcessTask()`.

#### Replace the message processing call

**FIND this exact code:**
```c
        /* Process the MQTT message using global buffers */
        ESP_ProcessMQTTMessage(g_mqtt_topic, g_mqtt_message+2);
```

**REPLACE WITH:**
```c
        /* Process the MQTT message using global buffers */
        ESP_ProcessMQTTMessage(g_mqtt_topic, g_mqtt_message);
```

**Why:** The `+2` was a workaround to skip the Packet Identifier that was previously left inside
`g_mqtt_message`. Now that the ISR handles this conditionally based on QoS, the offset is no
longer needed and must be removed.

---

## Summary

| File | Change |
|---|---|
| `Core/Src/ESP8266_Handler.c` | Read QoS from fixed header; skip Packet Identifier only when QoS > 0 |
| `Core/Src/system_tasks.c` | Remove `+2` offset from `g_mqtt_message` in `ESP_ProcessMQTTMessage()` call |
