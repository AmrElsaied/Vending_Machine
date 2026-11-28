/*******************************************************************************
 * @file    mqtt_credentials.h
 * @brief   Broker account for this build -- NOT TRACKED BY GIT
 *
 * @details This file is listed in .gitignore. Keep it that way.
 *
 *          These values used to live in ESP8266_Handler.h, which is tracked, so
 *          the previous pair sits in the repository history in cleartext and
 *          must be considered burned. Deleting it from the tip would not help;
 *          anyone with a clone still has it.
 *
 *          Copy mqtt_credentials.h.template over this file and fill it in when
 *          setting up a new working tree.
 *
 *          Account issued 2026-10-06. Used by both the mock local broker and
 *          the on-site test, so the two differ only by address.
 ******************************************************************************/

#ifndef MQTT_CREDENTIALS_H_
#define MQTT_CREDENTIALS_H_

#define MQTT_PACKET_USERNAME    "0797ac60-d2d8-44e7-b471-a8efd7cb107c"
#define MQTT_PACKET_PASSWORD    "wwITCKND7jbMwGMY2HnwQJ7ZIAEDL79qtBjwCmLSpsO4lu1Ti4b3dNnqz7sOdvNr"

#endif /* MQTT_CREDENTIALS_H_ */
