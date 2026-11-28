/*******************************************************************************
 * @file    mqtt_ca_cert.h
 * @brief   Trust anchor for the MQTT broker
 *
 * @details The certificate is stored DER-encoded rather than PEM: it is ~25%
 *          smaller and, more importantly, it saves wolfSSL a base64 decode at
 *          load time, which on a part with no spare RAM is worth having.
 *
 *          Load it with WOLFSSL_FILETYPE_ASN1 (NOT ..._PEM):
 *
 *              wolfSSL_CTX_load_verify_buffer(ctx,
 *                                             mqtt_ca_cert_der,
 *                                             MQTT_CA_CERT_DER_LEN,
 *                                             WOLFSSL_FILETYPE_ASN1);
 *
 *          Regenerate with the script in C:\Users\Magdy\mqtt-tls.
 ******************************************************************************/

#ifndef MQTT_CA_CERT_H
#define MQTT_CA_CERT_H

#ifdef __cplusplus
extern "C" {
#endif

/** Size of the DER-encoded trust anchor, in bytes. */
#define MQTT_CA_CERT_DER_LEN    (933U)

/**
 * @brief DER-encoded root CA that signs the broker's certificate
 * @note  const, so this lives in .rodata and costs no RAM.
 */
extern const unsigned char mqtt_ca_cert_der[MQTT_CA_CERT_DER_LEN];

#if defined(TLS_LAB_CA)
/** Size of the lab trust anchor, in bytes. */
#define MQTT_LAB_CA_CERT_DER_LEN    (889U)

/**
 * @brief DER-encoded lab CA, trusted IN ADDITION to the production anchor
 * @note  Bench only. Guarded by TLS_LAB_CA; must not be defined in a release
 *        build -- its private key is not protected.
 */
extern const unsigned char mqtt_lab_ca_cert_der[MQTT_LAB_CA_CERT_DER_LEN];
#endif


#ifdef __cplusplus
}
#endif

#endif /* MQTT_CA_CERT_H */
