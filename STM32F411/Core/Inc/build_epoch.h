/*******************************************************************************
 * @file    build_epoch.h
 * @brief   Wall-clock seed for X.509 validity checking -- GENERATED
 *
 * @details wolfssl_port.c includes this via __has_include and falls back to a
 *          hardcoded constant when it is absent. That fallback is what made the
 *          lab CA fail to load with ASN_BEFORE_DATE_E (-150): the constant said
 *          2026-10-01 while the certificate had been generated on 2026-10-06,
 *          so the device believed the CA did not exist yet.
 *
 *          REGENERATE THIS BEFORE A BUILD WHOSE CERTIFICATES ARE NEWER THAN IT.
 *          From the project root:
 *
 *              python -c "import time,io; t=int(time.time()); io.open(r'Core/Inc/build_epoch.h','a')" 
 *
 *          or simply edit the number below to the current UTC epoch seconds.
 *
 *          This is still a FIXED clock, not a real one: it only advances when
 *          regenerated, so certificate EXPIRY is not genuinely enforced and a
 *          long-lived image drifts further behind real time every day. SNTP
 *          over AT commands is the actual fix and remains outstanding.
 *
 *          Generated: 2026-10-06 16:26:32 UTC
 ******************************************************************************/

#ifndef BUILD_EPOCH_H
#define BUILD_EPOCH_H

#define TLS_BUILD_EPOCH  (1791303992L)

#endif /* BUILD_EPOCH_H */
