/*******************************************************************************
 * @file    crypto_selftest.h
 * @brief   On-target wolfCrypt validation and P-256 performance benchmark
 *
 * @details
 * Milestone M1.5. This runs before any networking exists and answers the two
 * questions that decide whether the whole TLS plan is viable on this part:
 *
 *   1. Does the software crypto produce correct results here?
 *   2. Is a P-256 handshake fast enough to be usable at 84 MHz?
 *
 * Results are printed on the debug UART (USART6, 115200 8N1).
 *
 * This module is diagnostic scaffolding, not production code. It is compiled
 * only when TLS_RUN_CRYPTO_SELFTEST is defined.
 *
 * @version 1.0
 ******************************************************************************/

#ifndef CRYPTO_SELFTEST_H_
#define CRYPTO_SELFTEST_H_

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief Run the full crypto self-test and benchmark suite
 * @return true if every known-answer test passed AND the P-256 timing budget
 *         was met; false otherwise
 * @note Blocking, takes several seconds. Safe to call before the FreeRTOS
 *       scheduler starts, which is the intended use.
 */
bool CRYPTO_SELFTEST_Run(void);

/**
 * @brief Stream raw entropy to the debug UART as hex, for offline analysis
 * @param total_bytes How many bytes to emit
 * @note For milestone L4. Capture the output, strip to binary, and run
 *       dieharder or NIST SP 800-22 over it. Expect roughly 1 KB/s: the
 *       physical sources, not the UART, are the bottleneck.
 */
void CRYPTO_SELFTEST_DumpEntropy(uint32_t total_bytes);

#endif /* CRYPTO_SELFTEST_H_ */
