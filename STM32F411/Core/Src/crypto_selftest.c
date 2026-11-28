/*******************************************************************************
 * @file    crypto_selftest.c
 * @brief   On-target wolfCrypt validation and P-256 performance benchmark
 *
 * @details
 * See crypto_selftest.h. Timing uses the Cortex-M4 DWT cycle counter rather
 * than HAL_GetTick(), so a 2 ms AES test is still measured meaningfully
 * instead of rounding to "0 ms".
 *
 * @version 1.0
 ******************************************************************************/

#include "crypto_selftest.h"

#ifdef TLS_RUN_CRYPTO_SELFTEST

#include "wolfssl_port.h"
#include "main.h"
#include "stm32f4xx_hal.h"

#include <wolfssl/wolfcrypt/settings.h>
#include <wolfssl/wolfcrypt/sha256.h>
#include <wolfssl/wolfcrypt/aes.h>
#include <wolfssl/wolfcrypt/random.h>
#include <wolfssl/wolfcrypt/ecc.h>
#include <wolfssl/wolfcrypt/error-crypt.h>

#include <stdio.h>
#include <stdarg.h>
#include <string.h>

/******************************************************************************
 *                             Module Config                                  *
 ******************************************************************************/

/* Pass/fail threshold for one full P-256 exchange (keygen + sign + verify).
 * Derived from the handshake budget: a TLS 1.2 ECDHE-ECDSA client handshake
 * does roughly one keygen, one shared-secret derivation and one or two
 * signature verifications, so the combined figure below is a good proxy for
 * "the handshake will land inside a few seconds". */
#define ECC_BUDGET_MS           (1500U)
#define ECC_ITERATIONS          (5U)

#define PRINT_BUF_SZ            (160U)

/******************************************************************************
 *                          Private Variables                                 *
 ******************************************************************************/
extern UART_HandleTypeDef huart6;   /* debug UART, see ESP8266_PBCFG/SYS_Logger */

static char s_print_buf[PRINT_BUF_SZ];

/******************************************************************************
 *                         Private Prototypes                                 *
 ******************************************************************************/
static void     dbg(const char *fmt, ...);
static void     dbg_hex(const char *label, const uint8_t *buf, uint32_t len);
static void     cycle_counter_init(void);
static uint32_t cycles_now(void);
static uint32_t cycles_to_us(uint32_t cycles);

static bool test_sha256(void);
static bool test_aes_gcm(void);
static bool test_entropy(void);
static bool test_rng(void);
static bool test_ecc_p256(uint32_t *total_ms_out);

/******************************************************************************
 *                          Public Functions                                  *
 ******************************************************************************/

bool CRYPTO_SELFTEST_Run(void)
{
    bool     ok = true;
    uint32_t ecc_total_ms = 0U;
    wolfssl_port_status_t port_st;

    cycle_counter_init();

    dbg("\r\n");
    dbg("========================================\r\n");
    dbg(" wolfCrypt self-test  (milestone M1.5)\r\n");
    dbg(" STM32F411CEU6 @ %lu Hz\r\n", (unsigned long)SystemCoreClock);
    dbg("========================================\r\n");

    /* ---- platform port (entropy hardware + static pool) ---- */
    port_st = WOLFSSL_PORT_Init();
    if (port_st != WOLFSSL_PORT_OK) {
        dbg("[FAIL] WOLFSSL_PORT_Init -> %d\r\n", (int)port_st);
        dbg("       1=LSI 2=ADC 3=pool 4=entropy\r\n");
        return false;   /* nothing below can work without this */
    }
    dbg("[ OK ] port init: LSI + ADC noise sources, %lu KB pool\r\n",
        (unsigned long)(WOLFSSL_PORT_POOL_SIZE / 1024U));

    if (wolfCrypt_Init() != 0) {
        dbg("[FAIL] wolfCrypt_Init\r\n");
        return false;
    }

    /* ---- known-answer tests ---- */
    ok &= test_sha256();
    ok &= test_aes_gcm();

    /* ---- entropy and DRBG ---- */
    ok &= test_entropy();
    ok &= test_rng();

    /* ---- the number this whole milestone exists to produce ---- */
    ok &= test_ecc_p256(&ecc_total_ms);

    /* ---- verdict ---- */
    dbg("----------------------------------------\r\n");
    dbg("pool high-water: %lu bytes of %lu\r\n",
        (unsigned long)WOLFSSL_PORT_PoolHighWater(),
        (unsigned long)WOLFSSL_PORT_POOL_SIZE);

    if (ecc_total_ms > ECC_BUDGET_MS) {
        dbg("[WARN] P-256 total %lu ms exceeds the %lu ms budget.\r\n",
            (unsigned long)ecc_total_ms, (unsigned long)ECC_BUDGET_MS);
        dbg("       Most likely cause: wolfSSL built at -O0.\r\n");
        dbg("       Check that Middlewares/Third_Party/wolfSSL compiles at\r\n");
        dbg("       -O2 (see the folderInfo override in .cproject).\r\n");
        ok = false;
    }

    dbg("RESULT: %s\r\n", ok ? "PASS" : "FAIL");
    dbg("========================================\r\n\r\n");
    return ok;
}

void CRYPTO_SELFTEST_DumpEntropy(uint32_t total_bytes)
{
    uint8_t  chunk[32];
    uint32_t done = 0U;

    dbg("\r\n--- RAW ENTROPY DUMP (%lu bytes, hex) ---\r\n",
        (unsigned long)total_bytes);
    dbg("--- capture, hex-decode, then run dieharder ---\r\n");

    while (done < total_bytes) {
        uint32_t want = total_bytes - done;
        uint32_t i;

        if (want > sizeof(chunk)) {
            want = sizeof(chunk);
        }

        if (WOLFSSL_PORT_RawEntropy(chunk, want) != WOLFSSL_PORT_OK) {
            dbg("\r\n[FAIL] entropy source stalled at %lu bytes\r\n",
                (unsigned long)done);
            return;
        }

        for (i = 0U; i < want; i++) {
            (void)snprintf(s_print_buf, sizeof(s_print_buf), "%02X", chunk[i]);
            (void)HAL_UART_Transmit(&huart6, (uint8_t*)s_print_buf, 2,
                                    HAL_MAX_DELAY);
        }
        done += want;
    }
    dbg("\r\n--- END DUMP ---\r\n");
}

/******************************************************************************
 *                          Private Functions                                 *
 ******************************************************************************/

static void dbg(const char *fmt, ...)
{
    va_list ap;
    int     n;

    va_start(ap, fmt);
    n = vsnprintf(s_print_buf, sizeof(s_print_buf), fmt, ap);
    va_end(ap);

    if (n > 0) {
        if ((size_t)n > sizeof(s_print_buf) - 1U) {
            n = (int)(sizeof(s_print_buf) - 1U);
        }
        (void)HAL_UART_Transmit(&huart6, (uint8_t*)s_print_buf, (uint16_t)n,
                                HAL_MAX_DELAY);
    }
}

static void dbg_hex(const char *label, const uint8_t *buf, uint32_t len)
{
    uint32_t i;

    dbg("%s", label);
    for (i = 0U; i < len; i++) {
        dbg("%02X", buf[i]);
    }
    dbg("\r\n");
}

static void cycle_counter_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

static uint32_t cycles_now(void)
{
    return DWT->CYCCNT;
}

static uint32_t cycles_to_us(uint32_t cycles)
{
    /* SystemCoreClock is 84 MHz here, so cycles/84 = microseconds. Done in
     * two steps to avoid overflowing a 32-bit intermediate. */
    return cycles / (SystemCoreClock / 1000000U);
}

/* --------------------------------------------------------------------------
 * Known-answer tests
 * ------------------------------------------------------------------------ */

static bool test_sha256(void)
{
    /* NIST FIPS 180-4, SHA-256("abc") */
    static const uint8_t expect[32] = {
        0xBA,0x78,0x16,0xBF,0x8F,0x01,0xCF,0xEA,
        0x41,0x41,0x40,0xDE,0x5D,0xAE,0x22,0x23,
        0xB0,0x03,0x61,0xA3,0x96,0x17,0x7A,0x9C,
        0xB4,0x10,0xFF,0x61,0xF2,0x00,0x15,0xAD
    };
    wc_Sha256 sha;
    uint8_t   out[32];
    uint32_t  t0, dt;

    if (wc_InitSha256(&sha) != 0) {
        dbg("[FAIL] SHA-256 init\r\n");
        return false;
    }

    t0 = cycles_now();
    (void)wc_Sha256Update(&sha, (const byte*)"abc", 3);
    (void)wc_Sha256Final(&sha, out);
    dt = cycles_now() - t0;
    (void)wc_Sha256Free(&sha);

    if (memcmp(out, expect, sizeof(expect)) != 0) {
        dbg("[FAIL] SHA-256 known-answer mismatch\r\n");
        dbg_hex("       got: ", out, 32);
        return false;
    }

    dbg("[ OK ] SHA-256 KAT            (%lu us)\r\n",
        (unsigned long)cycles_to_us(dt));
    return true;
}

static bool test_aes_gcm(void)
{
    /* NIST GCM test case 2: 128-bit zero key, 96-bit zero IV, 16 zero bytes */
    static const uint8_t key[16] = {0};
    static const uint8_t iv[12]  = {0};
    static const uint8_t pt[16]  = {0};
    static const uint8_t expect_ct[16] = {
        0x03,0x88,0xDA,0xCE,0x60,0xB6,0xA3,0x92,
        0xF3,0x28,0xC2,0xB9,0x71,0xB2,0xFE,0x78
    };
    static const uint8_t expect_tag[16] = {
        0xAB,0x6E,0x47,0xD4,0x2C,0xEC,0x13,0xBD,
        0xF5,0x3A,0x67,0xB2,0x12,0x57,0xBD,0xDF
    };
    Aes      aes;
    uint8_t  ct[16];
    uint8_t  tag[16];
    uint32_t t0, dt;
    int      ret;

    if (wc_AesInit(&aes, WOLFSSL_PORT_HeapHint(), INVALID_DEVID) != 0) {
        dbg("[FAIL] AES init\r\n");
        return false;
    }
    if (wc_AesGcmSetKey(&aes, key, sizeof(key)) != 0) {
        dbg("[FAIL] AES-GCM set key\r\n");
        wc_AesFree(&aes);
        return false;
    }

    t0  = cycles_now();
    ret = wc_AesGcmEncrypt(&aes, ct, pt, sizeof(pt),
                           iv, sizeof(iv), tag, sizeof(tag), NULL, 0);
    dt  = cycles_now() - t0;
    wc_AesFree(&aes);

    if (ret != 0) {
        dbg("[FAIL] AES-GCM encrypt -> %d\r\n", ret);
        return false;
    }
    if ((memcmp(ct, expect_ct, sizeof(ct)) != 0) ||
        (memcmp(tag, expect_tag, sizeof(tag)) != 0)) {
        dbg("[FAIL] AES-GCM known-answer mismatch\r\n");
        dbg_hex("       ct : ", ct, 16);
        dbg_hex("       tag: ", tag, 16);
        return false;
    }

    dbg("[ OK ] AES-128-GCM KAT        (%lu us)\r\n",
        (unsigned long)cycles_to_us(dt));
    return true;
}

/* --------------------------------------------------------------------------
 * Entropy and DRBG
 * ------------------------------------------------------------------------ */

static bool test_entropy(void)
{
    uint8_t  a[32];
    uint8_t  b[32];
    uint32_t t0, dt_ms;

    t0 = HAL_GetTick();
    if (stm32_entropy_seed(a, sizeof(a)) != 0) {
        dbg("[FAIL] entropy seed call failed\r\n");
        return false;
    }
    dt_ms = HAL_GetTick() - t0;

    if (stm32_entropy_seed(b, sizeof(b)) != 0) {
        dbg("[FAIL] entropy second seed call failed\r\n");
        return false;
    }

    /* Two consecutive seeds being identical means a source is stuck. This is
     * a smoke test only -- it catches a dead source, and proves nothing at all
     * about entropy quality. That needs the L4 statistical run. */
    if (memcmp(a, b, sizeof(a)) == 0) {
        dbg("[FAIL] two seeds identical -- noise source is stuck\r\n");
        return false;
    }

    dbg("[ OK ] entropy seed           (%lu ms per 32 B)\r\n",
        (unsigned long)dt_ms);
    dbg_hex("       sample: ", a, 16);
    return true;
}

static bool test_rng(void)
{
    WC_RNG   rng;
    uint8_t  buf[32];
    uint32_t t0, dt;
    int      ret;

    ret = wc_InitRng_ex(&rng, WOLFSSL_PORT_HeapHint(), INVALID_DEVID);
    if (ret != 0) {
        dbg("[FAIL] wc_InitRng -> %d\r\n", ret);
        return false;
    }

    t0  = cycles_now();
    ret = wc_RNG_GenerateBlock(&rng, buf, sizeof(buf));
    dt  = cycles_now() - t0;
    (void)wc_FreeRng(&rng);

    if (ret != 0) {
        dbg("[FAIL] wc_RNG_GenerateBlock -> %d\r\n", ret);
        return false;
    }

    dbg("[ OK ] Hash-DRBG 32 B         (%lu us)\r\n",
        (unsigned long)cycles_to_us(dt));
    return true;
}

/* --------------------------------------------------------------------------
 * P-256 benchmark -- the deciding measurement for this milestone
 * ------------------------------------------------------------------------ */

static bool test_ecc_p256(uint32_t *total_ms_out)
{
    WC_RNG   rng;
    ecc_key  key;
    uint8_t  hash[32];
    uint8_t  sig[ECC_MAX_SIG_SIZE];
    word32   sig_len;
    uint32_t i;
    uint32_t keygen_us = 0U, sign_us = 0U, verify_us = 0U;
    int      ret;
    int      verified = 0;
    bool     ok = true;

    *total_ms_out = 0U;

    if (wc_InitRng_ex(&rng, WOLFSSL_PORT_HeapHint(), INVALID_DEVID) != 0) {
        dbg("[FAIL] ECC: RNG init\r\n");
        return false;
    }

    memset(hash, 0xA5, sizeof(hash));

    for (i = 0U; i < ECC_ITERATIONS; i++) {
        uint32_t t0;

        if (wc_ecc_init_ex(&key, WOLFSSL_PORT_HeapHint(), INVALID_DEVID) != 0) {
            dbg("[FAIL] ECC: key init\r\n");
            ok = false;
            break;
        }

        /* --- key generation (ECDHE ephemeral cost) --- */
        t0  = cycles_now();
        ret = wc_ecc_make_key_ex(&rng, 32, &key, ECC_SECP256R1);
        keygen_us += cycles_to_us(cycles_now() - t0);
        if (ret != 0) {
            dbg("[FAIL] ECC: make_key -> %d\r\n", ret);
            wc_ecc_free(&key);
            ok = false;
            break;
        }

        /* --- signature generation --- */
        sig_len = (word32)sizeof(sig);
        t0  = cycles_now();
        ret = wc_ecc_sign_hash(hash, sizeof(hash), sig, &sig_len, &rng, &key);
        sign_us += cycles_to_us(cycles_now() - t0);
        if (ret != 0) {
            dbg("[FAIL] ECC: sign -> %d\r\n", ret);
            wc_ecc_free(&key);
            ok = false;
            break;
        }

        /* --- signature verification (what cert-chain checking costs) --- */
        t0  = cycles_now();
        ret = wc_ecc_verify_hash(sig, sig_len, hash, sizeof(hash),
                                 &verified, &key);
        verify_us += cycles_to_us(cycles_now() - t0);
        if ((ret != 0) || (verified != 1)) {
            dbg("[FAIL] ECC: verify -> ret %d, result %d\r\n", ret, verified);
            wc_ecc_free(&key);
            ok = false;
            break;
        }

        wc_ecc_free(&key);
    }

    (void)wc_FreeRng(&rng);

    if (!ok) {
        return false;
    }

    keygen_us /= ECC_ITERATIONS;
    sign_us   /= ECC_ITERATIONS;
    verify_us /= ECC_ITERATIONS;

    dbg("[ OK ] P-256 keygen           (%lu ms avg)\r\n",
        (unsigned long)(keygen_us / 1000U));
    dbg("[ OK ] P-256 sign             (%lu ms avg)\r\n",
        (unsigned long)(sign_us / 1000U));
    dbg("[ OK ] P-256 verify           (%lu ms avg)\r\n",
        (unsigned long)(verify_us / 1000U));

    *total_ms_out = (keygen_us + sign_us + verify_us) / 1000U;
    dbg("       combined: %lu ms  (budget %lu ms)\r\n",
        (unsigned long)*total_ms_out, (unsigned long)ECC_BUDGET_MS);

    return true;
}

#endif /* TLS_RUN_CRYPTO_SELFTEST */
