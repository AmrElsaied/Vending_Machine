# wolfSSL / wolfMQTT integration notes

Vendored for the STM32F411 vending machine controller. Read this before
upgrading, adding files, or "cleaning up" anything in here.

| | |
|---|---|
| wolfSSL | v5.9.2-stable |
| wolfMQTT | v1.21.0 |
| Configuration | `Core/Inc/user_settings.h` |
| Build defines | `WOLFSSL_USER_SETTINGS`, `WOLFMQTT_USER_SETTINGS` |
| Include paths | `../Middlewares/Third_Party/wolfSSL`, `../Middlewares/Third_Party/wolfMQTT` |

## Licensing

wolfSSL and wolfMQTT are dual-licensed GPLv2 / commercial. This tree is
currently used for **testing and evaluation only**, which triggers no GPL
obligation because nothing is being distributed.

**Before any unit ships with this firmware**, either obtain a commercial
licence or accept that GPLv2 requires releasing the complete source of this
firmware to anyone who receives a machine. This is a business decision, not a
technical one, and it has not been made yet.

## Why only some files are here

The upstream trees are pruned. Only the translation units needed for a
TLS 1.2/1.3 client with P-256 ECDSA/ECDHE and AES-GCM were copied. Notably
absent and deliberately so:

- `rsa.c`, `dh.c`, `dsa.c` — `NO_RSA` / `NO_DH` / `NO_DSA` in `user_settings.h`.
  **If a broker turns out to serve an RSA certificate chain the handshake will
  fail.** Re-enabling means removing `NO_RSA`, adding `WOLFSSL_HAVE_SP_RSA`,
  and copying `wolfcrypt/src/rsa.c` back. Budget ~8 KB flash, ~4 KB pool.
- `curve25519.c`, `ed25519.c`, `curve448.c`, post-quantum, SM2/3/4 — unused.
- `dtls.c`, `dtls13.c`, `quic.c`, `sniffer.c` — unused transports.

## Files that must NOT be compiled separately

wolfSSL 5.9 splits `ssl.c` into fragments that are `#include`d into it rather
than compiled as their own translation units. Each one starts with an
`#if !defined(WOLFSSL_..._INCLUDED) #error` guard, so building them standalone
fails loudly.

They are present on disk because `ssl.c` includes them by literal relative
path, and they are excluded from the build via the `excluding=` attribute on
the `Middlewares` source entry in `.cproject` (both Debug and Release).

```
src/: bio.c conf.c pk.c pk_ec.c pk_rsa.c ssl_api_cert.c ssl_api_crl_ocsp.c
      ssl_api_dtls.c ssl_api_ext.c ssl_api_pk.c ssl_asn1.c ssl_bn.c
      ssl_certman.c ssl_crypto.c ssl_ech.c ssl_load.c ssl_misc.c ssl_p7p12.c
      ssl_sess.c ssl_sk.c x509.c x509_str.c
wolfcrypt/src/: asn_orig.c evp.c evp_pk.c misc.c
```

If you upgrade wolfSSL, regenerate that list — the set changes between
releases. They are identifiable by their include guard:

```bash
for f in src/*.c wolfcrypt/src/*.c; do
  head -60 "$f" | grep -qE '^#(if !defined\(WOLFSSL_[A-Z0-9_]*INCLUDED\)|ifndef WOLFSSL_[A-Z0-9_]*INCLUDED)' && echo "$f"
done
```

## wolfSSL is built at -O2, even in Debug

There is a per-folder `folderInfo` override in `.cproject` pinning
`Middlewares/Third_Party/wolfSSL` to `-O2` while the rest of the project stays
at `-O0`.

This is not a micro-optimisation. At the project-wide `-O0`, software P-256 on
this 84 MHz Cortex-M4 takes **20–45 seconds** per handshake instead of roughly
2 seconds. The symptom looks like "wolfSSL is too slow for this MCU", and the
cause is a build flag. `CRYPTO_SELFTEST_Run()` detects this and says so
explicitly rather than letting you draw the wrong conclusion.

## Hardware notes specific to the STM32F411

The F411 has **no CRYP, no HASH and no RNG peripheral** — only CRC. Verified
against `stm32f411xe.h`, which defines no `CRYP_BASE`, `HASH_BASE` or
`RNG_BASE`.

`user_settings.h` therefore defines `WOLFSSL_STM32F4` together with
`NO_STM32_RNG`, `NO_STM32_CRYPTO`, `NO_STM32_HASH` and `NO_STM32_HMAC`.
Without those four, `settings.h` auto-enables hardware acceleration paths for
peripherals that do not exist on this part. Do not remove them, and do not
define `WOLFSSL_STM32_CUBEMX`.

Because there is no RNG, the DRBG seed comes from `Core/Src/wolfssl_port.c`
(LSI oscillator jitter via TIM5 input capture + ADC noise). See the header
comment in that file — **its statistical validation is an open task**, not a
completed one.

## Memory

wolfSSL runs entirely out of a 40 KB static pool in `wolfssl_port.c`
(`s_tls_pool`), installed as wolfSSL's global heap hint. Combined with
`WOLFSSL_NO_MALLOC`, no wolfSSL allocation can reach newlib `malloc` or the
FreeRTOS heap.

That matters here: the FreeRTOS heap (`configTOTAL_HEAP_SIZE`) is ~98%
consumed by existing tasks and queues, with roughly 250 bytes spare. Anything
TLS-related must be statically allocated.

Measured with the M1.5 self-test linked in:

| | bytes |
|---|---|
| `.text` | 134,624 of 524,288 flash (26%) |
| `.data` + `.bss` | 66,736 of 131,072 RAM (51%) |
| of which TLS pool | 40,960 |

The deepest single wolfSSL stack frame is **3,960 bytes** (`sp_cortexm.c`).
Any FreeRTOS task that calls into wolfSSL needs to be sized against that plus
call depth — measure with `uxTaskGetStackHighWaterMark()`, do not guess.
