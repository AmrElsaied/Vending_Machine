/*******************************************************************************
 * @file    user_settings.h
 * @brief   wolfSSL / wolfMQTT build configuration for the STM32F411CEU6 VMC
 *
 * @details
 * Tailored to this target. Read the HARDWARE REALITY section before changing
 * anything -- several defaults that look reasonable are wrong for this part.
 *
 * Referenced by wolfSSL via -DWOLFSSL_USER_SETTINGS and by wolfMQTT via
 * -DWOLFMQTT_USER_SETTINGS. Must be reachable on the include path (Core/Inc).
 *
 * Verified against wolfSSL v5.9.2-stable and wolfMQTT v1.21.0.
 ******************************************************************************/

#ifndef WOLFSSL_USER_SETTINGS_H
#define WOLFSSL_USER_SETTINGS_H

#ifdef __cplusplus
extern "C" {
#endif

/* Standard time types, so wolfSSL shares newlib's time_t / struct tm instead
 * of declaring its own (which would collide with <time.h> in any translation
 * unit that includes both). See the TIME section below. */
#include <time.h>

/*=============================================================================
 * HARDWARE REALITY -- STM32F411CEU6
 *
 * This part has NO CRYP (AES), NO HASH, and NO RNG peripheral. The only
 * crypto-adjacent block is CRC. Verified against stm32f411xe.h: CRYP_BASE,
 * HASH_BASE and RNG_BASE are simply not defined.
 *
 * Defining WOLFSSL_STM32F4 alone would auto-enable STM32_RNG, STM32_CRYPTO,
 * STM32_HASH and STM32_HMAC (settings.h ~line 2280), all of which reference
 * hardware that does not exist here. The four NO_STM32_* defines below are
 * therefore mandatory, not optional. Do not remove them.
 *
 * Consequences:
 *   - all symmetric crypto is software (fine: payloads here are < 1 KB)
 *   - the RNG seed MUST come from a custom entropy source (see ENTROPY)
 *===========================================================================*/
#define WOLFSSL_STM32F4
#define NO_STM32_RNG            /* no RNG peripheral on F411 */
#define NO_STM32_CRYPTO         /* no CRYP peripheral on F411 */
#define NO_STM32_HASH           /* no HASH peripheral on F411 */
#define NO_STM32_HMAC           /* no HASH peripheral on F411 */
/* WOLFSSL_STM32_CUBEMX is deliberately NOT defined: it exists to wire wolfSSL
 * into the CubeMX hardware crypto HAL, which this part cannot provide. */

/*=============================================================================
 * PLATFORM / RUNTIME
 *===========================================================================*/
#define NO_FILESYSTEM           /* certs come from flash arrays, not files */
#define NO_WRITEV
#define NO_MAIN_DRIVER
#define NO_WOLFSSL_DIR
#define WOLFSSL_USER_IO         /* transport is the ESP-01 AT shim */
#define WOLFSSL_SMALL_STACK     /* keep FreeRTOS task frames bounded */
#define WOLFSSL_IGNORE_FILE_WARN

/* Exactly one task (espNetTask) ever touches wolfSSL, so the internal mutexes
 * are pure overhead. If that ownership rule is ever broken, remove this FIRST
 * -- the failure mode otherwise is silent memory corruption, not a build
 * error. See the ownership table in the design notes. */
#define SINGLE_THREADED

/*=============================================================================
 * MEMORY -- static pool, zero interaction with the FreeRTOS heap
 *
 * The FreeRTOS heap (configTOTAL_HEAP_SIZE) is ~98% consumed by existing tasks
 * and queues, so wolfSSL must never touch it. WOLFSSL_NO_MALLOC additionally
 * guarantees nothing escapes to newlib's malloc/_sbrk.
 *
 * NOTE: LARGE_STATIC_BUFFERS is deliberately NOT defined. Without it wolfSSL
 * grows its record buffers on demand out of our static pool rather than
 * reserving 16 KB statically inside every WOLFSSL object. The inbound record
 * ceiling is instead negotiated at runtime via wolfSSL_UseMaxFragment().
 *===========================================================================*/
#define WOLFSSL_STATIC_MEMORY
#define WOLFSSL_NO_MALLOC
#define HAVE_MAX_FRAGMENT       /* RFC 6066 -- caps inbound record size */

/*-----------------------------------------------------------------------------
 * STATIC POOL LAYOUT -- must be tuned to the pool size, not left at default
 *
 * The static allocator is a set of fixed-size block lists, and
 * wc_partition_static_memory() fills them LARGEST FIRST, repeating the whole
 * bucket list until no more blocks fit (wolfcrypt/src/memory.c:656). The
 * consequence is easy to miss: if the pool cannot hold one complete pass of
 * WOLFMEM_BUCKETS x WOLFMEM_DIST, the small buckets are never created at all.
 *
 * wolfSSL's defaults (64,128,256,512,1024,2432,3456,4544,16128 with dist
 * 49,10,6,14,5,6,9,1,1) need ~86 KB for one pass. Loading them into a 40 KB
 * pool produced exactly nine blocks -- one 16128, one 4544, five 3456, one
 * 2432, one 256 -- and zero 64/128/512/1024 blocks. Since wolfSSL_Malloc
 * falls upward to the next non-empty bucket (memory.c:1094), every ~150-byte
 * allocation then consumed a 3456-byte block, and wolfSSL_new() failed with
 * ~35 KB of the pool still unallocated. The failure looks like exhaustion but
 * is starvation: out of BLOCKS, not out of BYTES.
 *
 * The set below is sized from the structures this build actually allocates,
 * measured with sizeof() against these settings:
 *
 *      WOLFSSL         1004 B   -> needs a 1024 bucket, has one
 *      DecodedCert     1636 B   -> 1792
 *      Suites           434 B   -> 512
 *      Keys             284 B   -> 512
 *      WOLFSSL_CTX      144 B   -> 256
 *      TLS record      ~4.1 KB  -> 5120 (max fragment is negotiated to 4096)
 *      worst-case record 16 KB  -> 16640, one only, in case a server ignores
 *                                  the max_fragment_length extension
 *
 * One pass costs ~56 KB, which is why WOLFSSL_PORT_POOL_SIZE is 64 KB: the
 * remainder is spent by a second partial pass on more small blocks.
 *
 * If either list changes, the other must change with it, and WOLFMEM_DEF_BUCKETS
 * (9) must stay equal to the number of entries. Verify with the bucket table
 * that WOLFSSL_PORT_PoolDump() prints at startup -- a zero in the "total"
 * column for any bucket means the pool is too small for this layout.
 *---------------------------------------------------------------------------*/
/*-----------------------------------------------------------------------------
 * Sized from measurement, not estimate. Peak blocks per class, captured on
 * hardware during a full TLS 1.3 handshake + CONNECT + SUBSCRIBE against the
 * lab broker (TLS_POOL_PROFILE build, 2026-08-22):
 *
 *      size    peak used   allocated here
 *         64          17       27
 *        128           6       11
 *        256           5        9
 *        512           4        6
 *       1024           3        4
 *       1792           1        2
 *       2560           0        1
 *       5120           0        1
 *      16640           0        1
 *
 * Headroom is weighted towards the small classes because starvation falls
 * UPWARD: a missing 64 B block is served from a 128, which cascades into the
 * few large blocks that cannot be spared. Small blocks are cheap insurance;
 * large ones are not.
 *
 * The top three classes were never touched, but are kept at one block each:
 *   - 2560/5120 cover a certificate chain longer than the lab's two-cert one.
 *   - 16640 is the fallback for a server that ignores the max_fragment_length
 *     extension we request (MT_MAX_FRAGMENT, 4 KB) and sends a full 16 KB
 *     record. wolfSSL would need one contiguous buffer that size, and without
 *     it the session dies mid-stream. 16 KB of RAM to remove a whole class of
 *     field failure is worth it; dropping it is only safe once some server
 *     other than mosquitto has been proven to honour the extension.
 *
 * Re-measure and revisit if the broker, its certificate chain, or
 * MT_MAX_FRAGMENT changes.
 *---------------------------------------------------------------------------*/
#define WOLFMEM_BUCKETS     64,128,256,512,1024,1792,2560,5120,16640
#define WOLFMEM_DIST        27, 11,  9,  6,   4,   2,   1,   1,    1

/*=============================================================================
 * PROTOCOL -- TLS 1.2 + 1.3, nothing older
 *===========================================================================*/
#define WOLFSSL_TLS13
#define NO_OLD_TLS              /* no SSLv3 / TLS 1.0 / 1.1 */
#define HAVE_TLS_EXTENSIONS
#define HAVE_SUPPORTED_CURVES
#define HAVE_SNI                /* required by most hosted brokers */
#define HAVE_EXTENDED_MASTER
#define HAVE_ENCRYPT_THEN_MAC

/*=============================================================================
 * ASYMMETRIC -- ECDHE P-256 key exchange, RSA-2048 + ECDSA P-256 signatures
 *
 * RSA is enabled because the production trust anchor requires it. The staging
 * CA handed over on 2026-10-01 (CN=silicon-mind-NPS-SRV-CA, a Windows AD CS
 * root) is RSA-2048 / sha256WithRSAEncryption, so the signature on the broker's
 * certificate is RSA whatever key the leaf itself carries. An ECDSA leaf under
 * that CA would not have helped; verifying the chain at all needs RSA.
 *
 * This replaces the earlier ECC-only build. The note that used to sit here
 * estimated "+8 KB flash and +4 KB pool" for the change -- see the RSA block
 * below for why the pool half of that estimate was wrong.
 *
 * Key exchange stays ECDHE P-256: RSA here is signature verification only, so
 * the cost is code size rather than handshake time. RSA public-key verify is in
 * fact cheaper than ECDSA verify, so the measured 708 ms handshake should not
 * regress.
 *===========================================================================*/
/* ECC_USER_CURVES switches curve selection to opt-in: every HAVE_ECCnnn is
 * off unless named, EXCEPT 256 which is on by default and would have to be
 * turned off with NO_ECC256. So this block yields P-256 and nothing else --
 * there is deliberately no list of NO_ECC192/224/384/521 here, those macros
 * do not exist (see the curve table in wolfcrypt/src/ecc.c ~line 176). */
#define HAVE_ECC
#define ECC_USER_CURVES
#define ECC_TIMING_RESISTANT
#define HAVE_ECC_SIGN
#define HAVE_ECC_VERIFY
#define HAVE_ECC_DHE

/*-----------------------------------------------------------------------------
 * RSA -- verification of the broker certificate chain
 *
 * WC_RSA_PSS is mandatory, not optional: TLS 1.3 requires RSASSA-PSS for the
 * server's CertificateVerify signature (RFC 8446 s4.2.3). The chain signatures
 * themselves are PKCS#1 v1.5, which is always available. Without PSS the
 * handshake fails after the certificate has already verified, which is a
 * confusing place to land.
 *
 * SP_INT_BITS below is the define that actually governs the memory cost.
 *---------------------------------------------------------------------------*/
#define WOLFSSL_HAVE_SP_RSA
#define WC_RSA_PSS

/* Verify only -- this client never performs an RSA private-key operation.
 * There is no client certificate and TLS 1.3 key exchange is ECDHE, so the only
 * RSA work is checking signatures with the broker's PUBLIC key. Removes the
 * private-key code (~26 KB of flash) and satisfies the settings.h:4287 harden
 * check without WC_RSA_BLINDING, since blinding protects private-key operations
 * and none exist.
 *
 * These were briefly reverted on 2026-10-06 in the belief that they caused the
 * BAD_FUNC_ARG (-173) seen on hardware. They did not -- see WOLFSSL_DYN_CERT
 * below for the real cause, confirmed by reproducing the failure on a host
 * build of this exact configuration and testing the fix both ways. */
#define WOLFSSL_RSA_VERIFY_ONLY
#define WOLFSSL_RSA_PUBLIC_ONLY

/* 3072-bit RSA is unusable here regardless: SP_INT_BITS is pinned to 2048
 * below, which caps RSA_MAX_SIZE at 2048. This drops the dead sp_3072_* code,
 * and is required for the verify-only build to link on the generic C path. */
#define WOLFSSL_SP_NO_3072

#define NO_DH
#define NO_DSA
#define NO_PSK

/*=============================================================================
 * BIGNUM MATH -- SP with Cortex-M assembly
 *
 * WOLFSSL_SP_ARM_CORTEX_M_ASM selects wolfcrypt/src/sp_cortexm.c and implies
 * WOLFSSL_SP_ASM (sp_int.h ~line 195). This is the single most important
 * performance define in this file: it is the difference between a ~2 s and a
 * ~15 s P-256 handshake on an 84 MHz M4.
 *
 * WOLFSSL_SP_SMALL is deliberately NOT defined -- we have ~460 KB of spare
 * flash and would rather spend it on the fast windowed ECC path.
 *
 * WOLFSSL_ARM_ARCH_7M is NOT set: Cortex-M4 reports __ARM_ARCH_7EM__, so the
 * UMAAL instruction is available and used. Correct for this part.
 *===========================================================================*/
#define WOLFSSL_SP_MATH_ALL
#define WOLFSSL_HAVE_SP_ECC
#define WOLFSSL_SP_ARM_CORTEX_M_ASM

/*-----------------------------------------------------------------------------
 * BIGNUM WIDTH -- the single most expensive consequence of enabling RSA
 *
 * sp_int is a FIXED-SIZE type: one width is chosen at compile time and every
 * bignum in the build is that size, ECC's included. sp_int.h:446-503 derives it
 * from which algorithms are compiled in, and adding WOLFSSL_HAVE_SP_RSA moves
 * the selection from the SP-ECC branch (sp_int.h:482, SP_INT_BITS 521, P-521
 * being the largest curve) to the SP-RSA branch (sp_int.h:499).
 *
 * That branch reads:
 *     #elif !defined(WOLFSSL_SP_NO_3072) || defined(WOLFSSL_SP_MATH_ALL)
 *         #define SP_INT_BITS 3072
 * and WOLFSSL_SP_MATH_ALL is defined above, so the OR is true no matter what
 * WOLFSSL_SP_NO_3072 says -- the default lands on 3072 and cannot be lowered by
 * turning 3072 support off. Pinning it here is the only way out, and sp_int.h
 * guards the whole block with #ifndef SP_INT_BITS, so this wins.
 *
 * What it buys, with SP_WORD_SIZE 32 and
 * SP_INT_DIGITS = ((SP_INT_BITS + 31) / 32) * 2 + 1:
 *
 *      SP_INT_BITS   digits   bytes per sp_int
 *             521       35    ~152    <- the old ECC-only build
 *            2048      129    ~528    <- pinned here
 *            3072      193    ~784    <- the default, unused capacity
 *
 * So this reclaims roughly a third of the increase, on every allocation the
 * handshake makes. It also sets RSA_MAX_SIZE, which rsa.h:144 derives as
 * WC_BITS_FULL_BYTES(SP_INT_BITS) -- that macro returns BITS, so RSA_MAX_SIZE
 * becomes exactly 2048.
 *
 * CONSEQUENCE WORTH KNOWING: an RSA key larger than 2048 bits is then rejected
 * outright. Their CA is RSA-2048 and AD CS templates commonly issue 2048, so
 * this fits -- but if the broker is ever reissued under a 4096-bit root, raise
 * this to 4096 and RE-MEASURE THE POOL, because every bucket grows again.
 *---------------------------------------------------------------------------*/
#define SP_INT_BITS 2048

/*=============================================================================
 * SYMMETRIC / HASH
 *
 * AES-GCM only (AEAD). SHA-1 is left enabled as cheap interop insurance for
 * signature_algorithms negotiation -- it is a hash here, never a signature
 * scheme, and costs ~3 KB.
 *===========================================================================*/
#define HAVE_AESGCM
#define GCM_SMALL               /* 256 B table instead of 4 KB */
#define WOLFSSL_AES_128
#define WOLFSSL_AES_256
#define NO_AES_192
#define HAVE_HKDF               /* required by TLS 1.3 */
#define WOLFSSL_SHA256
#define WOLFSSL_SHA384          /* TLS 1.3 AES-256 suites */
#define WOLFSSL_SHA512          /* dependency of SHA-384 */

#define NO_MD4
#define NO_MD5
#define NO_DES3
#define NO_RC4
#define NO_PWDBASED
#define NO_PKCS12
#define NO_PKCS7
#define WOLFSSL_NO_SHAKE128
#define WOLFSSL_NO_SHAKE256

/*=============================================================================
 * CERTIFICATES
 *===========================================================================*/
#define WOLFSSL_ASN_TEMPLATE
#define WOLFSSL_NO_ASN_STRICT   /* tolerate minor encoding quirks in the chain */

/* MANDATORY with WOLFSSL_NO_MALLOC + an RSA trust anchor. Do not remove.
 *
 * When a CA is loaded, asn.c (ParseCert, ~line 22471) copies its RSA public key
 * into the new signer only under
 *
 *     #if (!defined(WOLFSSL_NO_MALLOC) && !defined(NO_WOLFSSL_CM_VERIFY)) ||  *         defined(WOLFSSL_DYN_CERT)
 *         -- "cert->publicKey not stored as copy if WOLFSSL_NO_MALLOC defined"
 *
 * Without it the signer is created with publicKey == NULL. The CA still loads
 * and is still "found" when the broker's chain arrives, but ConfirmSignature()
 * then rejects its arguments (key == NULL) with BAD_FUNC_ARG (-173) before
 * doing any RSA work. On hardware that surfaced as:
 *
 *   - leaf + root chain : "verify failed at depth 1: Bad function argument"
 *   - leaf-only chain   : the same -173, but raised where the verify callback
 *                         is not invoked, so the device closed the socket with
 *                         no alert and no reason logged
 *
 * ECC keys are stored by a different, unguarded path, which is why the earlier
 * ECDSA lab CA never hit this -- the problem only exists for RSA anchors.
 *
 * The name is misleading here: under WOLFSSL_STATIC_MEMORY every XMALLOC lands
 * in our static pool, so this does NOT reintroduce newlib malloc. Cost is one
 * small persistent pool allocation per loaded CA (its public key and CN). */
#define WOLFSSL_DYN_CERT

/* Both identity forms are supported, because both are in use: staging and
 * production reach the broker by DNS name (vmc.silicon-mind.com), while the lab
 * rig is still an IP literal (192.168.137.1) and remains the only place the
 * negative tests can run.
 *
 * WOLFSSL_IP_ALT_NAME is what keeps the IP half working. Without it asn.c never
 * builds altName->ipString and the iPAddress branch of CheckForAltNames
 * (src/internal.c ~13720) is compiled out, so an IP-SAN certificate can only
 * ever fail to match. The DNS half needs nothing extra.
 *
 * NOTE the two matching APIs are not interchangeable:
 *   wolfSSL_check_ip_address()   -- iPAddress SANs only
 *   wolfSSL_check_domain_name()  -- dNSName SANs only; calls CheckForAltNames
 *                                   with isIP=0, skipping every ASN_IP_TYPE
 *                                   entry
 * Passing an IP literal to the domain API fails with DOMAIN_NAME_MISMATCH even
 * when the SAN is present and correct, and the reverse fails just as quietly.
 * MQTT_TRANSPORT_TlsCb() therefore selects between them at run time from the
 * shape of the address; see host_is_ipv4_literal() in mqtt_transport.c.
 *
 * IPv6 literals are unmatchable in this build either way: MatchIPv6() is gated
 * on !WOLFSSL_USER_IO (internal.c:13419) because it needs XINET_PTON from a
 * sockets stack we do not have. IPv4 and DNS names are unaffected. */
#define WOLFSSL_IP_ALT_NAME

/*=============================================================================
 * ENTROPY -- mandatory, no RNG peripheral exists
 *
 * The seed hook is implemented in Core/Src/wolfssl_port.c and combines ADC LSB
 * noise, LSI/HSE oscillator jitter, the 96-bit device UID and a persistent
 * boot counter, hashed into the Hash-DRBG.
 *
 * Contract (wolfcrypt/src/random.c ~line 3818):
 *     int stm32_entropy_seed(byte* output, word32 sz);   0 == success
 *
 * A weak seed here silently destroys the security of every session while
 * leaving all functional tests green. The raw pool must be validated
 * statistically before this ships -- see the L4 milestone.
 *===========================================================================*/
#define HAVE_HASHDRBG
#define NO_DEV_RANDOM
#define CUSTOM_RAND_GENERATE_SEED stm32_entropy_seed
extern int stm32_entropy_seed(unsigned char* output, unsigned int sz);

/*=============================================================================
 * TIME -- mandatory, no battery-backed RTC in use
 *
 * TIME_OVERRIDES (rather than USER_TIME) is used together with
 * HAVE_TIME_T_TYPE / HAVE_TM_TYPE so that wolfSSL uses newlib's time_t and
 * struct tm and does NOT declare its own global gmtime(). That keeps wolfSSL
 * headers safe to include alongside <time.h>.
 *
 * Implemented in Core/Src/wolfssl_port.c:
 *     time_t     XTIME(time_t* timer);
 *     struct tm* XGMTIME(const time_t* timer, struct tm* tmp);
 *
 * X.509 validity checking is only as good as this clock. Production must feed
 * it from SNTP over AT commands; the lab build uses a compile-time epoch.
 *===========================================================================*/
#define TIME_OVERRIDES
#define HAVE_TIME_T_TYPE
#define HAVE_TM_TYPE
extern time_t     XTIME(time_t* timer);
extern struct tm* XGMTIME(const time_t* timer, struct tm* tmp);

/*=============================================================================
 * DIAGNOSTICS
 *
 * Error strings cost ~8 KB of abundant flash and turn "handshake failed" into
 * an actionable message. Keep them until the design is stable.
 * DEBUG_WOLFSSL is opt-in per build configuration, not set here.
 *===========================================================================*/
/* #define NO_ERROR_STRINGS */
/* #define DEBUG_WOLFSSL */

/*=============================================================================
 * FEATURES EXPLICITLY OFF
 *===========================================================================*/
#define NO_WOLFSSL_SERVER       /* client only */
#define NO_SESSION_CACHE        /* single long-lived connection */
#define WOLFSSL_NO_SOCK         /* no BSD sockets on this target */
#define NO_CRL
#define NO_OCSP
#define WOLFSSL_NO_DTLS
/* NOTE: do NOT add NO_WOLFSSL_MEMORY here. It bypasses wolfSSL's memory
 * abstraction and routes XMALLOC straight to newlib malloc, which is exactly
 * what WOLFSSL_STATIC_MEMORY above exists to prevent. */

/*=============================================================================
 * wolfMQTT
 *
 * MQTT 3.1.1 only. The broker and the existing hand-rolled client both speak
 * 3.1.1, and MQTT 5 properties would add per-packet RAM for no benefit here.
 *===========================================================================*/
#define ENABLE_MQTT_TLS
/* #define WOLFMQTT_V5 */

/*-----------------------------------------------------------------------------
 * Socket-level diagnostics -- bring-up only, remove for release
 *
 * wolfMQTT reduces every TLS fault to MQTT_CODE_ERROR_TLS_CONNECT (-6) and the
 * real reason is unreachable from our side: mqtt_socket.c:496 reads
 * wolfSSL_get_error() into a local, prints it only under this define, and then
 * MqttSocket_Disconnect() frees the WOLFSSL object -- before our own net
 * disconnect callback runs. So by the time stage_tls() sees the failure there
 * is nothing left to interrogate, which is why a handshake that dies after the
 * certificate verifies logs "-6" and nothing else.
 *
 * PRINTF defaults to newlib printf (mqtt_types.h:318), whose stdout is not
 * wired to a UART on this target, so the message would go nowhere. mqtt_types.h
 * guards it with #ifndef, hence the override below.
 *---------------------------------------------------------------------------*/
#define WOLFMQTT_DEBUG_SOCKET
extern void MQTT_DebugPrintf(const char *fmt, ...);
#define PRINTF(_f_, ...)  MQTT_DebugPrintf(("[MQ] " _f_ "\r\n"), ##__VA_ARGS__)

#ifdef __cplusplus
}
#endif

#endif /* WOLFSSL_USER_SETTINGS_H */
