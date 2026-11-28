/*******************************************************************************
 * @file    wolfssl_port.h
 * @brief   Platform port layer for wolfSSL on the STM32F411CEU6
 *
 * @details
 * Supplies the three things wolfSSL cannot get from this part by itself:
 *
 *   1. ENTROPY -- the F411 has no RNG peripheral, so the DRBG seed is built
 *      from two independent physical noise sources (LSI oscillator jitter and
 *      ADC quantisation noise) plus the device UID.
 *   2. TIME    -- there is no battery-backed RTC in use, so X.509 validity
 *      checking needs a clock supplied by the application.
 *   3. MEMORY  -- a static pool that keeps wolfSSL entirely off both the
 *      FreeRTOS heap and newlib's malloc.
 *
 * @version 1.0
 ******************************************************************************/

#ifndef WOLFSSL_PORT_H_
#define WOLFSSL_PORT_H_

#include <stdint.h>
#include <stdbool.h>
#include <time.h>

/******************************************************************************
 *                             Module Config                                  *
 ******************************************************************************/

/* Size of the wolfSSL static memory pool.
 *
 * This is NOT a free choice: it must hold at least one complete pass of the
 * WOLFMEM_BUCKETS/WOLFMEM_DIST layout in user_settings.h, or the small buckets
 * never get created and the allocator starves while most of the pool sits
 * unused.
 *
 * The measured layout (see user_settings.h) costs 40512 B of blocks across 62
 * blocks. Adding wolfSSL's per-block header and the alignment lost while
 * wc_partition_static_memory carves largest-first puts one pass at roughly
 * 42 KB, so 48 KB leaves margin without leaving 16 KB idle as the previous
 * 64 KB did.
 *
 * Shrinking this without also shrinking the bucket layout will silently
 * reintroduce that failure. Tune BOTH together, and confirm on hardware that
 * every bucket still reports a non-zero total in WOLFSSL_PORT_PoolDump() --
 * a zero there is the signature of a pool one pass short. */
#ifndef WOLFSSL_PORT_POOL_SIZE
#define WOLFSSL_PORT_POOL_SIZE      (48U * 1024U)
#endif

/* Number of block-size classes in the pool. Must match WOLFMEM_MAX_BUCKETS,
 * which defaults to WOLFMEM_DEF_BUCKETS (9). */
#define WOLFSSL_PORT_POOL_BUCKETS   9U

/* Raw samples drawn from each noise source per 32-byte seed block. */
#ifndef WOLFSSL_PORT_LSI_SAMPLES
#define WOLFSSL_PORT_LSI_SAMPLES    (256U)
#endif
#ifndef WOLFSSL_PORT_ADC_SAMPLES
#define WOLFSSL_PORT_ADC_SAMPLES    (256U)
#endif

/******************************************************************************
 *                          Type Definitions                                  *
 ******************************************************************************/

typedef enum {
    WOLFSSL_PORT_OK = 0,
    WOLFSSL_PORT_ERR_LSI,           /* LSI failed to start */
    WOLFSSL_PORT_ERR_ADC,           /* ADC init or conversion failed */
    WOLFSSL_PORT_ERR_POOL,          /* static memory pool rejected */
    WOLFSSL_PORT_ERR_ENTROPY        /* a noise source went silent */
} wolfssl_port_status_t;

/******************************************************************************
 *                        Function Declarations                               *
 ******************************************************************************/

/**
 * @brief Bring up the entropy hardware and the wolfSSL static memory pool
 * @return WOLFSSL_PORT_OK on success
 * @note Must be called before wolfCrypt_Init() and before any TLS use.
 *       Safe to call before the FreeRTOS scheduler starts.
 */
wolfssl_port_status_t WOLFSSL_PORT_Init(void);

/**
 * @brief Heap hint for the wolfSSL static memory pool
 * @return Opaque hint to pass as the 'heap' argument to wolfCrypt/wolfSSL APIs
 * @note Also installed as wolfSSL's global heap hint by WOLFSSL_PORT_Init(),
 *       so calls that pass NULL still land in the pool rather than in malloc.
 */
void* WOLFSSL_PORT_HeapHint(void);

/**
 * @brief Bytes currently allocated out of the static pool
 * @return Live usage, or 0 if statistics are unavailable
 * @note Also updates the high-water mark, so calling this at interesting
 *       moments (mid-handshake, after a publish) is what makes
 *       WOLFSSL_PORT_PoolHighWater() meaningful. wolfSSL offers no allocation
 *       hook, so the peak can only be sampled, never observed continuously.
 *
 * @warning Do NOT reimplement this using WOLFSSL_HEAP.inUse. wolfSSL 5.9.2
 *       decrements that field on every free (memory.c:1290) but only ever
 *       increments it in realloc (memory.c:1424), so it counts down from zero
 *       and wraps. Usage here is derived from block occupancy instead, which
 *       is also the number that actually matters -- this allocator fails by
 *       running out of blocks in a size class long before it runs out of
 *       bytes.
 */
uint32_t WOLFSSL_PORT_PoolSample(void);

/**
 * @brief Read one bucket's occupancy
 * @param idx      Bucket index, 0 .. WOLFSSL_PORT_POOL_BUCKETS-1
 * @param block_sz Out: bytes per block in this class (may be NULL)
 * @param total    Out: blocks created at init (may be NULL)
 * @param avail    Out: blocks currently free (may be NULL)
 * @return false if idx is out of range or the pool is not loaded
 * @note A total of 0 for any class means the pool was too small to build the
 *       configured layout -- see the note in user_settings.h. That is the
 *       single most useful thing to look at when an allocation fails with the
 *       pool apparently half empty.
 */
bool WOLFSSL_PORT_PoolBucket(uint32_t idx, uint32_t *block_sz,
                             uint32_t *total, uint32_t *avail);

/**
 * @brief Peak static-pool usage observed across all samples, in bytes
 * @return High-water mark, or 0 if statistics are unavailable
 * @note Takes a sample first, so a single call is never worse than
 *       WOLFSSL_PORT_PoolSample(). Use this to right-size
 *       WOLFSSL_PORT_POOL_SIZE from measurement.
 */
uint32_t WOLFSSL_PORT_PoolHighWater(void);

/**
 * @brief Peak blocks ever taken from one size class
 * @param idx Bucket index, 0 .. WOLFSSL_PORT_POOL_BUCKETS-1
 * @return Highest occupancy seen across every WOLFSSL_PORT_PoolSample() call,
 *         or 0 if idx is out of range
 * @note This, not WOLFSSL_PORT_PoolHighWater(), is what WOLFMEM_DIST must be
 *       derived from. The allocator fails by exhausting one size class while
 *       the pool still has plenty of bytes free, so a byte-based peak can look
 *       comfortable right up until a handshake fails.
 * @note Accuracy is bounded by the sampling rate -- a peak that exists only
 *       between two samples is invisible. Sample from the transport callbacks,
 *       which fire many times per handshake, and treat the result as a floor
 *       rather than an exact maximum.
 */
uint32_t WOLFSSL_PORT_PoolPeakBlocks(uint32_t idx);

/**
 * @brief Allocation and free counts for the static pool
 * @param allocs Out: total allocations since boot (may be NULL)
 * @param frees  Out: total frees since boot (may be NULL)
 * @note Equal counts after a session is closed means nothing leaked. This is
 *       the check that matters for a long-lived connection: the pool is never
 *       compacted, so a slow leak ends as a handshake failure days later.
 */
void WOLFSSL_PORT_PoolCounts(uint32_t *allocs, uint32_t *frees);

/**
 * @brief wolfSSL entropy hook -- wired up via CUSTOM_RAND_GENERATE_SEED
 * @param output Buffer to fill
 * @param sz     Number of bytes required
 * @return 0 on success, negative on failure
 * @warning Never call this expecting speed: gathering physical noise costs
 *          roughly 80 ms per 32-byte block.
 */
int stm32_entropy_seed(unsigned char* output, unsigned int sz);

/**
 * @brief Dump raw, un-whitened entropy bits for offline statistical testing
 * @param output Buffer to fill
 * @param sz     Number of bytes required
 * @return WOLFSSL_PORT_OK on success
 * @note Von Neumann debiased, NOT hashed -- this is deliberately the raw
 *       output of the physical sources so that dieharder / NIST SP 800-22 see
 *       what the hardware actually produces rather than what SHA-256 makes of
 *       it. Any hash would pass those tests even with a constant input.
 *       This is the artifact for the L4 milestone; it is not used by TLS.
 */
wolfssl_port_status_t WOLFSSL_PORT_RawEntropy(uint8_t* output, uint32_t sz);

/**
 * @brief Set wall-clock time, e.g. from SNTP over AT commands
 * @param unix_seconds Seconds since the Unix epoch, UTC
 */
void WOLFSSL_PORT_SetUnixTime(time_t unix_seconds);

/**
 * @brief Whether the clock has been set from a trusted external source
 * @return true if SetUnixTime() has been called, false if still on the
 *         compile-time epoch fallback
 * @note Certificate expiry checking is only meaningful when this is true.
 */
bool WOLFSSL_PORT_TimeIsSynced(void);

/**
 * @brief Advance the software clock; call periodically
 * @note HAL_GetTick() wraps every ~49.7 days. This must be called at least
 *       once per wrap period or time will silently stall. Register it with
 *       the periodic task manager.
 */
void WOLFSSL_PORT_TimeTick(void);

#endif /* WOLFSSL_PORT_H_ */
