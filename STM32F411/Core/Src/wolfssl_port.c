/*******************************************************************************
 * @file    wolfssl_port.c
 * @brief   Platform port layer for wolfSSL on the STM32F411CEU6
 *
 * @details
 * ENTROPY DESIGN
 * --------------
 * The STM32F411 has no RNG peripheral (verified: stm32f411xe.h defines no
 * RNG_BASE), so the TLS DRBG seed has to be built from physical noise that
 * this part can actually observe. Two independent sources are combined:
 *
 *   Source A -- LSI oscillator jitter.
 *     The LSI is a free-running RC oscillator (~32 kHz, wide tolerance) with
 *     genuine phase noise. TIM5 channel 4 can be internally routed to the LSI
 *     (TIM5_OR.TI4_RMP = 01), letting us input-capture the LSI period against
 *     the 84 MHz timer clock. The low bits of successive period measurements
 *     are dominated by oscillator jitter rather than by anything predictable.
 *     This is the stronger of the two sources.
 *
 *   Source B -- ADC quantisation and thermal noise.
 *     ADC1 samples the internal temperature sensor (ch 18) and VREFINT
 *     (ch 17) at the longest sampling time. The least-significant bits of a
 *     12-bit conversion of a slowly-varying analogue source are noise.
 *
 * Neither source alone should be trusted. They are combined, together with the
 * 96-bit device UID (for per-device domain separation -- it is identity, NOT
 * entropy) and the current tick, and run through SHA-256, which acts as the
 * entropy extractor. wolfSSL's Hash-DRBG then expands the result.
 *
 * WHY THERE IS NO FLASH-BACKED BOOT COUNTER
 * -----------------------------------------
 * An earlier design sketch called for a persistent counter to guarantee
 * boot-to-boot variation. It is deliberately omitted: the only user flash area
 * (FLASH_USER_START_ADDR, 0x08010000) is a single 64 KB sector that also holds
 * the WiFi credentials, so bumping a counter would mean erasing the sector and
 * destroying the credentials. The LSI source already varies freely across
 * boots because it is asynchronous to everything else, so the counter bought
 * little for a real risk of bricking provisioning.
 *
 * VALIDATION IS NOT OPTIONAL
 * --------------------------
 * A weak seed here silently destroys the security of every TLS session while
 * leaving every functional test green -- the handshake still succeeds, the
 * data still flows, and nothing looks wrong. Before this goes anywhere near a
 * product, dump >= 1 MB via WOLFSSL_PORT_RawEntropy() and run dieharder or
 * NIST SP 800-22 against it. That is milestone L4.
 *
 * @version 1.0
 ******************************************************************************/

/******************************************************************************
 *                                Includes                                    *
 ******************************************************************************/
#include "wolfssl_port.h"
#include "main.h"
#include "stm32f4xx_hal.h"

#include <wolfssl/wolfcrypt/settings.h>
#include <wolfssl/wolfcrypt/sha256.h>
#include <wolfssl/wolfcrypt/memory.h>

#include <string.h>

/******************************************************************************
 *                            Private Macros                                  *
 ******************************************************************************/

/* Compile-time epoch fallback. The pre-build step writes build_epoch.h; if it
 * has not run, fall back to a fixed date so the build never silently produces
 * a 1970 clock (which would make every certificate look "not yet valid" and
 * send you hunting in the wrong place). */
#if defined(__has_include)
#  if __has_include("build_epoch.h")
#    include "build_epoch.h"
#  endif
#endif
#ifndef TLS_BUILD_EPOCH
/* Deliberately in the past relative to any build, but NOT by much: X.509
 * validity is checked against this clock, so an epoch far behind real time
 * rejects any certificate issued since, with ASN_BEFORE_DATE_E. It was
 * 2026-01-01 and real time had moved nine months past it, which would have
 * failed the staging broker's certificate for a reason that looks nothing like
 * the cause. Bumped on 2026-10-01.
 *
 * This is a stopgap. Feed the clock from SNTP -- a fixed epoch means expiry is
 * not genuinely enforced, and it goes stale again by itself. */
#define TLS_BUILD_EPOCH  (1790812800L)   /* 2026-10-01 */
#endif

#define UID_WORD0_ADDR   (UID_BASE + 0x00U)
#define ENTROPY_BLOCK_SZ (32U)   /* SHA-256 output */

/* Guard against a dead noise source hanging the system forever. At ~31 us per
 * LSI period a capture should never take anywhere near this long. */
#define LSI_CAPTURE_TIMEOUT_MS  (50U)
#define ADC_CONVERT_TIMEOUT_MS  (10U)

/******************************************************************************
 *                          Private Variables                                 *
 ******************************************************************************/

/* wolfSSL static memory pool. 8-byte aligned because wolfSSL sub-allocates
 * structures with alignment requirements out of it. Lives in .bss, entirely
 * separate from both ucHeap (FreeRTOS) and the newlib _sbrk heap. */
static __attribute__((aligned(8))) uint8_t s_tls_pool[WOLFSSL_PORT_POOL_SIZE];
static WOLFSSL_HEAP_HINT *s_heap_hint = NULL;

static ADC_HandleTypeDef s_hadc1;
static bool s_port_ready = false;

/** Peak pool usage in bytes across every WOLFSSL_PORT_PoolSample() call. */
static uint32_t s_pool_peak = 0U;

/** Peak blocks taken from each size class, across every sample.
 *  Bytes are the wrong unit for sizing this allocator -- it fails when one
 *  class runs out of blocks, not when the pool runs out of bytes. These are the
 *  numbers WOLFMEM_DIST has to be derived from. */
static uint32_t s_pool_peak_blk[WOLFSSL_PORT_POOL_BUCKETS];

/** Bucket geometry captured once at init, when every block is still free.
 *  wolfSSL exposes the FREE count per bucket but never the total, so the only
 *  way to know occupancy later is to record the totals while they are known. */
static uint32_t s_pool_bsz[WOLFSSL_PORT_POOL_BUCKETS];
static uint32_t s_pool_total[WOLFSSL_PORT_POOL_BUCKETS];

/* Software clock */
static time_t   s_epoch_base   = (time_t)TLS_BUILD_EPOCH;
static time_t   s_seconds      = 0;      /* monotonic seconds since base */
static uint32_t s_last_tick    = 0;
static bool     s_time_synced  = false;

/******************************************************************************
 *                         Private Prototypes                                 *
 ******************************************************************************/
static wolfssl_port_status_t lsi_capture_init(void);
static wolfssl_port_status_t adc_init(void);
static bool     lsi_capture_next(uint32_t *out);
static bool     adc_sample_next(uint16_t *out);
static bool     entropy_bit(uint8_t *bit_out);

/******************************************************************************
 *                          Public Functions                                  *
 ******************************************************************************/

wolfssl_port_status_t WOLFSSL_PORT_Init(void)
{
    wolfssl_port_status_t st;

    /* Idempotent: the self-test harness and the TLS client both need the port
     * up and neither should have to know whether the other ran. Re-running
     * wc_LoadStaticMemory over a pool that already holds live allocations
     * would silently orphan them. */
    if (s_port_ready) {
        return WOLFSSL_PORT_OK;
    }

    s_last_tick = HAL_GetTick();

    st = lsi_capture_init();
    if (st != WOLFSSL_PORT_OK) {
        return st;
    }

    st = adc_init();
    if (st != WOLFSSL_PORT_OK) {
        return st;
    }

    /* Hand the static pool to wolfSSL. The 0 flag selects the default bucket
     * layout; 1 is the maximum concurrent allocation list count, which is all
     * we need because exactly one task ever owns a TLS session. */
    if (wc_LoadStaticMemory(&s_heap_hint, s_tls_pool, sizeof(s_tls_pool),
                            WOLFMEM_GENERAL, 1) != 0) {
        return WOLFSSL_PORT_ERR_POOL;
    }

    /* Installing the hint globally means even wolfSSL-internal allocations
     * that pass a NULL heap land in our pool. Combined with WOLFSSL_NO_MALLOC
     * in user_settings.h this makes it structurally impossible for wolfSSL to
     * reach newlib malloc and collide with the FreeRTOS heap. */
    (void)wolfSSL_SetGlobalHeapHint(s_heap_hint);

#if defined(WOLFSSL_STATIC_MEMORY) && !defined(WOLFSSL_STATIC_MEMORY_LEAN)
    /* Snapshot the layout now, while nothing has been allocated and the free
     * count per bucket therefore equals the total. This has to happen here:
     * once the first allocation lands the totals are unrecoverable. */
    {
        WOLFSSL_MEM_STATS stats;
        uint32_t          i;

        if (wolfSSL_GetMemStats(s_heap_hint->memory, &stats) == 1) {
            for (i = 0U; i < WOLFSSL_PORT_POOL_BUCKETS; i++) {
                s_pool_bsz[i]   = (uint32_t)stats.blockSz[i];
                s_pool_total[i] = (uint32_t)stats.avaBlock[i];
            }
        }
    }
#endif

    s_port_ready = true;
    return WOLFSSL_PORT_OK;
}

void* WOLFSSL_PORT_HeapHint(void)
{
    return (void*)s_heap_hint;
}

uint32_t WOLFSSL_PORT_PoolSample(void)
{
#if defined(WOLFSSL_STATIC_MEMORY) && !defined(WOLFSSL_STATIC_MEMORY_LEAN)
    WOLFSSL_MEM_STATS stats;
    uint32_t          in_use = 0U;
    uint32_t          i;

    if ((s_heap_hint == NULL) || (s_heap_hint->memory == NULL)) {
        return 0U;
    }
    if (wolfSSL_GetMemStats(s_heap_hint->memory, &stats) != 1) {
        return 0U;
    }

    /* Occupancy x block size. wolfSSL_GetMemStats fills blockSz[] and
     * avaBlock[] but leaves usedBlock[] zeroed (memory.c:939-965), so "used"
     * has to come from the totals captured at init. */
    for (i = 0U; i < WOLFSSL_PORT_POOL_BUCKETS; i++) {
        uint32_t ava = (uint32_t)stats.avaBlock[i];
        if (s_pool_total[i] > ava) {
            uint32_t used = s_pool_total[i] - ava;

            in_use += used * s_pool_bsz[i];

            if (used > s_pool_peak_blk[i]) {
                s_pool_peak_blk[i] = used;
            }
        }
    }

    if (in_use > s_pool_peak) {
        s_pool_peak = in_use;
    }
    return in_use;
#else
    return 0U;
#endif
}

bool WOLFSSL_PORT_PoolBucket(uint32_t idx, uint32_t *block_sz,
                             uint32_t *total, uint32_t *avail)
{
#if defined(WOLFSSL_STATIC_MEMORY) && !defined(WOLFSSL_STATIC_MEMORY_LEAN)
    WOLFSSL_MEM_STATS stats;

    if ((idx >= WOLFSSL_PORT_POOL_BUCKETS) || (s_heap_hint == NULL) ||
        (s_heap_hint->memory == NULL)) {
        return false;
    }
    if (wolfSSL_GetMemStats(s_heap_hint->memory, &stats) != 1) {
        return false;
    }

    if (block_sz != NULL) {
        *block_sz = s_pool_bsz[idx];
    }
    if (total != NULL) {
        *total = s_pool_total[idx];
    }
    if (avail != NULL) {
        *avail = (uint32_t)stats.avaBlock[idx];
    }
    return true;
#else
    (void)idx; (void)block_sz; (void)total; (void)avail;
    return false;
#endif
}

uint32_t WOLFSSL_PORT_PoolHighWater(void)
{
    (void)WOLFSSL_PORT_PoolSample();
    return s_pool_peak;
}

uint32_t WOLFSSL_PORT_PoolPeakBlocks(uint32_t idx)
{
    if (idx >= WOLFSSL_PORT_POOL_BUCKETS) {
        return 0U;
    }
    return s_pool_peak_blk[idx];
}

void WOLFSSL_PORT_PoolCounts(uint32_t *allocs, uint32_t *frees)
{
#if defined(WOLFSSL_STATIC_MEMORY) && !defined(WOLFSSL_STATIC_MEMORY_LEAN)
    if ((s_heap_hint != NULL) && (s_heap_hint->memory != NULL)) {
        if (allocs != NULL) {
            *allocs = (uint32_t)s_heap_hint->memory->alloc;
        }
        if (frees != NULL) {
            *frees = (uint32_t)s_heap_hint->memory->frAlc;
        }
        return;
    }
#endif
    if (allocs != NULL) {
        *allocs = 0U;
    }
    if (frees != NULL) {
        *frees = 0U;
    }
}

int stm32_entropy_seed(unsigned char* output, unsigned int sz)
{
    wc_Sha256 sha;
    uint8_t   block[ENTROPY_BLOCK_SZ];
    uint32_t  counter = 0U;
    unsigned int done = 0U;

    if ((output == NULL) || (sz == 0U)) {
        return -1;
    }
    if (!s_port_ready) {
        /* Refusing is the only safe answer. Returning a predictable seed here
         * would produce a TLS session that looks perfectly healthy and is
         * trivially breakable. */
        return -1;
    }

    while (done < sz) {
        uint32_t i;
        uint32_t tick;

        if (wc_InitSha256(&sha) != 0) {
            return -1;
        }

        /* Device identity: separates two units that boot identically. Not a
         * source of entropy in itself. */
        wc_Sha256Update(&sha, (const byte*)UID_WORD0_ADDR, 12);

        counter++;
        wc_Sha256Update(&sha, (const byte*)&counter, sizeof(counter));

        tick = HAL_GetTick();
        wc_Sha256Update(&sha, (const byte*)&tick, sizeof(tick));

        /* Source A: LSI jitter. Feed the whole capture value, not just the
         * low bit -- SHA-256 is a better extractor than any bit-picking we
         * would hand-roll here. */
        for (i = 0U; i < WOLFSSL_PORT_LSI_SAMPLES; i++) {
            uint32_t cap;
            if (!lsi_capture_next(&cap)) {
                (void)wc_Sha256Free(&sha);
                return -1;      /* source went silent -- fail closed */
            }
            wc_Sha256Update(&sha, (const byte*)&cap, sizeof(cap));
        }

        /* Source B: ADC noise. */
        for (i = 0U; i < WOLFSSL_PORT_ADC_SAMPLES; i++) {
            uint16_t s;
            if (!adc_sample_next(&s)) {
                (void)wc_Sha256Free(&sha);
                return -1;
            }
            wc_Sha256Update(&sha, (const byte*)&s, sizeof(s));
        }

        if (wc_Sha256Final(&sha, block) != 0) {
            (void)wc_Sha256Free(&sha);
            return -1;
        }
        (void)wc_Sha256Free(&sha);

        {
            unsigned int chunk = sz - done;
            if (chunk > ENTROPY_BLOCK_SZ) {
                chunk = ENTROPY_BLOCK_SZ;
            }
            memcpy(&output[done], block, chunk);
            done += chunk;
        }
    }

    /* Do not leave a copy of seed material on the stack. */
    memset(block, 0, sizeof(block));
    return 0;
}

wolfssl_port_status_t WOLFSSL_PORT_RawEntropy(uint8_t* output, uint32_t sz)
{
    uint32_t byte_idx;

    if ((output == NULL) || (sz == 0U)) {
        return WOLFSSL_PORT_ERR_ENTROPY;
    }
    if (!s_port_ready) {
        return WOLFSSL_PORT_ERR_ENTROPY;
    }

    for (byte_idx = 0U; byte_idx < sz; byte_idx++) {
        uint8_t acc = 0U;
        uint8_t n;

        for (n = 0U; n < 8U; n++) {
            uint8_t b;
            if (!entropy_bit(&b)) {
                return WOLFSSL_PORT_ERR_ENTROPY;
            }
            acc = (uint8_t)((acc << 1) | (b & 0x01U));
        }
        output[byte_idx] = acc;
    }

    return WOLFSSL_PORT_OK;
}

void WOLFSSL_PORT_SetUnixTime(time_t unix_seconds)
{
    s_epoch_base  = unix_seconds;
    s_seconds     = 0;
    s_last_tick   = HAL_GetTick();
    s_time_synced = true;
}

bool WOLFSSL_PORT_TimeIsSynced(void)
{
    return s_time_synced;
}

void WOLFSSL_PORT_TimeTick(void)
{
    uint32_t now   = HAL_GetTick();
    uint32_t delta = now - s_last_tick;      /* wrap-safe unsigned arithmetic */

    if (delta >= 1000U) {
        uint32_t whole = delta / 1000U;
        s_seconds   += (time_t)whole;
        s_last_tick += whole * 1000U;
    }
}

/* wolfSSL time hooks, wired up by TIME_OVERRIDES in user_settings.h. */
time_t XTIME(time_t* timer)
{
    time_t t;

    WOLFSSL_PORT_TimeTick();
    t = s_epoch_base + s_seconds;

    if (timer != NULL) {
        *timer = t;
    }
    return t;
}

struct tm* XGMTIME(const time_t* timer, struct tm* tmp)
{
    return gmtime_r(timer, tmp);
}

/******************************************************************************
 *                          Private Functions                                 *
 ******************************************************************************/

/**
 * @brief Route the LSI to TIM5 CH4 and start free-running input capture
 *
 * @details Programmed with direct register access rather than the HAL timer
 *          API on purpose: TIM4 is already owned by the HAL timebase, and an
 *          additional TIM_HandleTypeDef for a peripheral we only ever poll
 *          would add state without adding clarity. Every register write below
 *          maps 1:1 to a line in RM0383 section 13.
 */
static wolfssl_port_status_t lsi_capture_init(void)
{
    uint32_t tickstart;

    /* 1. Start the LSI RC oscillator. */
    RCC->CSR |= RCC_CSR_LSION;
    tickstart = HAL_GetTick();
    while ((RCC->CSR & RCC_CSR_LSIRDY) == 0U) {
        if ((HAL_GetTick() - tickstart) > 100U) {
            return WOLFSSL_PORT_ERR_LSI;
        }
    }

    /* 2. TIM5 clock on. TIM5 sits on APB1; because the APB1 prescaler is not
     *    1 (HCLK/2 = 42 MHz), the timer clock is doubled to 84 MHz. */
    __HAL_RCC_TIM5_CLK_ENABLE();

    /* 3. Free-running 32-bit up-counter at the full timer clock. */
    TIM5->PSC = 0U;
    TIM5->ARR = 0xFFFFFFFFU;
    TIM5->CR1 = 0U;

    /* 4. Internally connect CH4 to the LSI instead of the GPIO pin.
     *    TI4_RMP = 01 -> LSI. No pin is consumed. */
    TIM5->OR &= ~TIM_OR_TI4_RMP;
    TIM5->OR |= TIM_OR_TI4_RMP_0;

    /* 5. CH4 as input, mapped to TI4, capture every 8th edge. Sampling every
     *    8th LSI period rather than every one decorrelates successive
     *    measurements: adjacent periods of an RC oscillator share more
     *    low-frequency drift than we want to count as entropy. */
    TIM5->CCMR2 &= ~(TIM_CCMR2_CC4S | TIM_CCMR2_IC4PSC | TIM_CCMR2_IC4F);
    TIM5->CCMR2 |= TIM_CCMR2_CC4S_0;          /* CC4S = 01: IC4 on TI4       */
    TIM5->CCMR2 |= TIM_CCMR2_IC4PSC_0 | TIM_CCMR2_IC4PSC_1;  /* /8          */

    /* 6. Rising edge, capture enabled. */
    TIM5->CCER &= ~(TIM_CCER_CC4P | TIM_CCER_CC4NP);
    TIM5->CCER |= TIM_CCER_CC4E;

    /* 7. Run. */
    TIM5->CR1 |= TIM_CR1_CEN;

    return WOLFSSL_PORT_OK;
}

/**
 * @brief ADC1 on the internal temperature sensor and VREFINT
 * @details Longest sampling time (480 cycles) and a slow ADC clock
 *          (PCLK2/8 = 10.5 MHz) because we want the converter to settle and
 *          then show us its own noise floor, not to sample quickly.
 */
static wolfssl_port_status_t adc_init(void)
{
    ADC_ChannelConfTypeDef ch = {0};

    __HAL_RCC_ADC1_CLK_ENABLE();

    s_hadc1.Instance                   = ADC1;
    s_hadc1.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV8;
    s_hadc1.Init.Resolution            = ADC_RESOLUTION_12B;
    s_hadc1.Init.ScanConvMode          = DISABLE;
    s_hadc1.Init.ContinuousConvMode    = DISABLE;
    s_hadc1.Init.DiscontinuousConvMode = DISABLE;
    s_hadc1.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE;
    s_hadc1.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
    s_hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    s_hadc1.Init.NbrOfConversion       = 1;
    s_hadc1.Init.DMAContinuousRequests = DISABLE;
    s_hadc1.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;

    if (HAL_ADC_Init(&s_hadc1) != HAL_OK) {
        return WOLFSSL_PORT_ERR_ADC;
    }

    ch.Channel      = ADC_CHANNEL_TEMPSENSOR;
    ch.Rank         = 1;
    ch.SamplingTime = ADC_SAMPLETIME_480CYCLES;
    if (HAL_ADC_ConfigChannel(&s_hadc1, &ch) != HAL_OK) {
        return WOLFSSL_PORT_ERR_ADC;
    }

    return WOLFSSL_PORT_OK;
}

/**
 * @brief Fetch the next LSI period measurement
 * @param out Receives the raw capture register value
 * @return true on success, false if the capture timed out (source dead)
 */
static bool lsi_capture_next(uint32_t *out)
{
    uint32_t tickstart;

    /* Clear any stale capture flag so we measure a fresh edge. */
    TIM5->SR = ~TIM_SR_CC4IF;

    tickstart = HAL_GetTick();
    while ((TIM5->SR & TIM_SR_CC4IF) == 0U) {
        if ((HAL_GetTick() - tickstart) > LSI_CAPTURE_TIMEOUT_MS) {
            return false;
        }
    }

    *out = TIM5->CCR4;   /* reading CCR4 clears CC4IF */
    return true;
}

/**
 * @brief Fetch the next ADC conversion, alternating between the two channels
 * @param out Receives the raw 12-bit conversion result
 * @return true on success, false on conversion failure
 */
static bool adc_sample_next(uint16_t *out)
{
    static bool use_vrefint = false;
    ADC_ChannelConfTypeDef ch = {0};

    /* Alternate channels so the sample stream is not a single DC level: two
     * different internal sources exercise different parts of the converter. */
    ch.Channel      = use_vrefint ? ADC_CHANNEL_VREFINT : ADC_CHANNEL_TEMPSENSOR;
    ch.Rank         = 1;
    ch.SamplingTime = ADC_SAMPLETIME_480CYCLES;
    use_vrefint = !use_vrefint;

    if (HAL_ADC_ConfigChannel(&s_hadc1, &ch) != HAL_OK) {
        return false;
    }
    if (HAL_ADC_Start(&s_hadc1) != HAL_OK) {
        return false;
    }
    if (HAL_ADC_PollForConversion(&s_hadc1, ADC_CONVERT_TIMEOUT_MS) != HAL_OK) {
        (void)HAL_ADC_Stop(&s_hadc1);
        return false;
    }

    *out = (uint16_t)HAL_ADC_GetValue(&s_hadc1);
    (void)HAL_ADC_Stop(&s_hadc1);
    return true;
}

/**
 * @brief Produce one debiased raw entropy bit
 *
 * @details Von Neumann extractor: take raw bits in pairs, emit 0 for "01" and
 *          1 for "10", discard "00" and "11". This removes any fixed bias in
 *          the source at the cost of throughput (~25% yield), and it is what
 *          makes the WOLFSSL_PORT_RawEntropy() output meaningful to feed to a
 *          randomness test suite.
 *
 *          Raw bits alternate between the two physical sources so that a
 *          failure of either one shows up in the statistics rather than being
 *          masked by the other.
 */
static bool entropy_bit(uint8_t *bit_out)
{
    static bool use_adc = false;
    uint32_t attempts = 0U;

    /* Bound the loop: a stuck source would otherwise spin forever discarding
     * "00" pairs. */
    while (attempts < 512U) {
        uint8_t a, b;
        uint8_t pair[2];
        uint8_t k;

        for (k = 0U; k < 2U; k++) {
            if (use_adc) {
                uint16_t s;
                if (!adc_sample_next(&s)) {
                    return false;
                }
                pair[k] = (uint8_t)(s & 0x01U);
            }
            else {
                uint32_t c;
                if (!lsi_capture_next(&c)) {
                    return false;
                }
                pair[k] = (uint8_t)(c & 0x01U);
            }
        }
        use_adc = !use_adc;

        a = pair[0];
        b = pair[1];
        attempts++;

        if (a != b) {
            *bit_out = a;      /* "10" -> 1, "01" -> 0 */
            return true;
        }
        /* a == b: discard and retry */
    }

    return false;
}
