/*
 * Half-band decimator cascade (hbdec.h). Stage s halves the rate:
 *
 *   y[k] = h0 * x[2c] + sum(odd d) h[d] * x[2c + d],  c = k - T/2 + 1
 *
 * with T taps on the odd samples. The kernels of s3_hb.S compute 8 outputs
 * at a time from the even and the odd samples as separate streams.
 *
 * Mode 2 shifts the input by +fs/4 first: z[n] = x[n] * j^n. In the first
 * stage this is free: j^(2c + d) = (-1)^c * (j or -j), so the odd taps of
 * the I output run on Q and those of the Q output on I, with signs in the
 * coefficient vectors.
 */
#include "hbdec.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_rom_crc.h"

typedef struct {
    const int16_t *e, *o, *coef;
    uint32_t blocks;
    int16_t *out;
    uint32_t shift;
} hb_job_t;
void s3_hb4(const hb_job_t *job);
void s3_hb8(const hb_job_t *job);
void s3_hb12(const hb_job_t *job);
void s3_hb16(const hb_job_t *job);
void s3_unzip16(const int16_t *src, int16_t *even, int16_t *odd, unsigned blocks);
void s3_unpack_eo(const uint32_t *src, int16_t *ie, int16_t *io, int16_t *qe, int16_t *qo, unsigned blocks);

#define STAGES_MAX 5u
#define HIST 16u /* samples of history in front of each stream */
/* The last stage sets the usable bandwidth: 16 taps keep 80 % of the output
 * rate free of aliases above -52 dB. A stage before it only has to protect
 * the part of its band that survives the later ones: 8 taps for the half,
 * 4 for the quarter or less. The cascade as a whole keeps the -52 dB. */
#define TAPS_MAX 16u
static const struct {
    uint32_t taps;
    float beta;
} plan[3] = {{16u, 5.0f}, {8u, 6.0f}, {4u, 4.0f}}; /* by stages that follow: 0, 1, more */

typedef struct {
    uint32_t taps;
    bool cross;                   /* mode 2, first stage: odd taps on the other channel */
    int16_t *coef_i, *coef_q;     /* (taps + 1) vectors each */
    int16_t *ei, *oi, *eq, *oq;   /* HIST + 8 * blocks samples */
    int16_t *yi, *yq;             /* 8 * blocks samples */
} stage_t;

static stage_t stage[STAGES_MAX];
static uint32_t stages, granule;
static uint32_t *carry;        /* ring words waiting for a full granule */
static uint32_t carry_n;

static void *alloc16(size_t bytes) {
    return heap_caps_aligned_alloc(16, bytes, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
}

static float bessel_i0(float x) {
    float s = 1.0f, t = 1.0f;
    for (int k = 1; k < 24; k++) {
        float q = x / (2.0f * (float)k);
        t *= q * q;
        s += t;
    }
    return s;
}

/* Kaiser-windowed half-band taps for the odd offsets d = T-1-2i, i < T, as
 * Q15 integers that sum to exactly one half. */
static void design(uint32_t T, float beta, int32_t *h) {
    float f[TAPS_MAX], sum = 0.0f;
    for (uint32_t i = 0; i < T; i++) {
        float d = (float)T - 1.0f - 2.0f * (float)i, r = d / (float)T;
        float x = 0.5f * (float)M_PI * d;
        f[i] = sinf(x) / x * bessel_i0(beta * sqrtf(1.0f - r * r));
        sum += f[i];
    }
    int32_t total = 0;
    for (uint32_t i = 0; i < T; i++) {
        h[i] = (int32_t)lrintf(16384.0f * f[i] / sum);
        total += h[i];
    }
    h[T / 2u] += 16384 - total;
}

static bool stage_init(stage_t *s, uint32_t T, float beta, bool rot, uint32_t blocks) {
    s->taps = T;
    s->cross = rot;
    s->coef_i = alloc16(16u * (T + 1u));
    s->coef_q = alloc16(16u * (T + 1u));
    s->ei = alloc16(2u * (HIST + 8u * blocks));
    s->oi = alloc16(2u * (HIST + 8u * blocks));
    s->eq = alloc16(2u * (HIST + 8u * blocks));
    s->oq = alloc16(2u * (HIST + 8u * blocks));
    s->yi = alloc16(16u * blocks);
    s->yq = alloc16(16u * blocks);
    if (!s->coef_i || !s->coef_q || !s->ei || !s->oi || !s->eq || !s->oq || !s->yi || !s->yq) return false;
    int32_t h[TAPS_MAX];
    design(T, beta, h);
    for (uint32_t i = 0; i <= T; i++)
        for (uint32_t k = 0; k < 8u; k++) {
            int32_t ci = i < T ? h[i] : 16384, cq = ci;
            if (rot) {
                /* I = s * (x_i / 2 - sum g * x_q), Q = s * (x_q / 2 + sum g * x_i):
                 * s = (-1)^k, g = h for d = 1 mod 4 and -h for d = 3 mod 4. */
                if (i < T) {
                    int32_t d = (int32_t)T - 1 - 2 * (int32_t)i;
                    int32_t g = (((d % 4) + 4) % 4) == 1 ? h[i] : -h[i];
                    ci = -g;
                    cq = g;
                }
                if (k & 1u) {
                    ci = -ci;
                    cq = -cq;
                }
            }
            s->coef_i[8u * i + k] = (int16_t)ci;
            s->coef_q[8u * i + k] = (int16_t)cq;
        }
    return true;
}

static void stage_free(stage_t *s) {
    free(s->coef_i);
    free(s->coef_q);
    free(s->ei);
    free(s->oi);
    free(s->eq);
    free(s->oq);
    free(s->yi);
    free(s->yq);
    memset(s, 0, sizeof(*s));
}

void hbdec_free(void) {
    for (uint32_t s = 0; s < STAGES_MAX; s++) stage_free(&stage[s]);
    free(carry);
    carry = NULL;
    stages = 0;
}

void hbdec_reset(void) {
    carry_n = 0;
    for (uint32_t s = 0; s < stages; s++) {
        memset(stage[s].ei, 0, 2u * HIST);
        memset(stage[s].oi, 0, 2u * HIST);
        memset(stage[s].eq, 0, 2u * HIST);
        memset(stage[s].oq, 0, 2u * HIST);
    }
}

bool hbdec_setup(unsigned log2d, bool rot) {
    hbdec_free();
    if (log2d < 1u || log2d > STAGES_MAX) return false;
    granule = 8u << log2d;
    const uint32_t pairs_max = HBDEC_MAX_PAIRS + granule;
    carry = alloc16(4u * (granule + 4u)); /* the unpack kernel reads one vector past the end */
    if (!carry) {
        hbdec_free();
        return false;
    }
    memset(carry, 0, 4u * (granule + 4u));
    for (uint32_t s = 0; s < log2d; s++) {
        const uint32_t after = log2d - 1u - s, kind = after > 2u ? 2u : after;
        if (!stage_init(&stage[s], plan[kind].taps, plan[kind].beta, rot && s == 0, (pairs_max >> s) / 16u)) {
            hbdec_free();
            return false;
        }
    }
    stages = log2d;
    hbdec_reset();
    return true;
}

IRAM_ATTR static void hb_run(uint32_t taps, const hb_job_t *job) {
    if (taps == 4u)
        s3_hb4(job);
    else if (taps == 8u)
        s3_hb8(job);
    else if (taps == 12u)
        s3_hb12(job);
    else
        s3_hb16(job);
}

IRAM_ATTR unsigned hbdec_run(const uint32_t *words, unsigned pairs, const int16_t **yi, const int16_t **yq) {
    stage_t *g = &stage[0];
    uint32_t n = 0; /* pairs unpacked into the first stage, a multiple of the granule */
    if (carry_n) {
        uint32_t take = granule - carry_n;
        if (take > pairs) take = pairs;
        memcpy(carry + carry_n, words, 4u * take);
        carry_n += take;
        words += take;
        pairs -= take;
        if (carry_n < granule) return 0;
        s3_unpack_eo(carry, g->ei + HIST, g->oi + HIST, g->eq + HIST, g->oq + HIST, granule / 16u);
        n = granule;
        carry_n = 0;
    }
    const uint32_t bulk = pairs - pairs % granule;
    if (bulk) {
        const uint32_t at = HIST + n / 2u;
        s3_unpack_eo(words, g->ei + at, g->oi + at, g->eq + at, g->oq + at, bulk / 16u);
        n += bulk;
    }
    if (pairs > bulk) {
        carry_n = pairs - bulk;
        memcpy(carry, words + bulk, 4u * carry_n);
    }
    if (!n) return 0;
    for (uint32_t s = 0; s < stages; s++) {
        g = &stage[s];
        const uint32_t blocks = (n >> s) / 16u;
        if (s) {
            s3_unzip16(g[-1].yi, g->ei + HIST, g->oi + HIST, blocks);
            s3_unzip16(g[-1].yq, g->eq + HIST, g->oq + HIST, blocks);
        }
        hb_job_t job = {g->ei + HIST, (g->cross ? g->oq : g->oi) + HIST, g->coef_i, blocks, g->yi, 15u};
        hb_run(g->taps, &job);
        job = (hb_job_t){g->eq + HIST, (g->cross ? g->oi : g->oq) + HIST, g->coef_q, blocks, g->yq, 15u};
        hb_run(g->taps, &job);
        memcpy(g->ei, g->ei + 8u * blocks, 2u * HIST);
        memcpy(g->oi, g->oi + 8u * blocks, 2u * HIST);
        memcpy(g->eq, g->eq + 8u * blocks, 2u * HIST);
        memcpy(g->oq, g->oq + 8u * blocks, 2u * HIST);
    }
    *yi = g->yi;
    *yq = g->yq;
    return n >> stages;
}

/* ---- self-test -------------------------------------------------------- */

static uint32_t lcg_state;
static int16_t lcg(void) {
    lcg_state = lcg_state * 1664525u + 1013904223u;
    return (int16_t)(lcg_state >> 16);
}

void hbdec_selftest(char *reply, size_t size) {
    enum { BLOCKS = 6 };
    int16_t *src = alloc16(32u * BLOCKS), *e = alloc16(2u * (HIST + 8u * BLOCKS)),
            *o = alloc16(2u * (HIST + 8u * BLOCKS)), *coef = alloc16(16u * (TAPS_MAX + 1u)),
            *y = alloc16(16u * BLOCKS), *consts = alloc16(64);
    uint8_t *bytes = alloc16(16u * BLOCKS);
    size_t at = (size_t)snprintf(reply, size, "PHBTEST");
    if (src && e && o && coef && y && consts && bytes) {
        lcg_state = 1;
        for (unsigned i = 0; i < 16u * BLOCKS; i++) src[i] = lcg();
        for (unsigned i = 0; i < HIST; i++) {
            e[i] = lcg();
            o[i] = lcg();
        }
        for (unsigned i = 0; i < 8u * (TAPS_MAX + 1u); i++) coef[i] = (int16_t)(lcg() / 4);
        s3_unzip16(src, e + HIST, o + HIST, BLOCKS);
        uint32_t c = esp_rom_crc32_le(0, (const uint8_t *)(e + HIST), 16u * BLOCKS);
        c = esp_rom_crc32_le(c, (const uint8_t *)(o + HIST), 16u * BLOCKS);
        at += (size_t)snprintf(reply + at, size - at, " %08x", (unsigned)c);
        for (unsigned t = 4; t <= 16u; t += 4u) {
            hb_job_t job = {e + HIST, o + HIST, coef, BLOCKS, y, 15u};
            hb_run(t, &job);
            at += (size_t)snprintf(reply + at, size - at, " %08x",
                                   (unsigned)esp_rom_crc32_le(0, (const uint8_t *)y, 16u * BLOCKS));
        }
        for (unsigned shift = 0; shift <= 14u; shift += 7u) {
            for (unsigned k = 0; k < 8u; k++) {
                consts[k] = shift ? (int16_t)(1 << (shift - 1u)) : 0;
                consts[8u + k] = 1;
                consts[16u + k] = -128;
                consts[24u + k] = 127;
            }
            /* small values for shift 0, or everything would saturate */
            for (unsigned i = 0; i < 8u * BLOCKS; i++) {
                e[i] = shift ? src[i] : (int16_t)(src[i] / 128);
                o[i] = shift ? src[i + 8u * BLOCKS] : (int16_t)(src[i + 8u * BLOCKS] / 128);
            }
            int32_t sum = s3_pack8(e, o, bytes, BLOCKS, consts, shift);
            at += (size_t)snprintf(reply + at, size - at, " %08x %d",
                                   (unsigned)esp_rom_crc32_le(0, bytes, 16u * BLOCKS), (int)sum);
        }
        /* 32 ring words with every bit random, read from an unaligned address */
        uint32_t *ring = (uint32_t *)src;
        for (unsigned i = 0; i < 40u; i++) {
            ring[i] = (uint32_t)(uint16_t)lcg() << 16;
            ring[i] |= (uint16_t)lcg();
        }
        s3_unpack_eo(ring + 1, e, o, y, y + 16, 2);
        uint32_t u = esp_rom_crc32_le(0, (const uint8_t *)e, 32);
        u = esp_rom_crc32_le(u, (const uint8_t *)o, 32);
        u = esp_rom_crc32_le(u, (const uint8_t *)y, 64);
        at += (size_t)snprintf(reply + at, size - at, " %08x", (unsigned)u);
    } else
        at += (size_t)snprintf(reply + at, size - at, " memory");
    snprintf(reply + at, size - at, "\n");
    free(src);
    free(e);
    free(o);
    free(coef);
    free(y);
    free(consts);
    free(bytes);
}
