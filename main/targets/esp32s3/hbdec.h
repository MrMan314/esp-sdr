/*
 * Half-band decimator cascade for the ESP32-S3 IQ stream: decimation by
 * 2, 4, 8, 16 or 32 of the 16 MS/s ring, optionally with the +fs/4 shift of
 * IQS mode 2 folded into the first stage. See docs/pbus.md.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Most ring pairs hbdec_run() takes in one call. */
#define HBDEC_MAX_PAIRS 512u

bool hbdec_setup(unsigned log2d, bool rot);
void hbdec_free(void);
/* Forget the filter history and the pairs held back: call at a gap. */
void hbdec_reset(void);
/* Feeds pairs ring words (contiguous, at most HBDEC_MAX_PAIRS). Returns the
 * number of output samples, a multiple of 8, in *yi and *yq (16-byte aligned,
 * the ADC sample times 64, valid until the next call). Input is consumed in
 * multiples of 8 * decimation pairs; the rest waits for the next call. */
unsigned hbdec_run(const uint32_t *words, unsigned pairs, const int16_t **yi, const int16_t **yq);
/* Runs the kernels on fixed data; writes "PHBTEST <crc> ..." for the host
 * to compare with tools/hbdec_model.py. */
void hbdec_selftest(char *reply, size_t size);

/* s3_hb.S */
int32_t s3_pack8(const int16_t *yi, const int16_t *yq, uint8_t *out, unsigned blocks, const int16_t *consts,
                 unsigned shift);
