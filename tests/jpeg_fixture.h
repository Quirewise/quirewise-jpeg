/*
 * Test-only JPEG writer.
 *
 * The shipped encoder (src/jpeg_encode.c) always emits baseline 4:4:4 YCbCr.
 * The scaled-decode tests need fixtures the product encoder cannot produce:
 * 4:2:0 / 4:2:2 / 4:4:0 sampling, restart markers, progressive multi-scan
 * streams and CMYK/YCCK. Rather than committing JPEG blobs, this file writes
 * those streams from a sample buffer at test time. It is compiled only into
 * the test executable and is not part of the library.
 *
 * The writer is deliberately simple: flat quantisation, the standard Annex K
 * luminance Huffman tables, and the encoder-side forward DCT done in double
 * precision. It is not a reference-quality encoder; the tests compare the
 * scaled decoder against the full-size decoder of the very same stream, and
 * use the synthesized pattern only for orientation/colour/edge checks.
 */

#ifndef QUIREWISE_JPEG_TEST_FIXTURE_H
#define QUIREWISE_JPEG_TEST_FIXTURE_H

#include <stddef.h>
#include <stdint.h>

typedef enum QwfColor {
    QWF_GRAY = 0,  /* one component: the input samples are luma */
    QWF_YCBCR = 1, /* three components encoded from RGB input */
    QWF_CMYK = 2,  /* four components, Adobe APP14 transform 0, ink input */
    QWF_YCCK = 3   /* four components, Adobe APP14 transform 2, ink input */
} QwfColor;

typedef struct QwfSpec {
    int width;
    int height;
    QwfColor color;
    int h_samp[4];       /* per-component sampling factors, 0 = 1 */
    int v_samp[4];
    int restart_interval; /* MCUs between RSTn markers, 0 = none */
    int progressive;      /* 1 = SOF2, DC scan then one AC scan per component */
    int quant;            /* flat quantisation value (1 = best, 255 = worst) */
} QwfSpec;

/* Fills in defaults: quality-oriented flat quantisation, no restart, baseline,
 * and sampling factors appropriate for the colour space (4:4:4, or 4:2:0 when
 * requested through `subsample`). */
void qwf_spec_default(QwfSpec *spec, int width, int height, QwfColor color);

/* Encodes `pixels` (tightly packed, row-major) into a JPEG:
 *   QWF_GRAY : width * height bytes
 *   QWF_YCBCR: width * height * 3 bytes, RGB
 *   QWF_CMYK / QWF_YCCK: width * height * 4 bytes, CMYK ink (0 = no ink)
 * On success returns 0 and sets *out_data (malloc-owned, release with
 * qwf_free()) and *out_size. Returns -1 on failure and allocates nothing. */
int qwf_encode(const QwfSpec *spec, const uint8_t *pixels, uint8_t **out_data,
               size_t *out_size);

void qwf_free(void *data);

#endif /* QUIREWISE_JPEG_TEST_FIXTURE_H */
