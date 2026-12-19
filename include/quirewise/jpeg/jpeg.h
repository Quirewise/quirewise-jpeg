#ifndef QUIREWISE_JPEG_H
#define QUIREWISE_JPEG_H

/*
 * JPEG decoder/encoder, first-party implementation.
 *
 * Zero dependencies: the translation unit under src/ uses only the C standard
 * library. No libjpeg, jpeg-turbo or other third-party code is linked.
 *
 * Scope: baseline sequential (SOF0) and progressive (SOF2) 8-bit Huffman
 * frames, grayscale, YCbCr (4:4:4, 4:2:2, 4:2:0 and the uncommon
 * 4:4:0/4:1:1/4:1:0 sampling factors), CMYK/YCCK, decoded to tightly packed
 * RGB24 (optionally at a reduced scale). Arithmetic-coded, 12-bit and lossless
 * JPEG are not supported; such streams return QW_STATUS_ERR_FORMAT instead of a
 * partially decoded image.
 *
 * A baseline 4:4:4 YCbCr encoder is provided for test fixtures and re-encoding
 * decoded images; it is not a reference-quality encoder.
 */

#include "quirewise/types/status.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Bumped only for ABI-incompatible changes to the declarations below. Adding
 * entry points, macros or documentation is additive and does not bump it, so
 * the reduced-scale entry points below keep ABI version 2: old callers still
 * link and behave identically. */
#define QUIREWISE_JPEG_ABI_VERSION 2u

/* ABI version of the linked library. */
uint32_t qwjpeg_abi_version(void);

/*
 * Decoded image. `pixels` is malloc-owned (one or three channels), released
 * with qwjpeg_image_free().
 */
typedef struct QwJpegImage {
    uint8_t *pixels;
    size_t size;
    uint32_t width;
    uint32_t height;
    int channels; /* 1 (gray) or 3 (RGB24) */
} QwJpegImage;

/*
 * Decodes a baseline or progressive Huffman JPEG (8-bit, 1..4 components:
 * grayscale, YCbCr, CMYK/YCCK; 1x/2x chroma sampling; restart intervals).
 * On success *out_image owns its buffer. Returns QwStatus; progressive and
 * baseline frames share the same path.
 */
QwStatus qwjpeg_decode_image(const uint8_t *data, size_t size,
                             QwJpegImage *out_image);

/* Releases an image returned by qwjpeg_decode_image. NULL is accepted. */
void qwjpeg_image_free(QwJpegImage *image);

/* Returns 1 when the input starts with a JPEG stream marker. */
int qwjpeg_probe(const void *data, size_t size);

/* Parses the frame header for its dimensions without decoding pixels. */
QwStatus qwjpeg_parse_dimensions(const void *data, size_t size,
                                 uint32_t *out_width, uint32_t *out_height);

/*
 * Decodes `data` into a tightly packed RGB24 buffer (width * height * 3 bytes,
 * row-major, no padding); grayscale frames are expanded to RGB.
 *
 * On success, *out_pixels is a malloc-owned buffer released with
 * qwjpeg_free(), and the two dimension pointers receive the frame size (either
 * dimension pointer may be NULL). Returns QwStatus.
 */
QwStatus qwjpeg_decode_rgb8(const uint8_t *data, size_t size, uint8_t **out_pixels,
                       uint32_t *out_width, uint32_t *out_height);

/* Accepted `denominator` values for the reduced-scale entry points below. */
#define QUIREWISE_JPEG_SCALE_FULL 1u    /* full size, same as the old API */
#define QUIREWISE_JPEG_SCALE_HALF 2u    /* 1/2 in each dimension */
#define QUIREWISE_JPEG_SCALE_QUARTER 4u /* 1/4 in each dimension */
#define QUIREWISE_JPEG_SCALE_EIGHTH 8u  /* 1/8, i.e. one sample per 8x8 block */

/*
 * Reduced-scale decode. `denominator` is the caller's choice of 1, 2, 4 or 8;
 * the decoder has no notion of pages, previews or thumbnails. The reduction is
 * applied while decoding, not afterwards: the IDCT emits only the samples the
 * reduced image needs, the component planes and the output buffer are allocated
 * at the reduced size, and upsampling/colour conversion run per reduced sample.
 * Entropy decoding is unchanged, so progressive multi-scan and restart-marker
 * streams decode exactly the coefficients they would at full size. Because each
 * component is reduced by the factor that lines it up with the output grid,
 * subsampled chroma keeps more of its own resolution than luma (at denominator
 * 2 a 2x-subsampled component is not reduced at all), and the full-size 2x
 * triangle filter is reproduced in the reduced domain as a symmetric
 * [1/8, 3/4, 1/8] kernel instead of being dropped.
 *
 * Output size is ceil(width / denominator) x ceil(height / denominator) in
 * both dimensions, so the last partial block is kept and no row or column is
 * dropped. Each output sample is the box average of the matching denominator x
 * denominator window of the full-size image; the last partial cell averages
 * only samples that exist, never the padding of the encoded block. Luma is an
 * exact area average (the scaled IDCT integrates the basis over the cell, so
 * high frequencies cancel rather than alias); chroma follows the same rule over
 * its own sampling grid. Compared with a full-size decode that is rounded to 8
 * bits and box-averaged afterwards, differences are limited to code-point
 * rounding and clipping at hard colour edges.
 *
 * Channel layout, ownership and lifetime match qwjpeg_decode_image exactly:
 * one channel for a single-component (grayscale) frame, three channels
 * (RGB24) otherwise, tightly packed row-major with no padding, malloc-owned
 * and released with qwjpeg_image_free(). The frame size is written to
 * out_image->width/height; out_image->size is the byte count of the buffer.
 *
 * Errors:
 *   QW_STATUS_ERR_INVALID_ARGUMENT  denominator is not 1, 2, 4 or 8
 *   QW_STATUS_ERR_FORMAT            malformed or unsupported stream, exactly
 *                                   as qwjpeg_decode_image reports it
 *                                   (arithmetic coding, 12-bit, lossless,
 *                                   hierarchical frames, truncated entropy)
 * A denominator of 1 selects the full-size path and produces byte-identical
 * output to qwjpeg_decode_image. On any error the output is reset to empty and
 * nothing is allocated.
 */
QwStatus qwjpeg_decode_image_scaled(const uint8_t *data, size_t size,
                                    uint32_t denominator,
                                    QwJpegImage *out_image);

/*
 * Reduced-scale variant of qwjpeg_decode_rgb8: same RGB24 packing and the same
 * malloc/qwjpeg_free() ownership, expanded grayscale and output-size rounding
 * (ceil) as qwjpeg_decode_image_scaled. `denominator` must be 1, 2, 4 or 8.
 * Returns QW_STATUS_ERR_INVALID_ARGUMENT for any other denominator (before
 * touching *out_pixels, which is still nulled first) and the same statuses as
 * qwjpeg_decode_rgb8 for stream errors. Both dimension pointers may be NULL.
 */
QwStatus qwjpeg_decode_rgb8_scaled(const uint8_t *data, size_t size,
                                   uint32_t denominator, uint8_t **out_pixels,
                                   uint32_t *out_width, uint32_t *out_height);

/*
 * Encodes tightly packed 8-bit samples (channels 1 or 3, row-major, no
 * padding) as a baseline JFIF JPEG at quality 85. On success *out_pixels is a
 * malloc-owned buffer released with qwjpeg_free() and *out_size receives its
 * byte length. Returns QwStatus.
 */
QwStatus qwjpeg_encode_rgb8(const uint8_t *pixels, uint32_t width,
                            uint32_t height, uint32_t channels,
                            uint8_t **out_data, size_t *out_size);

/* Releases a buffer returned by qwjpeg_decode_rgb8 or qwjpeg_encode_rgb8.
 * NULL is accepted. */
void qwjpeg_free(void *pixels);

#ifdef __cplusplus
}
#endif

#endif /* QUIREWISE_JPEG_H */
