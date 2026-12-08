#ifndef QUIREWISE_JPEG_H
#define QUIREWISE_JPEG_H

/*
 * Baseline JPEG decoder, first-party implementation.
 *
 * Zero dependencies: the translation unit under src/ uses only the C standard
 * library. No libjpeg, jpeg-turbo or other third-party code is linked.
 *
 * Scope: baseline sequential 8-bit frames (SOF0/SOF1) with Huffman coding,
 * grayscale, YCbCr (4:4:4, 4:2:2, 4:2:0 and the uncommon 4:4:0/4:1:1/4:1:0
 * sampling factors) and CMYK/YCCK, decoded to tightly packed RGB24.
 * Progressive, arithmetic-coded, 12-bit and lossless JPEG are not supported;
 * such streams return 0 instead of a partially decoded image.
 *
 * This is a decoder only: there is no JPEG encoder in this package.
 */

#include "quirewise/types/status.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Bumped only for ABI-incompatible changes to the declarations below. */
#define QUIREWISE_JPEG_ABI_VERSION 2u

/* ABI version of the linked library. */
uint32_t qwjpeg_abi_version(void);

/*
 * Decodes `data` into a tightly packed RGB24 buffer (width * height * 3 bytes,
 * row-major, no padding).
 *
 * On success, *out_pixels is a malloc-owned buffer released with
 * qwjpeg_free(), and the two dimension pointers receive the frame size (either
 * dimension pointer may be NULL). Returns 1 on success and 0 on unsupported or
 * malformed input; on failure no buffer is returned.
 */
QwStatus qwjpeg_decode_rgb8(const uint8_t *data, size_t size, uint8_t **out_pixels,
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
