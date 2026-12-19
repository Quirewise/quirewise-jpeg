/* Convenience wrappers: decode to tightly packed RGB24, expanding grayscale. */
#include "quirewise/jpeg/jpeg.h"

#include <stdlib.h>

static QwStatus jpeg_decode_rgb8_impl(const uint8_t *data, size_t size,
                                      uint32_t denominator,
                                      uint8_t **out_pixels,
                                      uint32_t *out_width,
                                      uint32_t *out_height)
{
    QwJpegImage image;
    uint8_t *rgb;
    size_t pixel_count;
    size_t index;
    QwStatus status;

    if (out_pixels == NULL) {
        return QW_STATUS_ERR_INVALID_ARGUMENT;
    }
    *out_pixels = NULL;
    if (denominator != 1u && denominator != 2u && denominator != 4u &&
        denominator != 8u) {
        return QW_STATUS_ERR_INVALID_ARGUMENT;
    }
    if (denominator == 1u)
        status = qwjpeg_decode_image(data, size, &image);
    else
        status = qwjpeg_decode_image_scaled(data, size, denominator, &image);
    if (status != QW_STATUS_OK) {
        return status;
    }
    if (out_width != NULL) *out_width = image.width;
    if (out_height != NULL) *out_height = image.height;
    if (image.channels == 3) {
        *out_pixels = image.pixels;
        return QW_STATUS_OK;
    }
    pixel_count = (size_t)image.width * image.height;
    rgb = (uint8_t *)malloc(pixel_count * 3u);
    if (rgb == NULL) {
        qwjpeg_image_free(&image);
        return QW_STATUS_ERR_OUT_OF_MEMORY;
    }
    for (index = 0u; index < pixel_count; ++index) {
        rgb[index * 3u] = image.pixels[index];
        rgb[index * 3u + 1u] = image.pixels[index];
        rgb[index * 3u + 2u] = image.pixels[index];
    }
    qwjpeg_image_free(&image);
    *out_pixels = rgb;
    return QW_STATUS_OK;
}

QwStatus qwjpeg_decode_rgb8(const uint8_t *data, size_t size,
                            uint8_t **out_pixels, uint32_t *out_width,
                            uint32_t *out_height)
{
    return jpeg_decode_rgb8_impl(data, size, 1u, out_pixels, out_width,
                                 out_height);
}

QwStatus qwjpeg_decode_rgb8_scaled(const uint8_t *data, size_t size,
                                   uint32_t denominator, uint8_t **out_pixels,
                                   uint32_t *out_width, uint32_t *out_height)
{
    return jpeg_decode_rgb8_impl(data, size, denominator, out_pixels, out_width,
                                 out_height);
}

uint32_t qwjpeg_abi_version(void)
{
    return QUIREWISE_JPEG_ABI_VERSION;
}

void qwjpeg_free(void *pixels)
{
    free(pixels);
}
