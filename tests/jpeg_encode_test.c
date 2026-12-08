#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "quirewise/jpeg/jpeg.h"

static int failures;

static void check(int condition, const char *message) {
    if (!condition) {
        ++failures;
        fprintf(stderr, "jpeg_encode_test: %s\n", message);
    }
}

static void test_gray(void) {
    enum { W = 32, H = 24 };
    unsigned char pixels[W * H];
    unsigned char *encoded = NULL;
    size_t encoded_size = 0;
    unsigned char *decoded = NULL;
    uint32_t width = 0, height = 0;
    size_t i;
    int max_diff = 0;

    for (i = 0; i < sizeof(pixels); ++i) {
        pixels[i] = (unsigned char)(((i % W) * 8u) & 0xFFu);
    }
    check(qwjpeg_encode_rgb8(pixels, W, H, 1u, &encoded, &encoded_size) ==
              QW_STATUS_OK,
          "gray encode");
    check(encoded != NULL && encoded_size > 4u, "gray stream size");
    check(encoded[0] == 0xFFu && encoded[1] == 0xD8u, "gray starts with SOI");
    check(encoded[encoded_size - 2u] == 0xFFu &&
              encoded[encoded_size - 1u] == 0xD9u,
          "gray ends with EOI");
    check(qwjpeg_decode_rgb8(encoded, encoded_size, &decoded, &width,
                             &height) == QW_STATUS_OK,
          "gray decodes");
    check(width == W && height == H, "gray dimensions");
    for (i = 0; i < sizeof(pixels); ++i) {
        int diff = (int)decoded[i * 3u] - (int)pixels[i];
        if (diff < 0) diff = -diff;
        if (diff > max_diff) max_diff = diff;
    }
    check(max_diff <= 40, "gray round-trip within JPEG tolerance");
    qwjpeg_free(decoded);
    qwjpeg_free(encoded);
}

static void test_rgb(void) {
    enum { W = 16, H = 16 };
    unsigned char pixels[W * H * 3];
    unsigned char *encoded = NULL;
    size_t encoded_size = 0;
    unsigned char *decoded = NULL;
    uint32_t width = 0, height = 0;
    size_t i;

    for (i = 0; i < sizeof(pixels); i += 3u) {
        pixels[i] = 200u;
        pixels[i + 1u] = 40u;
        pixels[i + 2u] = 30u;
    }
    check(qwjpeg_encode_rgb8(pixels, W, H, 3u, &encoded, &encoded_size) ==
              QW_STATUS_OK,
          "rgb encode");
    check(qwjpeg_decode_rgb8(encoded, encoded_size, &decoded, &width,
                             &height) == QW_STATUS_OK,
          "rgb decodes");
    check(width == W && height == H, "rgb dimensions");
    check(decoded[0] > 150u && decoded[1] < 100u && decoded[2] < 100u,
          "rgb color survives the round trip");
    qwjpeg_free(decoded);
    qwjpeg_free(encoded);
}

static void test_rejects(void) {
    unsigned char *encoded = NULL;
    size_t encoded_size = 0;
    unsigned char pixel = 0;
    check(qwjpeg_encode_rgb8(NULL, 1u, 1u, 3u, &encoded, &encoded_size) !=
              QW_STATUS_OK,
          "null pixels rejected");
    check(qwjpeg_encode_rgb8(&pixel, 0u, 1u, 3u, &encoded, &encoded_size) !=
              QW_STATUS_OK,
          "zero width rejected");
    check(qwjpeg_encode_rgb8(&pixel, 1u, 1u, 2u, &encoded, &encoded_size) !=
              QW_STATUS_OK,
          "unsupported channel count rejected");
}

int main(void) {
    test_gray();
    test_rgb();
    test_rejects();
    if (failures != 0) {
        fprintf(stderr, "jpeg_encode_test: %d failure(s)\n", failures);
        return 1;
    }
    puts("jpeg_encode_test: all checks passed");
    return 0;
}