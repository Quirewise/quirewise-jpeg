/*
 * Robustness smoke test: truncated and mutated JPEG streams must never crash,
 * leak a buffer on the failure path, or hang.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "quirewise/jpeg/jpeg.h"

static int failures = 0;

#define CHECK(cond, message)                                                 \
    do {                                                                     \
        if (!(cond)) {                                                       \
            fprintf(stderr, "FAIL: %s (%s:%d)\n", message, __FILE__,        \
                    __LINE__);                                               \
            failures++;                                                      \
        }                                                                    \
    } while (0)

static unsigned char *slurp(const char *path, size_t *out_size) {
    FILE *file = fopen(path, "rb");
    unsigned char *data;
    long length;
    if (file == NULL) {
        return NULL;
    }
    if (fseek(file, 0, SEEK_END) != 0) {
        fclose(file);
        return NULL;
    }
    length = ftell(file);
    if (length <= 0 || fseek(file, 0, SEEK_SET) != 0) {
        fclose(file);
        return NULL;
    }
    data = (unsigned char *)malloc((size_t)length);
    if (data != NULL && fread(data, 1, (size_t)length, file) != (size_t)length) {
        free(data);
        data = NULL;
    }
    fclose(file);
    if (data != NULL) {
        *out_size = (size_t)length;
    }
    return data;
}

static uint32_t rng_state = 0xC2B2AE35u;

static uint32_t rng_next(void) {
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 17;
    rng_state ^= rng_state << 5;
    return rng_state;
}

/* Decodes and releases; the point is that this must never crash. */
static void decode_once(const unsigned char *data, size_t size) {
    uint8_t *pixels = NULL;
    uint32_t width = 0;
    uint32_t height = 0;
    if (qwjpeg_decode_rgb8(data, size, &pixels, &width, &height) == QW_STATUS_OK) {
        CHECK(pixels != NULL, "successful decode returns a buffer");
        CHECK(width > 0u && height > 0u, "successful decode has dimensions");
    } else {
        CHECK(pixels == NULL, "failed decode returns no buffer");
    }
    qwjpeg_free(pixels);
}

int main(int argc, char **argv) {
    const char *directory;
    const char *names[] = {"red.jpg", "gray.jpg"};
    char path[1024];
    size_t n;
    uint32_t rounds = argc > 1 ? (uint32_t)strtoul(argv[1], NULL, 10) : 1024u;

    directory = getenv("QW_JPEG_DATA_DIR");
    if (directory == NULL || directory[0] == '\0') {
        directory = "tests/data/jpeg";
    }
    CHECK(qwjpeg_abi_version() == QUIREWISE_JPEG_ABI_VERSION, "abi version");
    for (n = 0; n < sizeof(names) / sizeof(names[0]); n++) {
        size_t size = 0;
        unsigned char *data;
        size_t truncation;
        uint32_t round;
        snprintf(path, sizeof(path), "%s/%s", directory, names[n]);
        data = slurp(path, &size);
        CHECK(data != NULL, "fixture readable");
        if (data == NULL) {
            continue;
        }
        for (truncation = 1; truncation < size; truncation++) {
            decode_once(data, truncation);
        }
        for (round = 0; round < rounds; round++) {
            size_t index = (size_t)(rng_next() % (uint32_t)size);
            unsigned char saved = data[index];
            data[index] = (unsigned char)(saved ^ (unsigned char)(rng_next() | 1u));
            decode_once(data, size);
            data[index] = saved;
        }
        free(data);
    }
    if (failures != 0) {
        fprintf(stderr, "%d jpeg robustness check(s) failed\n", failures);
        return 1;
    }
    printf("jpeg robustness checks passed\n");
    return 0;
}
