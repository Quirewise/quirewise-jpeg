/*
 * jpegdecode: decode a baseline JPEG to binary PPM (P6).
 *
 *   jpegdecode <in.jpg> <out.ppm>
 *   jpegdecode --version
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "quirewise/jpeg/jpeg.h"

enum {
    JPEG_EXIT_OK = 0,
    JPEG_EXIT_USAGE = 2,
    JPEG_EXIT_FORMAT = 4,
    JPEG_EXIT_IO = 5,
    JPEG_EXIT_RESOURCE = 6
};

static unsigned char *read_all(const char *path, size_t *out_size) {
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

int main(int argc, char **argv) {
    size_t size = 0;
    unsigned char *data;
    uint8_t *pixels = NULL;
    uint32_t width = 0;
    uint32_t height = 0;
    char header[64];
    size_t header_size;
    FILE *out;
    size_t raster;

    if (argc != 2 && argc != 3) {
        fprintf(stderr, "usage: jpegdecode <in.jpg> <out.ppm>\n"
                        "       jpegdecode --version\n");
        return JPEG_EXIT_USAGE;
    }
    if (argc == 2 && strcmp(argv[1], "--version") == 0) {
        printf("jpegdecode 0.9.0 (abi %u)\n", (unsigned)qwjpeg_abi_version());
        return JPEG_EXIT_OK;
    }
    if (argc != 3) {
        return JPEG_EXIT_USAGE;
    }
    data = read_all(argv[1], &size);
    if (data == NULL) {
        fprintf(stderr, "jpegdecode: cannot read %s\n", argv[1]);
        return JPEG_EXIT_IO;
    }
    if (qwjpeg_decode_rgb8(data, size, &pixels, &width, &height) != QW_STATUS_OK) {
        fprintf(stderr, "jpegdecode: cannot decode %s\n", argv[1]);
        free(data);
        return JPEG_EXIT_FORMAT;
    }
    free(data);
    if (width == 0u || height == 0u ||
        (size_t)width > SIZE_MAX / 3u / (size_t)height) {
        qwjpeg_free(pixels);
        return JPEG_EXIT_RESOURCE;
    }
    raster = (size_t)width * (size_t)height * 3u;
    header_size = (size_t)snprintf(header, sizeof(header), "P6\n%u %u\n255\n",
                                   width, height);
    out = fopen(argv[2], "wb");
    if (out == NULL) {
        fprintf(stderr, "jpegdecode: cannot write %s\n", argv[2]);
        qwjpeg_free(pixels);
        return JPEG_EXIT_IO;
    }
    if (fwrite(header, 1, header_size, out) != header_size ||
        fwrite(pixels, 1, raster, out) != raster) {
        fclose(out);
        qwjpeg_free(pixels);
        fprintf(stderr, "jpegdecode: write failed\n");
        return JPEG_EXIT_IO;
    }
    if (fclose(out) != 0) {
        qwjpeg_free(pixels);
        return JPEG_EXIT_IO;
    }
    qwjpeg_free(pixels);
    return JPEG_EXIT_OK;
}
