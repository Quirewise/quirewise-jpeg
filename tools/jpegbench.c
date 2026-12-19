/*
 * jpegbench: decode-time and memory comparison for the reduced-scale decode.
 *
 * It measures the JPEG decode alone: a synthetic photo-like frame is encoded
 * once (or a stream is loaded with --input), then decoded at the requested
 * denominators. Reported numbers are the median of --repeat runs and the
 * decoder's own allocation sizes, plus the process peak memory for this
 * denominator.
 *
 * Peak process memory is a high-water mark, so each denominator should be
 * measured in its own process (that is what --denom is for):
 *
 *   jpegbench --write large.jpg                 # generate and save a fixture
 *   jpegbench --input large.jpg --denom 2       # one process per denominator
 *   jpegbench --input large.jpg                 # timings + allocation sizes
 *
 * The fixture is deterministic, so runs on the same build are comparable.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "quirewise/jpeg/jpeg.h"

#if defined(_WIN32)
#include <windows.h>
#include <psapi.h>
#else
#include <sys/resource.h>
#include <time.h>
#endif

#define QW_BENCH_DEFAULT_WIDTH 3000
#define QW_BENCH_DEFAULT_HEIGHT 2000
#define QW_BENCH_DEFAULT_REPEAT 7

static double now_seconds(void)
{
#if defined(_WIN32)
    LARGE_INTEGER frequency;
    LARGE_INTEGER counter;
    QueryPerformanceFrequency(&frequency);
    QueryPerformanceCounter(&counter);
    return (double)counter.QuadPart / (double)frequency.QuadPart;
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
#endif
}

/* Process peak working set and peak private bytes, in bytes. */
static int process_peak(size_t *working_set, size_t *private_bytes)
{
#if defined(_WIN32)
    PROCESS_MEMORY_COUNTERS_EX counters;
    memset(&counters, 0, sizeof(counters));
    if (!GetProcessMemoryInfo(GetCurrentProcess(),
                              (PROCESS_MEMORY_COUNTERS *)&counters,
                              (DWORD)sizeof(counters)))
        return -1;
    *working_set = (size_t)counters.PeakWorkingSetSize;
    *private_bytes = (size_t)counters.PeakPagefileUsage;
    return 0;
#else
    struct rusage usage;
    if (getrusage(RUSAGE_SELF, &usage) != 0) return -1;
    *working_set = (size_t)usage.ru_maxrss * 1024u;
    *private_bytes = 0u;
    return 0;
#endif
}

static int compare_double(const void *a, const void *b)
{
    double left = *(const double *)a;
    double right = *(const double *)b;
    return left < right ? -1 : (left > right ? 1 : 0);
}

/* Deterministic photo-like frame: smooth two-axis gradients, a few harder
 * edges and low-amplitude noise, so entropy decoding and the IDCT see typical
 * work instead of a single flat colour. */
static uint8_t *make_image(int width, int height)
{
    uint8_t *pixels = (uint8_t *)malloc((size_t)width * (size_t)height * 3u);
    uint32_t state = 0x2f6e2b1u;
    int x;
    int y;
    if (!pixels) return NULL;
    for (y = 0; y < height; ++y) {
        double fy = height > 1 ? (double)y / (double)(height - 1) : 0.0;
        for (x = 0; x < width; ++x) {
            double fx = width > 1 ? (double)x / (double)(width - 1) : 0.0;
            double base = 118.0 + 92.0 * fx - 46.0 * fy +
                          38.0 * (fx - 0.5) * (fx - 0.5) * 8.0;
            double ripple =
                22.0 * (fx * 12.0 < 6.0 ? (fx * 12.0 - 0.5) : 0.5);
            double checker =
                ((x / 37 + y / 41) & 1) ? 26.0 * (0.5 - fy) : 0.0;
            int grain;
            size_t index = ((size_t)y * (size_t)width + (size_t)x) * 3u;
            state = state * 1664525u + 1013904223u;
            grain = (int)((state >> 24) % 21u) - 10;
            pixels[index] = (uint8_t)(base + ripple + checker + grain);
            pixels[index + 1u] =
                (uint8_t)(base * 0.82 + 34.0 + checker * 0.5 + grain);
            pixels[index + 2u] =
                (uint8_t)(base * 0.62 + 64.0 - checker * 0.7 + grain);
        }
    }
    return pixels;
}

static uint8_t *read_file(const char *path, size_t *out_size)
{
    FILE *file = fopen(path, "rb");
    uint8_t *data;
    long length;
    if (!file) return NULL;
    if (fseek(file, 0, SEEK_END) != 0) {
        fclose(file);
        return NULL;
    }
    length = ftell(file);
    if (length <= 0 || fseek(file, 0, SEEK_SET) != 0) {
        fclose(file);
        return NULL;
    }
    data = (uint8_t *)malloc((size_t)length);
    if (!data || fread(data, 1, (size_t)length, file) != (size_t)length) {
        free(data);
        fclose(file);
        return NULL;
    }
    fclose(file);
    *out_size = (size_t)length;
    return data;
}

static int write_file(const char *path, const uint8_t *data, size_t size)
{
    FILE *file = fopen(path, "wb");
    int ok;
    if (!file) return -1;
    ok = fwrite(data, 1, size, file) == size;
    fclose(file);
    return ok ? 0 : -1;
}

/* Reads component count and sampling factors from the frame header. */
static int frame_info(const uint8_t *data, size_t size, int *ncomp,
                      int *h_samp, int *v_samp, int *max_h, int *max_v)
{
    size_t pos = 2;
    if (size < 4 || data[0] != 0xff || data[1] != 0xd8) return -1;
    while (pos + 4 <= size) {
        int marker;
        size_t length;
        if (data[pos] != 0xff) {
            ++pos;
            continue;
        }
        marker = data[pos + 1];
        pos += 2;
        if (marker == 0xd8 || marker == 0x01 ||
            (marker >= 0xd0 && marker <= 0xd7))
            continue;
        if (marker == 0xd9 || marker == 0xda) return -1;
        length = ((size_t)data[pos] << 8) | data[pos + 1];
        if (length < 2 || pos + length > size) return -1;
        if (marker == 0xc0 || marker == 0xc2) {
            int count;
            int c;
            if (length < 8) return -1;
            count = data[pos + 7];
            if (count < 1 || count > 4 || length < (size_t)(8 + count * 3))
                return -1;
            *ncomp = count;
            *max_h = 1;
            *max_v = 1;
            for (c = 0; c < count; ++c) {
                int sampling = data[pos + 9 + c * 3];
                h_samp[c] = sampling >> 4;
                v_samp[c] = sampling & 15;
                if (h_samp[c] > *max_h) *max_h = h_samp[c];
                if (v_samp[c] > *max_v) *max_v = v_samp[c];
            }
            return 0;
        }
        pos += length;
    }
    return -1;
}

/* Allocation sizes of one decode, derived from the same geometry the decoder
 * uses (coefficients, component planes, row buffers and the RGB output). */
static void allocation_sizes(uint32_t width, uint32_t height, int ncomp,
                             const int *h_samp, const int *v_samp, uint32_t denom,
                             size_t *coeff, size_t *planes, size_t *output)
{
    int max_h = 1;
    int max_v = 1;
    int c;
    for (c = 0; c < ncomp; ++c) {
        if (h_samp[c] > max_h) max_h = h_samp[c];
        if (v_samp[c] > max_v) max_v = v_samp[c];
    }
    int mcu_x = (int)((width + 8u * (uint32_t)max_h - 1u) /
                      (8u * (uint32_t)max_h));
    int mcu_y = (int)((height + 8u * (uint32_t)max_v - 1u) /
                      (8u * (uint32_t)max_v));
    size_t coeff_bytes = 0;
    size_t plane_bytes = 0;
    for (c = 0; c < ncomp; ++c) {
        int h = h_samp[c] > 0 ? h_samp[c] : 1;
        int v = v_samp[c] > 0 ? v_samp[c] : 1;
        int ratio_h = max_h / h;
        int ratio_v = max_v / v;
        int reduce_h;
        int reduce_v;
        int blocks_x = mcu_x * h;
        int blocks_y = mcu_y * v;
        coeff_bytes += (size_t)blocks_x * (size_t)blocks_y * 64u * 2u;
        if ((int)denom % ratio_h == 0)
            reduce_h = (int)denom / ratio_h;
        else if (ratio_h % (int)denom == 0)
            reduce_h = 1;
        else
            reduce_h = (int)denom;
        if ((int)denom % ratio_v == 0)
            reduce_v = (int)denom / ratio_v;
        else if (ratio_v % (int)denom == 0)
            reduce_v = 1;
        else
            reduce_v = (int)denom;
        if (reduce_h < 1) reduce_h = 1;
        if (reduce_v < 1) reduce_v = 1;
        plane_bytes += (size_t)blocks_x * (size_t)(8 / reduce_h) *
                       (size_t)blocks_y * (size_t)(8 / reduce_v);
    }
    *coeff = coeff_bytes;
    *planes = plane_bytes;
    *output = (size_t)((width + denom - 1u) / denom) *
              (size_t)((height + denom - 1u) / denom) *
              (size_t)(ncomp >= 3 ? 3 : 1);
}

int main(int argc, char **argv)
{
    int width = QW_BENCH_DEFAULT_WIDTH;
    int height = QW_BENCH_DEFAULT_HEIGHT;
    int repeat = QW_BENCH_DEFAULT_REPEAT;
    const char *input_path = NULL;
    const char *write_path = NULL;
    int only_denom = 0;
    int h_samp[4] = {1, 1, 1, 1};
    int v_samp[4] = {1, 1, 1, 1};
    int ncomp = 3;
    uint8_t *jpeg = NULL;
    size_t jpeg_size = 0;
    uint8_t *generated = NULL;
    uint32_t probe_w = 0;
    uint32_t probe_h = 0;
    static const uint32_t denominators[4] = {1u, 2u, 4u, 8u};
    int i;
    int index;

    for (i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--input") == 0 && i + 1 < argc) {
            input_path = argv[++i];
        } else if (strcmp(argv[i], "--write") == 0 && i + 1 < argc) {
            write_path = argv[++i];
        } else if (strcmp(argv[i], "--denom") == 0 && i + 1 < argc) {
            only_denom = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--repeat") == 0 && i + 1 < argc) {
            repeat = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--width") == 0 && i + 1 < argc) {
            width = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--height") == 0 && i + 1 < argc) {
            height = atoi(argv[++i]);
        } else {
            fprintf(stderr,
                    "usage: jpegbench [--input file.jpg] [--write file.jpg]\n"
                    "                 [--denom 1|2|4|8] [--repeat N]\n"
                    "                 [--width N --height N]\n");
            return 2;
        }
    }
    if (repeat < 1 || width < 1 || height < 1) return 2;
    if (only_denom && only_denom != 1 && only_denom != 2 &&
        only_denom != 4 && only_denom != 8) {
        fprintf(stderr, "jpegbench: --denom must be 1, 2, 4 or 8\n");
        return 2;
    }

    if (input_path) {
        jpeg = read_file(input_path, &jpeg_size);
        if (!jpeg) {
            fprintf(stderr, "jpegbench: cannot read %s\n", input_path);
            return 5;
        }
    } else {
        generated = make_image(width, height);
        if (!generated) return 6;
        if (qwjpeg_encode_rgb8(generated, (uint32_t)width, (uint32_t)height, 3u,
                               &jpeg, &jpeg_size) != QW_STATUS_OK) {
            fprintf(stderr, "jpegbench: encode failed\n");
            free(generated);
            return 6;
        }
        free(generated);
    }
    if (write_path) {
        if (write_file(write_path, jpeg, jpeg_size) != 0) {
            fprintf(stderr, "jpegbench: cannot write %s\n", write_path);
            free(jpeg);
            return 5;
        }
        printf("jpegbench: wrote fixture to %s\n", write_path);
    }
    if (qwjpeg_parse_dimensions(jpeg, jpeg_size, &probe_w, &probe_h) !=
        QW_STATUS_OK) {
        fprintf(stderr, "jpegbench: cannot parse the stream\n");
        free(jpeg);
        return 4;
    }
    {
        int frame_max_h = 1;
        int frame_max_v = 1;
        if (frame_info(jpeg, jpeg_size, &ncomp, h_samp, v_samp, &frame_max_h,
                       &frame_max_v) != 0) {
            fprintf(stderr, "jpegbench: cannot read the frame header\n");
            free(jpeg);
            return 4;
        }
    }
    printf("jpegbench: %ux%u frame, %lu bytes stream, %d repeat(s)%s%s\n",
           probe_w, probe_h, (unsigned long)jpeg_size, repeat,
           input_path ? ", input " : "",
           input_path ? input_path : "");
    {
        size_t working = 0;
        size_t priv = 0;
        if (process_peak(&working, &priv) == 0)
            printf("jpegbench: process peak before decoding: "
                   "working set %.1f MiB, private %.1f MiB\n",
                   (double)working / 1048576.0, (double)priv / 1048576.0);
    }

    for (index = 0; index < 4; ++index) {
        uint32_t denom = denominators[index];
        double *times;
        uint8_t *pixels = NULL;
        uint32_t out_w = 0;
        uint32_t out_h = 0;
        size_t coeff_bytes = 0;
        size_t plane_bytes = 0;
        size_t output_bytes = 0;
        double median;
        double best;
        int r;
        if (only_denom && denom != (uint32_t)only_denom) continue;
        times = (double *)malloc((size_t)repeat * sizeof(*times));
        if (!times) {
            free(jpeg);
            return 6;
        }
        /* Warm up once so the measurement does not include first-touch faults
         * that the caller would also pay only once. */
        for (r = 0; r < 2; ++r) {
            if (qwjpeg_decode_rgb8_scaled(jpeg, jpeg_size, denom, &pixels, &out_w,
                                          &out_h) != QW_STATUS_OK) {
                fprintf(stderr, "jpegbench: decode failed at denom %u\n", denom);
                free(times);
                free(jpeg);
                return 4;
            }
            qwjpeg_free(pixels);
        }
        for (r = 0; r < repeat; ++r) {
            double start = now_seconds();
            if (qwjpeg_decode_rgb8_scaled(jpeg, jpeg_size, denom, &pixels, &out_w,
                                          &out_h) != QW_STATUS_OK) {
                fprintf(stderr, "jpegbench: decode failed at denom %u\n", denom);
                free(times);
                free(jpeg);
                return 4;
            }
            times[r] = now_seconds() - start;
            qwjpeg_free(pixels);
        }
        qsort(times, (size_t)repeat, sizeof(*times), compare_double);
        median = times[repeat / 2];
        best = times[0];
        allocation_sizes(probe_w, probe_h, ncomp, h_samp, v_samp, denom,
                         &coeff_bytes, &plane_bytes, &output_bytes);
        printf("denom %u: %ux%u  median %8.2f ms  best %8.2f ms  "
               "alloc coeff %7.1f MiB planes %6.1f MiB output %6.1f MiB  "
               "decode peak %7.1f MiB\n",
               denom, out_w, out_h, median * 1000.0, best * 1000.0,
               (double)coeff_bytes / 1048576.0,
               (double)plane_bytes / 1048576.0,
               (double)output_bytes / 1048576.0,
               (double)(coeff_bytes + plane_bytes >
                                plane_bytes + output_bytes
                            ? coeff_bytes + plane_bytes
                            : plane_bytes + output_bytes) /
                   1048576.0);
        free(times);
    }

    if (only_denom) {
        size_t working = 0;
        size_t priv = 0;
        if (process_peak(&working, &priv) == 0)
            printf("denom %d: process peak working set %.1f MiB, "
                   "peak private %.1f MiB\n",
                   only_denom, (double)working / 1048576.0,
                   (double)priv / 1048576.0);
    }
    free(jpeg);
    return 0;
}
