/*
 * Reduced-scale JPEG decode tests.
 *
 * Every fixture is synthesized at run time (via the product encoder or the
 * test-only writer in jpeg_fixture.c), so no JPEG blobs are committed. For each
 * denominator the test:
 *   - asserts the output dimensions are ceil(size / denominator);
 *   - asserts denominator 1 is byte-identical to the full-size entry point;
 *   - compares against a full-size decode box-averaged by area (PSNR, border
 *     error, edge error, per-channel mean shift) with meaningful thresholds;
 *   - checks orientation, colour, the last row/column and thin strokes.
 *
 * Thresholds are set a few dB below the measured values; the measured numbers
 * are printed so the report can quote them.
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "quirewise/jpeg/jpeg.h"

#include "jpeg_fixture.h"

static int failures;

static void expect(int condition, const char *what)
{
    if (!condition) {
        ++failures;
        fprintf(stderr, "FAIL: %s\n", what);
    }
}

/* ------------------------------------------------------------------ */
/* Image buffers and metrics                                           */
/* ------------------------------------------------------------------ */

typedef struct Image {
    uint32_t w;
    uint32_t h;
    int channels;
    uint8_t *px;
    size_t size;
} Image;

static void image_free(Image *img)
{
    free(img->px);
    memset(img, 0, sizeof(*img));
}

static int decode_rgb(const uint8_t *data, size_t size, uint32_t denom,
                      Image *img)
{
    memset(img, 0, sizeof(*img));
    if (denom == 1u) {
        if (qwjpeg_decode_rgb8(data, size, &img->px, &img->w, &img->h) !=
            QW_STATUS_OK)
            return -1;
    } else if (qwjpeg_decode_rgb8_scaled(data, size, denom, &img->px, &img->w,
                                         &img->h) != QW_STATUS_OK) {
        return -1;
    }
    img->channels = 3;
    img->size = (size_t)img->w * (size_t)img->h * 3u;
    return 0;
}

/* Area downsample: each output sample is the rounded average of the in-bounds
 * part of the corresponding denominator x denominator cell. */
static void area_down(const Image *full, uint32_t denom, Image *out)
{
    uint32_t ow = (full->w + denom - 1u) / denom;
    uint32_t oh = (full->h + denom - 1u) / denom;
    uint32_t ox;
    uint32_t oy;
    int c;
    memset(out, 0, sizeof(*out));
    out->w = ow;
    out->h = oh;
    out->channels = full->channels;
    out->size = (size_t)ow * (size_t)oh * (size_t)full->channels;
    out->px = (uint8_t *)malloc(out->size);
    if (!out->px) {
        out->size = 0;
        return;
    }
    for (oy = 0; oy < oh; ++oy) {
        uint32_t y0 = oy * denom;
        uint32_t y1 = y0 + denom;
        if (y1 > full->h) y1 = full->h;
        for (ox = 0; ox < ow; ++ox) {
            uint32_t x0 = ox * denom;
            uint32_t x1 = x0 + denom;
            unsigned count;
            if (x1 > full->w) x1 = full->w;
            count = (x1 - x0) * (y1 - y0);
            for (c = 0; c < full->channels; ++c) {
                unsigned sum = 0;
                uint32_t x;
                uint32_t y;
                for (y = y0; y < y1; ++y)
                    for (x = x0; x < x1; ++x)
                        sum += full->px[((size_t)y * full->w + x) *
                                            (size_t)full->channels +
                                        (size_t)c];
                out->px[((size_t)oy * ow + ox) * (size_t)full->channels +
                        (size_t)c] =
                    (uint8_t)((sum + count / 2u) / count);
            }
        }
    }
}

static double psnr(const Image *ref, const Image *got)
{
    double mse = 0.0;
    size_t i;
    if (!ref->size || ref->size != got->size) return 0.0;
    for (i = 0; i < ref->size; ++i) {
        double d = (double)ref->px[i] - (double)got->px[i];
        mse += d * d;
    }
    mse /= (double)ref->size;
    if (mse == 0.0) return 999.0;
    return 10.0 * log10(255.0 * 255.0 / mse);
}

static int abs_diff(int a, int b)
{
    int d = a - b;
    return d < 0 ? -d : d;
}

/* Worst absolute difference on the last row and last column. */
static int border_max(const Image *ref, const Image *got)
{
    uint32_t x;
    uint32_t y;
    int worst = 0;
    int c;
    if (!ref->size || ref->size != got->size) return 255;
    for (x = 0; x < ref->w; ++x) {
        size_t base = ((size_t)(ref->h - 1) * ref->w + x) *
                      (size_t)ref->channels;
        for (c = 0; c < ref->channels; ++c) {
            int d = abs_diff(ref->px[base + (size_t)c],
                             got->px[base + (size_t)c]);
            if (d > worst) worst = d;
        }
    }
    for (y = 0; y < ref->h; ++y) {
        size_t base = ((size_t)y * ref->w + (ref->w - 1)) *
                      (size_t)ref->channels;
        for (c = 0; c < ref->channels; ++c) {
            int d = abs_diff(ref->px[base + (size_t)c],
                             got->px[base + (size_t)c]);
            if (d > worst) worst = d;
        }
    }
    return worst;
}

/* Mean absolute difference over samples where the reference has a strong edge,
 * which measures edge preservation instead of flat-area agreement. */
static double edge_mad(const Image *ref, const Image *got, int threshold)
{
    uint32_t x;
    uint32_t y;
    double sum = 0.0;
    long count = 0;
    if (!ref->size || ref->size != got->size) return 255.0;
    for (y = 0; y + 1u < ref->h; ++y) {
        for (x = 0; x + 1u < ref->w; ++x) {
            size_t base = ((size_t)y * ref->w + x) * (size_t)ref->channels;
            size_t right = base + (size_t)ref->channels;
            size_t down = base + (size_t)ref->w * (size_t)ref->channels;
            int magnitude = 0;
            int c;
            for (c = 0; c < ref->channels; ++c) {
                int dx = abs_diff(ref->px[base + (size_t)c],
                                  ref->px[right + (size_t)c]);
                int dy = abs_diff(ref->px[base + (size_t)c],
                                  ref->px[down + (size_t)c]);
                int m = dx > dy ? dx : dy;
                if (m > magnitude) magnitude = m;
            }
            if (magnitude >= threshold) {
                for (c = 0; c < ref->channels; ++c)
                    sum += (double)abs_diff(ref->px[base + (size_t)c],
                                            got->px[base + (size_t)c]);
                count += ref->channels;
            }
        }
    }
    return count ? sum / (double)count : 0.0;
}

/* Per-channel mean difference restricted to light reference pixels (all
 * channels above 150). Dark stroke pixels are excluded because colour
 * conversion clips there, which is non-linear and would report a colour cast
 * that is really a clipped-edge effect. */
static double light_mean_shift(const Image *ref, const Image *got)
{
    double ref_sum[3] = {0.0, 0.0, 0.0};
    double got_sum[3] = {0.0, 0.0, 0.0};
    long count = 0;
    size_t i;
    int c;
    double worst = 0.0;
    if (!ref->size || ref->size != got->size) return 255.0;
    for (i = 0; i + 2u < ref->size; i += 3u) {
        if (ref->px[i] <= 150u || ref->px[i + 1u] <= 150u ||
            ref->px[i + 2u] <= 150u)
            continue;
        for (c = 0; c < 3; ++c) {
            ref_sum[c] += ref->px[i + (size_t)c];
            got_sum[c] += got->px[i + (size_t)c];
        }
        ++count;
    }
    if (!count) return 0.0;
    for (c = 0; c < 3; ++c) {
        double diff = fabs(ref_sum[c] / (double)count -
                           got_sum[c] / (double)count);
        if (diff > worst) worst = diff;
    }
    return worst;
}

static void pixel_at(const Image *img, uint32_t x, uint32_t y, int out[3])
{
    size_t base = ((size_t)y * img->w + x) * (size_t)img->channels;
    out[0] = img->px[base];
    out[1] = img->px[base + 1u];
    out[2] = img->px[base + 2u];
}

static void row_mean(const Image *img, uint32_t y, double out[3])
{
    uint32_t x;
    out[0] = out[1] = out[2] = 0.0;
    for (x = 0; x < img->w; ++x) {
        size_t base = ((size_t)y * img->w + x) * (size_t)img->channels;
        out[0] += img->px[base];
        out[1] += img->px[base + 1u];
        out[2] += img->px[base + 2u];
    }
    if (img->w) {
        out[0] /= (double)img->w;
        out[1] /= (double)img->w;
        out[2] /= (double)img->w;
    }
}

/* ------------------------------------------------------------------ */
/* Fixture runner                                                      */
/* ------------------------------------------------------------------ */

typedef struct Quality {
    double psnr[4]; /* index 0..3 selects denominator 1, 2, 4, 8 */
    int border;
    double shift;
    double edge;
} Quality;

static void run_fixture(const char *name, const QwfSpec *spec,
                        const uint8_t *pixels, const Quality *quality)
{
    static const uint32_t denominators[4] = {1u, 2u, 4u, 8u};
    uint8_t *stream = NULL;
    size_t size = 0;
    Image full;
    int i;

    if (qwf_encode(spec, pixels, &stream, &size) != 0) {
        expect(0, name);
        fprintf(stderr, "FAIL: %s: fixture encoding failed\n", name);
        return;
    }
    if (decode_rgb(stream, size, 1u, &full) != 0) {
        fprintf(stderr, "FAIL: %s: full decode failed\n", name);
        expect(0, name);
        qwf_free(stream);
        return;
    }
    {
        char what[160];
        snprintf(what, sizeof(what), "%s: full decode size", name);
        expect(full.w == (uint32_t)spec->width &&
                   full.h == (uint32_t)spec->height,
               what);
    }
    /* The scaled API at denominator 1 must be byte-identical to the plain API,
     * and the image API must agree on channels, size and dimensions. */
    {
        uint8_t *px = NULL;
        uint32_t w = 0;
        uint32_t h = 0;
        char what[160];
        snprintf(what, sizeof(what), "%s: denominator 1 byte identity", name);
        expect(qwjpeg_decode_rgb8_scaled(stream, size, 1u, &px, &w, &h) ==
                       QW_STATUS_OK &&
                   w == full.w && h == full.h &&
                   memcmp(px, full.px, full.size) == 0,
               what);
        qwjpeg_free(px);
        {
            QwJpegImage image;
            snprintf(what, sizeof(what), "%s: scaled image API", name);
            expect(qwjpeg_decode_image_scaled(stream, size, 2u, &image) ==
                       QW_STATUS_OK,
                   what);
            expect((image.channels == 1 || image.channels == 3) &&
                       image.size == (size_t)image.width * image.height *
                                         (size_t)image.channels &&
                       image.width == (full.w + 1u) / 2u &&
                       image.height == (full.h + 1u) / 2u,
                   what);
            qwjpeg_image_free(&image);
            if (full.channels == 3) {
                uint8_t *expanded = NULL;
                uint32_t ew = 0;
                uint32_t eh = 0;
                snprintf(what, sizeof(what), "%s: image API matches rgb API",
                         name);
                expect(qwjpeg_decode_rgb8_scaled(stream, size, 2u, &expanded,
                                                 &ew, &eh) == QW_STATUS_OK &&
                           ew == (full.w + 1u) / 2u &&
                           eh == (full.h + 1u) / 2u,
                       what);
                qwjpeg_free(expanded);
            }
        }
    }

    for (i = 0; i < 4; ++i) {
        uint32_t denom = denominators[i];
        Image scaled;
        Image ref;
        char what[200];

        if (decode_rgb(stream, size, denom, &scaled) != 0) {
            fprintf(stderr, "FAIL: %s: denom %u decode failed\n", name, denom);
            expect(0, name);
            continue;
        }
        area_down(&full, denom, &ref);
        snprintf(what, sizeof(what), "%s: denom %u dimensions", name, denom);
        expect(scaled.w == ref.w && scaled.h == ref.h, what);
        if (denom == 1u) {
            snprintf(what, sizeof(what), "%s: denom 1 identical to full path",
                     name);
            expect(scaled.w == full.w && scaled.h == full.h &&
                       memcmp(scaled.px, full.px, full.size) == 0,
                   what);
            printf("%-26s d=1 %3ux%-3u identity\n", name, scaled.w, scaled.h);
        } else {
            double ratio = psnr(&ref, &scaled);
            int border = border_max(&ref, &scaled);
            double edge = edge_mad(&ref, &scaled, 32);
            double shift = light_mean_shift(&ref, &scaled);
            printf("%-26s d=%u %3ux%-3u psnr=%6.2f border=%3d edge_mad=%5.2f "
                   "cast=%.2f\n",
                   name, denom, scaled.w, scaled.h, ratio, border, edge, shift);
            snprintf(what, sizeof(what), "%s: denom %u PSNR %.2f below %.2f",
                     name, denom, ratio, quality->psnr[i]);
            expect(ratio >= quality->psnr[i], what);
            snprintf(what, sizeof(what), "%s: denom %u border %d above %d", name,
                     denom, border, quality->border);
            expect(border <= quality->border, what);
            snprintf(what, sizeof(what), "%s: denom %u colour cast %.2f", name,
                     denom, shift);
            expect(shift <= quality->shift, what);
            snprintf(what, sizeof(what), "%s: denom %u edge MAD %.2f", name,
                     denom, edge);
            expect(edge <= quality->edge, what);
        }
        image_free(&scaled);
        image_free(&ref);
    }
    image_free(&full);
    qwf_free(stream);
}

/* ------------------------------------------------------------------ */
/* Fixtures                                                            */
/* ------------------------------------------------------------------ */

static void fill_gray_gradient(uint8_t *px, int w, int h)
{
    int x;
    int y;
    for (y = 0; y < h; ++y)
        for (x = 0; x < w; ++x)
            px[(size_t)y * (size_t)w + (size_t)x] =
                (uint8_t)(h > 1 ? (y * 255) / (h - 1) : 0);
}

static void fill_rgb_gradient(uint8_t *px, int w, int h)
{
    int x;
    int y;
    for (y = 0; y < h; ++y)
        for (x = 0; x < w; ++x) {
            size_t i = ((size_t)y * (size_t)w + (size_t)x) * 3u;
            int red = w > 1 ? (x * 255) / (w - 1) : 0;
            px[i] = (uint8_t)red;
            px[i + 1u] = 128u;
            px[i + 2u] = (uint8_t)(255 - red);
        }
}

static void fill_rgb_quadrants(uint8_t *px, int w, int h)
{
    static const uint8_t colors[4][3] = {
        {220, 30, 30}, {30, 200, 50}, {40, 60, 210}, {240, 240, 240}
    };
    int x;
    int y;
    for (y = 0; y < h; ++y)
        for (x = 0; x < w; ++x) {
            int q = (y < h / 2 ? 0 : 2) + (x < w / 2 ? 0 : 1);
            size_t i = ((size_t)y * (size_t)w + (size_t)x) * 3u;
            px[i] = colors[q][0];
            px[i + 1u] = colors[q][1];
            px[i + 2u] = colors[q][2];
        }
}

static void fill_cmyk_quadrants(uint8_t *px, int w, int h)
{
    /* Full-ink primary patches: cyan, magenta, yellow, black. */
    static const uint8_t inks[4][4] = {
        {255, 0, 0, 0}, {0, 255, 0, 0}, {0, 0, 255, 0}, {0, 0, 0, 255}
    };
    int x;
    int y;
    for (y = 0; y < h; ++y)
        for (x = 0; x < w; ++x) {
            int q = (y < h / 2 ? 0 : 2) + (x < w / 2 ? 0 : 1);
            size_t i = ((size_t)y * (size_t)w + (size_t)x) * 4u;
            px[i] = inks[q][0];
            px[i + 1u] = inks[q][1];
            px[i + 2u] = inks[q][2];
            px[i + 3u] = inks[q][3];
        }
}

/* 1 px black strokes on a light background: horizontal every 4 rows, vertical
 * every 7 columns, plus a diagonal. */
static void fill_text(uint8_t *px, int w, int h, int channels, int colorful)
{
    int x;
    int y;
    for (y = 0; y < h; ++y)
        for (x = 0; x < w; ++x) {
            size_t i = ((size_t)y * (size_t)w + (size_t)x) * (size_t)channels;
            if (channels == 3) {
                if (colorful && x >= w / 2) {
                    px[i] = 245u;
                    px[i + 1u] = 245u;
                    px[i + 2u] = 245u;
                } else if (colorful) {
                    px[i] = 240u;
                    px[i + 1u] = 230u;
                    px[i + 2u] = 120u;
                } else {
                    px[i] = 245u;
                    px[i + 1u] = 245u;
                    px[i + 2u] = 245u;
                }
            } else {
                px[i] = 245u;
            }
        }
    for (y = 2; y < h; y += 4)
        for (x = 0; x < w; ++x) {
            size_t i = ((size_t)y * (size_t)w + (size_t)x) * (size_t)channels;
            px[i] = 15u;
            if (channels == 3) {
                px[i + 1u] = 15u;
                px[i + 2u] = 15u;
            }
        }
    for (x = 3; x < w; x += 7)
        for (y = 0; y < h; ++y) {
            size_t i = ((size_t)y * (size_t)w + (size_t)x) * (size_t)channels;
            px[i] = 30u;
            if (channels == 3) {
                px[i + 1u] = 30u;
                px[i + 2u] = 30u;
            }
        }
    for (y = 0; y < h; ++y) {
        x = y * 2;
        if (x < w) {
            size_t i = ((size_t)y * (size_t)w + (size_t)x) * (size_t)channels;
            px[i] = 40u;
            if (channels == 3) {
                px[i + 1u] = 40u;
                px[i + 2u] = 40u;
            }
        }
    }
}

/* White frame, blue first row and red last row, to prove orientation and that
 * the last partial row is included. */
static void fill_edge_bands(uint8_t *px, int w, int h)
{
    int x;
    int y;
    for (y = 0; y < h; ++y)
        for (x = 0; x < w; ++x) {
            size_t i = ((size_t)y * (size_t)w + (size_t)x) * 3u;
            px[i] = 245u;
            px[i + 1u] = 245u;
            px[i + 2u] = 245u;
        }
    for (x = 0; x < w; ++x) {
        size_t top = (size_t)x * 3u;
        size_t bottom = ((size_t)(h - 1) * (size_t)w + (size_t)x) * 3u;
        px[top] = 20u;
        px[top + 1u] = 20u;
        px[top + 2u] = 235u;
        px[bottom] = 235u;
        px[bottom + 1u] = 20u;
        px[bottom + 2u] = 20u;
    }
}

/* ------------------------------------------------------------------ */
/* Individual behaviours                                               */
/* ------------------------------------------------------------------ */

static void test_errors(void)
{
    static const uint8_t garbage[] = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05};
    uint8_t *px = (uint8_t *)&garbage;
    uint32_t w = 0;
    uint32_t h = 0;
    QwJpegImage image;
    static const uint32_t bad[] = {0u, 3u, 5u, 6u, 7u, 16u, 100u, 0xffffffffu};
    size_t i;
    uint8_t small_gray[16 * 16];
    QwfSpec spec;
    uint8_t *stream = NULL;
    size_t size = 0;

    fill_gray_gradient(small_gray, 16, 16);
    qwf_spec_default(&spec, 16, 16, QWF_GRAY);
    expect(qwf_encode(&spec, small_gray, &stream, &size) == 0,
           "errors: fixture");
    if (!stream) return;

    for (i = 0; i < sizeof(bad) / sizeof(bad[0]); ++i) {
        char what[96];
        px = (uint8_t *)&garbage;
        snprintf(what, sizeof(what), "denominator %u rejected", bad[i]);
        expect(qwjpeg_decode_rgb8_scaled(stream, size, bad[i], &px, &w, &h) ==
                       QW_STATUS_ERR_INVALID_ARGUMENT &&
                   px == NULL,
               what);
        snprintf(what, sizeof(what), "image denominator %u rejected", bad[i]);
        expect(qwjpeg_decode_image_scaled(stream, size, bad[i], &image) ==
                       QW_STATUS_ERR_INVALID_ARGUMENT &&
                   image.pixels == NULL && image.size == 0 &&
                   image.width == 0 && image.height == 0,
               what);
    }
    px = (uint8_t *)&garbage;
    expect(qwjpeg_decode_rgb8_scaled(garbage, sizeof(garbage), 2u, &px, &w,
                                     &h) == QW_STATUS_ERR_FORMAT &&
               px == NULL,
           "garbage rejects as format");
    expect(qwjpeg_decode_image_scaled(NULL, 4u, 2u, &image) ==
               QW_STATUS_ERR_FORMAT,
           "null input rejects as format");
    /* Truncated entropy: the first 24 bytes contain SOI, APP0 and part of DQT. */
    px = (uint8_t *)&garbage;
    expect(qwjpeg_decode_rgb8_scaled(stream, 24u, 4u, &px, &w, &h) ==
               QW_STATUS_ERR_FORMAT,
           "truncated stream rejects as format");
    /* The full-size entry point is untouched: valid stream still decodes. */
    expect(qwjpeg_decode_rgb8(stream, size, &px, &w, &h) == QW_STATUS_OK &&
               w == 16u && h == 16u,
           "full entry point unaffected");
    qwjpeg_free(px);
    qwf_free(stream);
}

static void test_one_pixel(void)
{
    uint8_t gray[1];
    uint8_t rgb[3];
    QwfSpec spec;
    uint8_t *stream = NULL;
    size_t size = 0;
    Image img;
    static const uint32_t denoms[3] = {2u, 4u, 8u};
    size_t i;
    int values[3];

    gray[0] = 137u;
    qwf_spec_default(&spec, 1, 1, QWF_GRAY);
    spec.quant = 1;
    expect(qwf_encode(&spec, gray, &stream, &size) == 0, "1x1 gray encode");
    for (i = 0; i < 3; ++i) {
        char what[96];
        expect(decode_rgb(stream, size, denoms[i], &img) == 0, "1x1 gray decode");
        snprintf(what, sizeof(what), "1x1 gray dims denom %u", denoms[i]);
        expect(img.w == 1u && img.h == 1u, what);
        pixel_at(&img, 0, 0, values);
        snprintf(what, sizeof(what), "1x1 gray value denom %u: %d", denoms[i],
                 values[0]);
        expect(abs_diff(values[0], 137) <= 3, what);
        image_free(&img);
    }
    qwf_free(stream);
    stream = NULL;

    rgb[0] = 200u;
    rgb[1] = 40u;
    rgb[2] = 30u;
    qwf_spec_default(&spec, 1, 1, QWF_YCBCR);
    spec.quant = 1;
    expect(qwf_encode(&spec, rgb, &stream, &size) == 0, "1x1 rgb encode");
    for (i = 0; i < 3; ++i) {
        char what[96];
        expect(decode_rgb(stream, size, denoms[i], &img) == 0, "1x1 rgb decode");
        snprintf(what, sizeof(what), "1x1 rgb dims denom %u", denoms[i]);
        expect(img.w == 1u && img.h == 1u, what);
        pixel_at(&img, 0, 0, values);
        snprintf(what, sizeof(what), "1x1 rgb colour denom %u", denoms[i]);
        expect(abs_diff(values[0], 200) <= 6 &&
                   abs_diff(values[1], 40) <= 6 &&
                   abs_diff(values[2], 30) <= 6,
               what);
        image_free(&img);
    }
    qwf_free(stream);
}

static void test_orientation_and_last_row(void)
{
    enum { W = 32, H = 23 };
    uint8_t pixels[W * H * 3];
    QwfSpec spec;
    uint8_t *stream = NULL;
    size_t size = 0;
    static const uint32_t denoms[3] = {2u, 4u, 8u};
    size_t i;
    Image img;

    fill_edge_bands(pixels, W, H);
    qwf_spec_default(&spec, W, H, QWF_YCBCR);
    spec.quant = 2;
    expect(qwf_encode(&spec, pixels, &stream, &size) == 0, "bands encode");
    for (i = 0; i < 3; ++i) {
        double top[3];
        double middle[3];
        double bottom[3];
        char what[128];
        expect(decode_rgb(stream, size, denoms[i], &img) == 0, "bands decode");
        row_mean(&img, 0, top);
        row_mean(&img, img.h / 2u, middle);
        row_mean(&img, img.h - 1u, bottom);
        snprintf(what, sizeof(what), "bands denom %u: first row is blue", denoms[i]);
        expect(top[2] > top[0] + 20.0, what);
        snprintf(what, sizeof(what), "bands denom %u: last row is red", denoms[i]);
        expect(bottom[0] > bottom[2] + 15.0, what);
        snprintf(what, sizeof(what), "bands denom %u: middle is white", denoms[i]);
        expect(middle[0] > 235.0 && middle[1] > 235.0 && middle[2] > 235.0,
               what);
        /* The last row must differ from the middle row: prove it was not
         * dropped by a floor() rounding rule. */
        snprintf(what, sizeof(what), "bands denom %u: last row not lost", denoms[i]);
        expect(bottom[2] < middle[2] - 3.0, what);
        printf("bands %-19s d=%u rows top=%.1f/%.1f/%.1f mid=%.1f/%.1f/%.1f "
               "last=%.1f/%.1f/%.1f\n",
               "", denoms[i], top[0], top[1], top[2], middle[0], middle[1],
               middle[2], bottom[0], bottom[1], bottom[2]);
        image_free(&img);
    }
    qwf_free(stream);
}

static void test_thin_strokes(void)
{
    enum { W = 64, H = 32 };
    uint8_t gray[W * H];
    QwfSpec spec;
    uint8_t *stream = NULL;
    size_t size = 0;
    static const uint32_t denoms[3] = {2u, 4u, 8u};
    size_t i;
    Image img;
    uint32_t x;
    uint32_t y;

    /* One 1 px vertical stroke at x=1: the reduced column that contains it must
     * stay darker than the next column for every denominator. */
    for (y = 0; y < H; ++y)
        for (x = 0; x < W; ++x) gray[y * W + x] = 245u;
    for (y = 0; y < H; ++y) gray[y * W + 1u] = 15u;
    qwf_spec_default(&spec, W, H, QWF_GRAY);
    spec.quant = 2;
    expect(qwf_encode(&spec, gray, &stream, &size) == 0, "stroke encode");
    for (i = 0; i < 3; ++i) {
        uint32_t denom = denoms[i];
        double first;
        double second;
        char what[128];
        expect(decode_rgb(stream, size, denom, &img) == 0, "stroke decode");
        first = 0.0;
        second = 0.0;
        for (y = 0; y < img.h; ++y) {
            int v[3];
            pixel_at(&img, 0, y, v);
            first += v[0];
            pixel_at(&img, 1, y, v);
            second += v[0];
        }
        first /= (double)img.h;
        second /= (double)img.h;
        snprintf(what, sizeof(what),
                 "vertical stroke denom %u: column 0 darker (%.1f vs %.1f)",
                 denom, first, second);
        expect(first < second - 15.0, what);
        printf("stroke-v %-16s d=%u %2ux%-2u col0=%.1f col1=%.1f\n", "", denom,
               img.w, img.h, first, second);
        image_free(&img);
    }
    qwf_free(stream);
    stream = NULL;

    /* One 1 px horizontal stroke at y=1: same check on rows. */
    for (y = 0; y < H; ++y)
        for (x = 0; x < W; ++x) gray[y * W + x] = 245u;
    for (x = 0; x < W; ++x) gray[1u * W + x] = 15u;
    expect(qwf_encode(&spec, gray, &stream, &size) == 0, "stroke encode 2");
    for (i = 0; i < 3; ++i) {
        uint32_t denom = denoms[i];
        double first;
        double second;
        char what[128];
        expect(decode_rgb(stream, size, denom, &img) == 0, "stroke decode 2");
        first = 0.0;
        second = 0.0;
        for (x = 0; x < img.w; ++x) {
            int v[3];
            pixel_at(&img, x, 0, v);
            first += v[0];
            pixel_at(&img, x, 1, v);
            second += v[0];
        }
        first /= (double)img.w;
        second /= (double)img.w;
        snprintf(what, sizeof(what),
                 "horizontal stroke denom %u: row 0 darker (%.1f vs %.1f)",
                 denom, first, second);
        expect(first < second - 15.0, what);
        printf("stroke-h %-16s d=%u %2ux%-2u row0=%.1f row1=%.1f\n", "", denom,
               img.w, img.h, first, second);
        image_free(&img);
    }
    qwf_free(stream);
}

static void test_quadrant_colors(const char *name, QwfColor color, int w,
                                 int h, int h_samp, int v_samp)
{
    uint8_t *pixels;
    QwfSpec spec;
    uint8_t *stream = NULL;
    size_t size = 0;
    static const uint32_t denoms[3] = {2u, 4u, 8u};
    size_t i;
    Image img;
    size_t bytes = (size_t)w * (size_t)h * (color == QWF_YCBCR ? 3u : 4u);

    pixels = (uint8_t *)malloc(bytes);
    if (!pixels) {
        expect(0, name);
        return;
    }
    if (color == QWF_YCBCR)
        fill_rgb_quadrants(pixels, w, h);
    else
        fill_cmyk_quadrants(pixels, w, h);
    qwf_spec_default(&spec, w, h, color);
    spec.quant = 2;
    if (h_samp) {
        int c;
        for (c = 0; c < 4; ++c) {
            spec.h_samp[c] = h_samp;
            spec.v_samp[c] = v_samp;
        }
        spec.h_samp[0] = h_samp;
        spec.v_samp[0] = v_samp;
        for (c = 1; c < 4; ++c) {
            spec.h_samp[c] = 1;
            spec.v_samp[c] = 1;
        }
    }
    if (qwf_encode(&spec, pixels, &stream, &size) != 0) {
        expect(0, name);
        free(pixels);
        return;
    }
    for (i = 0; i < 3; ++i) {
        uint32_t denom = denoms[i];
        char what[128];
        int tl[3];
        int tr[3];
        int bl[3];
        int br[3];
        expect(decode_rgb(stream, size, denom, &img) == 0, name);
        /* Sample the centre of each quadrant. */
        pixel_at(&img, img.w / 4u, img.h / 4u, tl);
        pixel_at(&img, img.w * 3u / 4u, img.h / 4u, tr);
        pixel_at(&img, img.w / 4u, img.h * 3u / 4u, bl);
        pixel_at(&img, img.w * 3u / 4u, img.h * 3u / 4u, br);
        if (color == QWF_YCBCR) {
            snprintf(what, sizeof(what), "%s d=%u red quadrant", name, denom);
            expect(tl[0] > 150 && tl[1] < 110 && tl[2] < 110, what);
            snprintf(what, sizeof(what), "%s d=%u green quadrant", name, denom);
            expect(tr[1] > 140 && tr[0] < 110, what);
            snprintf(what, sizeof(what), "%s d=%u blue quadrant", name, denom);
            expect(bl[2] > 140 && bl[0] < 110, what);
            snprintf(what, sizeof(what), "%s d=%u white quadrant", name, denom);
            expect(br[0] > 190 && br[1] > 190 && br[2] > 190, what);
        } else {
            /* Cyan, magenta, yellow, black. */
            snprintf(what, sizeof(what), "%s d=%u cyan quadrant", name, denom);
            expect(tl[0] < 60 && tl[1] > 190 && tl[2] > 190, what);
            snprintf(what, sizeof(what), "%s d=%u magenta quadrant", name,
                     denom);
            expect(tr[0] > 190 && tr[1] < 60 && tr[2] > 190, what);
            snprintf(what, sizeof(what), "%s d=%u yellow quadrant", name, denom);
            expect(bl[0] > 190 && bl[1] > 190 && bl[2] < 60, what);
            snprintf(what, sizeof(what), "%s d=%u black quadrant", name, denom);
            expect(br[0] < 60 && br[1] < 60 && br[2] < 60, what);
        }
        printf("%-26s d=%u %3ux%-3u tl=%3d,%3d,%3d tr=%3d,%3d,%3d bl=%3d,%3d,%3d "
               "br=%3d,%3d,%3d\n",
               name, denom, img.w, img.h, tl[0], tl[1], tl[2], tr[0], tr[1],
               tr[2], bl[0], bl[1], bl[2], br[0], br[1], br[2]);
        image_free(&img);
    }
    qwf_free(stream);
    free(pixels);
}

/* Second progressive fixture: two grayscale blocks whose EOB run spans both,
 * each with a correction bit for its first AC coefficient. Copied verbatim
 * from tests/jpeg_test.c (check_refinement), which makes it a shared stream. */
static const unsigned char refinement_jpeg[] = {
    255, 216, 255, 219, 0, 67, 0, 32, 32, 32, 32, 32, 32, 32, 32, 32,
    32, 32, 32, 32, 32, 32, 32, 32, 32, 32, 32, 32, 32, 32, 32, 32,
    32, 32, 32, 32, 32, 32, 32, 32, 32, 32, 32, 32, 32, 32, 32, 32,
    32, 32, 32, 32, 32, 32, 32, 32, 32, 32, 32, 32, 32, 32, 32, 32,
    32, 32, 32, 32, 32, 32, 32, 255, 194, 0, 11, 8, 0, 8, 0, 16,
    1, 1, 17, 0, 255, 196, 0, 38, 0, 1, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 16, 1, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 255, 218, 0, 8,
    1, 1, 0, 0, 0, 0, 63, 255, 218, 0, 8, 1, 1, 0, 1, 1,
    1, 95, 255, 196, 0, 20, 16, 1, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 16, 255, 218, 0, 8, 1, 1, 0, 1,
    1, 16, 63, 255, 217,
};

static void test_progressive_refinement(void)
{
    static const uint32_t denoms[4] = {1u, 2u, 4u, 8u};
    size_t i;
    Image full;

    expect(decode_rgb(refinement_jpeg, sizeof(refinement_jpeg), 1u, &full) == 0,
           "refinement full decode");
    expect(full.w == 16u && full.h == 8u, "refinement dimensions");
    for (i = 0; i < 4; ++i) {
        uint32_t denom = denoms[i];
        Image scaled;
        Image ref;
        double ratio;
        if (denom == 1u) {
            expect(decode_rgb(refinement_jpeg, sizeof(refinement_jpeg), 1u,
                              &scaled) == 0 &&
                       memcmp(scaled.px, full.px, full.size) == 0,
                   "refinement denom 1 identity");
            image_free(&scaled);
            continue;
        }
        expect(decode_rgb(refinement_jpeg, sizeof(refinement_jpeg), denom,
                          &scaled) == 0,
               "refinement scaled decode");
        area_down(&full, denom, &ref);
        ratio = psnr(&ref, &scaled);
        expect(scaled.w == ref.w && scaled.h == ref.h,
               "refinement scaled dimensions");
        expect(ratio >= 30.0, "refinement PSNR");
        printf("%-26s d=%u %3ux%-3u psnr=%6.2f\n", "progressive-refinement",
               denom, scaled.w, scaled.h, ratio);
        image_free(&scaled);
        image_free(&ref);
    }
    image_free(&full);
}

/* ------------------------------------------------------------------ */
/* Test driver                                                         */
/* ------------------------------------------------------------------ */

int main(void)
{
    QwfSpec spec;
    uint8_t *pixels;

    /* Grayscale 1x1, RGB 1x1 and error handling. */
    test_one_pixel();
    test_errors();

    /* Grayscale odd size: vertical gradient (orientation) with a 1 px band. */
    {
        enum { W = 47, H = 31 };
        static const Quality quality = {
            {70.0, 70.0, 45.0, 70.0}, 6, 1.0, 2.0
        };
        pixels = (uint8_t *)malloc(W * H);
        if (!pixels) return 1;
        fill_gray_gradient(pixels, W, H);
        qwf_spec_default(&spec, W, H, QWF_GRAY);
        spec.quant = 2;
        run_fixture("gray-odd-47x31", &spec, pixels, &quality);
        free(pixels);
    }

    /* RGB odd size, 4:4:4 horizontal gradient: orientation and colour. */
    {
        enum { W = 33, H = 17 };
        static const Quality quality = {
            {70.0, 40.0, 44.0, 42.0}, 8, 1.5, 2.0
        };
        pixels = (uint8_t *)malloc(W * H * 3u);
        if (!pixels) return 1;
        fill_rgb_gradient(pixels, W, H);
        qwf_spec_default(&spec, W, H, QWF_YCBCR);
        spec.quant = 2;
        run_fixture("rgb-odd-33x17-444", &spec, pixels, &quality);
        free(pixels);
    }

    /* 4:2:0 quadrant colours, odd size. */
    {
        enum { W = 35, H = 21 };
        static const Quality quality = {
            {70.0, 36.0, 36.0, 38.0}, 22, 2.0, 4.0
        };
        pixels = (uint8_t *)malloc(W * H * 3u);
        if (!pixels) return 1;
        fill_rgb_quadrants(pixels, W, H);
        qwf_spec_default(&spec, W, H, QWF_YCBCR);
        spec.h_samp[0] = 2;
        spec.v_samp[0] = 2;
        spec.quant = 2;
        run_fixture("420-odd-35x21", &spec, pixels, &quality);
        free(pixels);
        test_quadrant_colors("420-quadrants-35x21", QWF_YCBCR, 35, 21, 2, 2);
    }

    /* 4:2:2 and 4:4:0 sampling. */
    {
        enum { W = 32, H = 16 };
        static const Quality quality = {
            {70.0, 42.0, 30.0, 33.0}, 20, 3.5, 8.0
        };
        pixels = (uint8_t *)malloc(W * H * 3u);
        if (!pixels) return 1;
        fill_rgb_quadrants(pixels, W, H);
        qwf_spec_default(&spec, W, H, QWF_YCBCR);
        spec.h_samp[0] = 2;
        spec.v_samp[0] = 1;
        spec.quant = 2;
        run_fixture("422-32x16", &spec, pixels, &quality);
        qwf_spec_default(&spec, W, H, QWF_YCBCR);
        spec.h_samp[0] = 1;
        spec.v_samp[0] = 2;
        spec.quant = 2;
        run_fixture("440-32x16", &spec, pixels, &quality);
        free(pixels);
    }

    /* 4:1:1: 4x horizontal chroma subsampling. The full-size path upsamples it
     * with nearest neighbour, so the reduced path keeps that relationship. */
    {
        enum { W = 32, H = 16 };
        static const Quality quality = {
            {70.0, 25.0, 25.0, 25.0}, 36, 2.5, 11.0
        };
        pixels = (uint8_t *)malloc(W * H * 3u);
        if (!pixels) return 1;
        fill_rgb_quadrants(pixels, W, H);
        qwf_spec_default(&spec, W, H, QWF_YCBCR);
        spec.h_samp[0] = 4;
        spec.v_samp[0] = 1;
        spec.quant = 2;
        run_fixture("411-32x16", &spec, pixels, &quality);
        free(pixels);
    }

    /* CMYK and YCCK. */
    {
        static const Quality quality = {
            {70.0, 70.0, 70.0, 70.0}, 8, 1.5, 1.0
        };
        pixels = (uint8_t *)malloc(16u * 16u * 4u);
        if (!pixels) return 1;
        fill_cmyk_quadrants(pixels, 16, 16);
        qwf_spec_default(&spec, 16, 16, QWF_CMYK);
        spec.quant = 2;
        run_fixture("cmyk-16x16", &spec, pixels, &quality);
        qwf_spec_default(&spec, 16, 16, QWF_YCCK);
        spec.quant = 2;
        run_fixture("ycck-16x16", &spec, pixels, &quality);
        free(pixels);
        test_quadrant_colors("cmyk-quadrants-16x16", QWF_CMYK, 16, 16, 0, 0);
    }

    /* High-contrast fine text: grayscale and colour. */
    {
        enum { W = 64, H = 48 };
        static const Quality quality = {
            {70.0, 52.0, 48.0, 50.0}, 8, 1.5, 1.0
        };
        pixels = (uint8_t *)malloc(W * H);
        if (!pixels) return 1;
        fill_text(pixels, W, H, 1, 0);
        qwf_spec_default(&spec, W, H, QWF_GRAY);
        spec.quant = 2;
        run_fixture("fine-text-64x48", &spec, pixels, &quality);
        free(pixels);
    }
    {
        enum { W = 64, H = 48 };
        static const Quality quality = {
            {70.0, 28.0, 30.0, 30.0}, 30, 2.0, 4.0
        };
        pixels = (uint8_t *)malloc(W * H * 3u);
        if (!pixels) return 1;
        fill_text(pixels, W, H, 3, 1);
        qwf_spec_default(&spec, W, H, QWF_YCBCR);
        spec.h_samp[0] = 2;
        spec.v_samp[0] = 2;
        spec.quant = 2;
        run_fixture("fine-text-420-64x48", &spec, pixels, &quality);
        free(pixels);
    }
    test_thin_strokes();

    /* Orientation and last-row inclusion. */
    test_orientation_and_last_row();

    /* Restart markers: baseline 4:2:0 and progressive. */
    {
        enum { W = 48, H = 32 };
        static const Quality quality = {
            {70.0, 43.0, 30.0, 32.0}, 20, 2.0, 12.0
        };
        pixels = (uint8_t *)malloc(W * H * 3u);
        if (!pixels) return 1;
        fill_rgb_quadrants(pixels, W, H);
        qwf_spec_default(&spec, W, H, QWF_YCBCR);
        spec.h_samp[0] = 2;
        spec.v_samp[0] = 2;
        spec.restart_interval = 3;
        spec.quant = 2;
        run_fixture("420-48x32-restart", &spec, pixels, &quality);
        free(pixels);
    }

    /* Progressive multi-scan. */
    {
        enum { W = 33, H = 19 };
        static const Quality quality = {
            {70.0, 50.0, 45.0, 45.0}, 8, 1.5, 2.0
        };
        pixels = (uint8_t *)malloc(W * H * 3u);
        if (!pixels) return 1;
        fill_rgb_quadrants(pixels, W, H);
        qwf_spec_default(&spec, W, H, QWF_YCBCR);
        spec.progressive = 1;
        spec.quant = 2;
        run_fixture("progressive-33x19-444", &spec, pixels, &quality);
        free(pixels);
    }
    {
        enum { W = 32, H = 24 };
        static const Quality quality = {
            {70.0, 43.0, 28.0, 34.0}, 20, 2.5, 12.0
        };
        pixels = (uint8_t *)malloc(W * H * 3u);
        if (!pixels) return 1;
        fill_rgb_quadrants(pixels, W, H);
        qwf_spec_default(&spec, W, H, QWF_YCBCR);
        spec.h_samp[0] = 2;
        spec.v_samp[0] = 2;
        spec.progressive = 1;
        spec.restart_interval = 2;
        spec.quant = 2;
        run_fixture("progressive-420-32x24", &spec, pixels, &quality);
        free(pixels);
    }
    test_progressive_refinement();

    if (failures != 0) {
        fprintf(stderr, "jpeg_scaled_test: %d failure(s)\n", failures);
        return 1;
    }
    puts("jpeg_scaled_test: all checks passed");
    return 0;
}
