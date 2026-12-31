/* Public stream/region API tests: mappings, baseline/progressive,
 * coefficient vs output-accumulator paths, session resume/zero-read plan,
 * budgets, cancellation and malformed-input injection. */
#include "quirewise/jpeg/jpeg.h"
#include "quirewise/types/status.h"
#include "jpeg_fixture.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int failures = 0;

#define CHECK(cond, msg)                                                     \
    do {                                                                     \
        if (!(cond)) {                                                       \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, msg);    \
            ++failures;                                                      \
        }                                                                    \
    } while (0)

typedef struct MemReader {
    const uint8_t *data;
    size_t size;
    size_t total_size;
    uint64_t reads;
    uint64_t bytes;
    uint64_t cancel_at;
    int short_read;
    int fail_status;
    size_t short_once;
} MemReader;

static QwStatus mem_read(void *user, uint64_t offset, uint8_t *dst, size_t size,
                         size_t *out_read)
{
    MemReader *m = (MemReader *)user;
    size_t got;
    *out_read = 0;
    m->reads++;
    if (m->fail_status != 0) return (QwStatus)m->fail_status;
    if (offset > m->total_size || (uint64_t)size > m->total_size - offset)
        return QW_STATUS_ERR_IO;
    got = size;
    if (m->short_read) {
        m->short_read = 0;
        if (got > 0u) got--;
        memcpy(dst, m->data + (size_t)offset, got);
        m->bytes += got;
        *out_read = got;
        return QW_STATUS_OK;
    }
    memcpy(dst, m->data + (size_t)offset, got);
    m->bytes += got;
    *out_read = got;
    return QW_STATUS_OK;
}

static int mem_cancel(void *user)
{
    MemReader *m = (MemReader *)user;
    return m->cancel_at != 0u && m->bytes >= m->cancel_at;
}

static void reader_init(MemReader *m, const uint8_t *data, size_t size)
{
    memset(m, 0, sizeof(*m));
    m->data = data;
    m->size = size;
    m->total_size = size;
}

static void options_init(QwJpegStreamOptions *o, MemReader *m,
                         uint32_t width, uint32_t height)
{
    memset(o, 0, sizeof(*o));
    o->struct_size = sizeof(*o);
    o->read_at = mem_read;
    o->user = m;
    o->cancel = mem_cancel;
    o->cancel_user = m;
    o->total_size = m->total_size;
    o->x = 0u;
    o->y = 0u;
    o->width = width;
    o->height = height;
    o->sampling = 0u;
}

static void pattern_rgb(uint8_t *p, int w, int h)
{
    int x, y;
    for (y = 0; y < h; ++y) {
        for (x = 0; x < w; ++x) {
            uint8_t *q = p + ((size_t)y * (size_t)w + (size_t)x) * 3u;
            q[0] = (uint8_t)((3 * x + 5 * y + 17) & 255);
            q[1] = (uint8_t)((7 * x - 3 * y + 41) & 255);
            q[2] = (uint8_t)(((x ^ y) + 97) & 255);
        }
    }
}

static void pattern_gray(uint8_t *p, int w, int h)
{
    int x, y;
    for (y = 0; y < h; ++y)
        for (x = 0; x < w; ++x)
            p[(size_t)y * (size_t)w + (size_t)x] =
                (uint8_t)((x * 5 + y * 3 + (x ^ (y * 7))) & 255);
}

static int encode_case(QwfColor color, int w, int h, int hs, int vs, int restart,
                       int progressive, uint8_t **out, size_t *out_size)
{
    QwfSpec spec;
    uint8_t *samples;
    size_t count = (size_t)w * (size_t)h * (color == QWF_GRAY ? 1u : 3u);
    int c, rc;
    qwf_spec_default(&spec, w, h, color);
    spec.quant = 2;
    spec.restart_interval = restart;
    spec.progressive = progressive;
    if (color == QWF_YCBCR) {
        spec.h_samp[0] = hs;
        spec.v_samp[0] = vs;
        spec.h_samp[1] = spec.h_samp[2] = 1;
        spec.v_samp[1] = spec.v_samp[2] = 1;
    }
    (void)c;
    samples = (uint8_t *)malloc(count);
    if (samples == NULL) return -1;
    if (color == QWF_GRAY) pattern_gray(samples, w, h);
    else pattern_rgb(samples, w, h);
    rc = qwf_encode(&spec, samples, out, out_size);
    free(samples);
    return rc;
}

static int near_src(uint32_t index, uint32_t source, uint32_t target)
{
    uint64_t v = ((uint64_t)2u * index + 1u) * (uint64_t)source /
                 ((uint64_t)2u * target);
    return v >= source ? (int)(source - 1u) : (int)v;
}

static int max_cmp_rgba_ref(const uint8_t *rgba, const uint8_t *ref_rgb,
                            int w, int h)
{
    int x, y, maxd = 0;
    for (y = 0; y < h; ++y) {
        for (x = 0; x < w; ++x) {
            const uint8_t *a = rgba + ((size_t)y * (size_t)w + x) * 4u;
            const uint8_t *b = ref_rgb + ((size_t)y * (size_t)w + x) * 3u;
            int i;
            if (a[3] != 255u) return 255;
            for (i = 0; i < 3; ++i) {
                int d = (int)a[i] - (int)b[i];
                if (d < 0) d = -d;
                if (d > maxd) maxd = d;
            }
        }
    }
    return maxd;
}

static void test_baseline_full_crop_gray(void)
{
    uint8_t *jpg = NULL, *rgb = NULL, *gray_rgb = NULL;
    uint32_t rw = 0u, rh = 0u;
    size_t size = 0u, gsize = 0u;
    uint8_t rgba[128 * 64 * 4];
    uint8_t got[128 * 64 * 4];
    MemReader mem;
    QwJpegStreamOptions opt;
    QwJpegStreamStats st;
    QwJpegStreamProbe pr;
    QwStatus s;
    int i, x, y;

    CHECK(encode_case(QWF_YCBCR, 97, 73, 2, 2, 5, 0, &jpg, &size) == 0,
          "baseline fixture encode");
    CHECK(qwjpeg_decode_rgb8(jpg, size, &rgb, &rw, &rh) == QW_STATUS_OK &&
          rw == 97u && rh == 73u, "whole-buffer reference decode");

    reader_init(&mem, jpg, size);
    options_init(&opt, &mem, 97u, 73u);
    s = qwjpeg_decode_region_stream(&opt, rgba, 97u * 73u * 4u, &st);
    CHECK(s == QW_STATUS_OK && st.path == QW_JPEG_STREAM_PATH_SEQUENTIAL_SCAN &&
          st.output_pixels == 97u * 73u && st.bytes_read == size,
          "baseline full stream decode");
    CHECK(max_cmp_rgba_ref(rgba, rgb, 97, 73) == 0,
          "baseline full stream byte-exact vs whole-buffer");
    CHECK(st.source_rows_scanned == 73u &&
          st.working_bytes > 0u && st.working_bytes == st.peak_work_bytes,
          "baseline stats");

    /* 1:1 crop with origin not aligned to MCU/block boundaries. */
    reader_init(&mem, jpg, size);
    options_init(&opt, &mem, 23u, 19u);
    opt.x = 17u; opt.y = 11u;
    s = qwjpeg_decode_region_stream(&opt, rgba, 23u * 19u * 4u, &st);
    CHECK(s == QW_STATUS_OK, "crop decode");
    {
        int ok = 1, maxd = 0;
        for (y = 0; y < 19; ++y) {
            for (x = 0; x < 23; ++x) {
                const uint8_t *a = rgba + ((size_t)y * 23u + x) * 4u;
                const uint8_t *b = rgb + (((size_t)(y + 11) * 97u + (x + 17)) * 3u);
                for (i = 0; i < 3; ++i) {
                    int d = (int)a[i] - (int)b[i];
                    if (d < 0) d = -d;
                    if (d > maxd) maxd = d;
                }
                if (a[3] != 255u) ok = 0;
            }
        }
        CHECK(ok && maxd == 0, "baseline crop exact");
    }

    /* Nearest window scaling to a non-integral size. */
    reader_init(&mem, jpg, size);
    options_init(&opt, &mem, 31u, 25u);
    opt.x = 5u; opt.y = 7u;
    opt.out_width = 17u; opt.out_height = 13u; opt.sampling = 1u;
    s = qwjpeg_decode_region_stream(&opt, got, 17u * 13u * 4u, &st);
    CHECK(s == QW_STATUS_OK, "nearest scaled window decode");
    {
        int maxd = 0;
        for (y = 0; y < 13; ++y) {
            int sy = 7 + near_src((uint32_t)y, 25u, 13u);
            for (x = 0; x < 17; ++x) {
                int sx = 5 + near_src((uint32_t)x, 31u, 17u);
                const uint8_t *a = got + ((size_t)y * 17u + x) * 4u;
                const uint8_t *b = rgb + ((size_t)sy * 97u + sx) * 3u;
                for (i = 0; i < 3; ++i) {
                    int d = (int)a[i] - (int)b[i];
                    if (d < 0) d = -d;
                    if (d > maxd) maxd = d;
                }
            }
        }
        CHECK(maxd == 0, "nearest scaled window exact");
    }

    /* Rational full-image sampling with negative origin and transparent
     * padding; out_w/out_h larger than the scaled image. */
    reader_init(&mem, jpg, size);
    options_init(&opt, &mem, 97u, 73u);
    opt.sampling = 2u;
    opt.out_width = 50u; opt.out_height = 40u;
    opt.scale_num = 1u; opt.scale_den = 3u;
    opt.scale_origin_x = -5; opt.scale_origin_y = -3;
    memset(got, 0x5a, 50u * 40u * 4u);
    s = qwjpeg_decode_region_stream(&opt, got, 50u * 40u * 4u, &st);
    CHECK(s == QW_STATUS_OK && st.path == QW_JPEG_STREAM_PATH_SEQUENTIAL_SCAN,
          "rational sampling decode");
    {
        int sw = (int)((97u * 1u + 1u) / 3u), sh = (int)((73u * 1u + 1u) / 3u);
        int maxd = 0, alpha_ok = 1;
        for (y = 0; y < 40; ++y) {
            int64_t sy_scaled = (int64_t)opt.scale_origin_y + y;
            for (x = 0; x < 50; ++x) {
                int64_t sx_scaled = (int64_t)opt.scale_origin_x + x;
                const uint8_t *a = got + ((size_t)y * 50u + x) * 4u;
                if (sy_scaled < 0 || sy_scaled >= sh || sx_scaled < 0 ||
                    sx_scaled >= sw) {
                    if (a[0] || a[1] || a[2] || a[3]) alpha_ok = 0;
                } else {
                    int sx = (int)(((2 * sx_scaled + 1) * 97) / (2 * sw));
                    int sy = (int)(((2 * sy_scaled + 1) * 73) / (2 * sh));
                    const uint8_t *b;
                    if (sx >= 97) sx = 96;
                    if (sy >= 73) sy = 72;
                    b = rgb + ((size_t)sy * 97u + sx) * 3u;
                    if (a[3] != 255u) alpha_ok = 0;
                    for (i = 0; i < 3; ++i) {
                        int d = (int)a[i] - (int)b[i];
                        if (d < 0) d = -d;
                        if (d > maxd) maxd = d;
                    }
                }
            }
        }
        CHECK(alpha_ok && maxd == 0, "rational sampling pixels and transparency");
    }

    qwf_free(jpg);
    jpg = NULL;
    /* Grayscale baseline with restart markers. */
    CHECK(encode_case(QWF_GRAY, 65, 47, 1, 1, 3, 0, &jpg, &gsize) == 0,
          "gray fixture encode");
    CHECK(qwjpeg_decode_rgb8(jpg, gsize, &gray_rgb, &rw, &rh) == QW_STATUS_OK,
          "gray whole-buffer reference");
    reader_init(&mem, jpg, gsize);
    options_init(&opt, &mem, 65u, 47u);
    s = qwjpeg_decode_region_stream(&opt, rgba, 65u * 47u * 4u, &st);
    CHECK(s == QW_STATUS_OK && max_cmp_rgba_ref(rgba, gray_rgb, 65, 47) == 0,
          "gray full stream exact");
    reader_init(&mem, jpg, gsize);
    options_init(&opt, &mem, 21u, 17u);
    opt.x = 9u; opt.y = 13u;
    s = qwjpeg_decode_region_stream(&opt, rgba, 21u * 17u * 4u, &st);
    CHECK(s == QW_STATUS_OK, "gray crop decode");
    {
        int maxd = 0;
        for (y = 0; y < 17; ++y)
            for (x = 0; x < 21; ++x) {
                const uint8_t *a = rgba + ((size_t)y * 21u + x) * 4u;
                const uint8_t *b = gray_rgb + (((size_t)(y + 13) * 65u + (x + 9)) * 3u);
                for (i = 0; i < 3; ++i) {
                    int d = (int)a[i] - (int)b[i];
                    if (d < 0) d = -d;
                    if (d > maxd) maxd = d;
                }
            }
        CHECK(maxd == 0, "gray crop exact");
    }
    /* Probe/fallback-free basics. */
    reader_init(&mem, jpg, gsize);
    options_init(&opt, &mem, 65u, 47u);
    s = qwjpeg_stream_probe(&opt, &pr);
    CHECK(s == QW_STATUS_OK && pr.supported && pr.color == QW_JPEG_STREAM_COLOR_GRAY &&
          pr.path == QW_JPEG_STREAM_PATH_SEQUENTIAL_SCAN, "gray probe");
    (void)pr;
    qwf_free(jpg);
    qwf_free(gray_rgb);
    free(rgb);
}

static void test_chroma_layouts(void)
{
    static const int samp[4][2] = { { 1, 1 }, { 2, 1 }, { 2, 2 }, { 2, 1 } };
    uint8_t *jpg = NULL, *rgb = NULL;
    uint32_t rw, rh;
    size_t size;
    uint8_t rgba[128 * 96 * 4];
    MemReader mem;
    QwJpegStreamOptions opt;
    QwJpegStreamStats st;
    int k;
    for (k = 0; k < 3; ++k) {
        int hs = samp[k][0], vs = samp[k][1];
        CHECK(encode_case(QWF_YCBCR, 89, 61, hs, vs, 0, 0, &jpg, &size) == 0,
              "layout encode");
        CHECK(qwjpeg_decode_rgb8(jpg, size, &rgb, &rw, &rh) == QW_STATUS_OK,
              "layout whole reference");
        reader_init(&mem, jpg, size);
        options_init(&opt, &mem, 89u, 61u);
        if (k == 0) { opt.sampling = 0u; }
        else { opt.sampling = 1u; }
        CHECK(qwjpeg_decode_region_stream(&opt, rgba, 89u * 61u * 4u, &st) ==
              QW_STATUS_OK && max_cmp_rgba_ref(rgba, rgb, 89, 61) == 0,
              "layout full stream exact");
        reader_init(&mem, jpg, size);
        options_init(&opt, &mem, 41u, 37u);
        opt.x = 13u; opt.y = 11u;
        CHECK(qwjpeg_decode_region_stream(&opt, rgba, 41u * 37u * 4u, &st) ==
              QW_STATUS_OK, "layout crop decode");
        {
            int x, y, i, maxd = 0;
            for (y = 0; y < 37; ++y)
                for (x = 0; x < 41; ++x) {
                    const uint8_t *a = rgba + ((size_t)y * 41u + x) * 4u;
                    const uint8_t *b = rgb + (((size_t)(y + 11) * 89u + (x + 13)) * 3u);
                    for (i = 0; i < 3; ++i) {
                        int d = (int)a[i] - (int)b[i];
                        if (d < 0) d = -d;
                        if (d > maxd) maxd = d;
                    }
                }
            CHECK(maxd == 0, "layout crop exact");
        }
        qwf_free(jpg);
        free(rgb);
    }
}

/* Compare a rational-scaled RGBA output with the full reference sampled by
 * the frozen integer formula. */
static void compare_rational(const QwJpegStreamStats *st, const uint8_t *got,
                             int out_w, int out_h, const uint8_t *ref,
                             int W, int H, uint32_t sw, uint32_t sh,
                             uint32_t num, uint32_t den, int64_t ox,
                             int64_t oy, int max_allowed, const char *label)
{
    int x, y, i, maxd = 0, alpha_ok = 1;
    (void)st;
    (void)num;
    (void)den;
    for (y = 0; y < out_h; ++y) {
        int64_t sy_s = oy + y;
        for (x = 0; x < out_w; ++x) {
            int64_t sx_s = ox + x;
            const uint8_t *a = got + ((size_t)y * (size_t)out_w + x) * 4u;
            if (sy_s < 0 || sy_s >= (int64_t)sh || sx_s < 0 ||
                sx_s >= (int64_t)sw) {
                if (a[0] || a[1] || a[2] || a[3]) alpha_ok = 0;
            } else {
                int64_t vx = ((2 * sx_s + 1) * (int64_t)W) /
                             ((int64_t)2 * (int64_t)sw);
                int64_t vy = ((2 * sy_s + 1) * (int64_t)H) /
                             ((int64_t)2 * (int64_t)sh);
                const uint8_t *b;
                if (vx >= W) vx = W - 1;
                if (vy >= H) vy = H - 1;
                b = ref + ((size_t)vy * (size_t)W + (size_t)vx) * 3u;
                if (a[3] != 255u) alpha_ok = 0;
                for (i = 0; i < 3; ++i) {
                    int d = (int)a[i] - (int)b[i];
                    if (d < 0) d = -d;
                    if (d > maxd) maxd = d;
                }
            }
        }
    }
    if (!alpha_ok || maxd > max_allowed) {
        fprintf(stderr, "FAIL %s: maxdiff=%d alpha_ok=%d\n", label, maxd,
                alpha_ok);
        ++failures;
    }
}

static void test_progressive_paths(void)
{
    uint8_t *jpg = NULL, *rgb = NULL;
    uint32_t rw, rh;
    size_t size;
    uint8_t rgba[256 * 192 * 4];
    uint8_t accum[64 * 48 * 4];
    MemReader mem;
    QwJpegStreamOptions opt;
    QwJpegStreamStats st;
    QwJpegStreamProbe pr;
    QwStatus s;
    int x, y, i, maxd;

    CHECK(encode_case(QWF_YCBCR, 193, 129, 2, 1, 0, 1, &jpg, &size) == 0,
          "progressive 422 fixture encode");
    CHECK(qwjpeg_decode_rgb8(jpg, size, &rgb, &rw, &rh) == QW_STATUS_OK,
          "progressive whole reference");
    reader_init(&mem, jpg, size);
    options_init(&opt, &mem, 193u, 129u);
    s = qwjpeg_decode_region_stream(&opt, rgba, 193u * 129u * 4u, &st);
    CHECK(s == QW_STATUS_OK && st.path == QW_JPEG_STREAM_PATH_PROGRESSIVE_COEFF &&
          st.progressive == 1u, "progressive coeff full decode");
    CHECK(max_cmp_rgba_ref(rgba, rgb, 193, 129) == 0,
          "progressive coeff full exact");

    reader_init(&mem, jpg, size);
    options_init(&opt, &mem, 41u, 37u);
    opt.x = 13u; opt.y = 11u;
    s = qwjpeg_decode_region_stream(&opt, rgba, 41u * 37u * 4u, &st);
    CHECK(s == QW_STATUS_OK && st.path == QW_JPEG_STREAM_PATH_PROGRESSIVE_COEFF,
          "progressive crop decode");
    {
        maxd = 0;
        for (y = 0; y < 37; ++y)
            for (x = 0; x < 41; ++x) {
                const uint8_t *a = rgba + ((size_t)y * 41u + x) * 4u;
                const uint8_t *b = rgb + (((size_t)(y + 11) * 193u + (x + 13)) * 3u);
                for (i = 0; i < 3; ++i) {
                    int d = (int)a[i] - (int)b[i];
                    if (d < 0) d = -d;
                    if (d > maxd) maxd = d;
                }
            }
        CHECK(maxd == 0, "progressive crop exact");
    }

    /* Force the accumulator path with a tight budget and a reduced output. */
    reader_init(&mem, jpg, size);
    options_init(&opt, &mem, 193u, 129u);
    opt.sampling = 2u;
    opt.scale_num = 1u; opt.scale_den = 4u;
    opt.out_width = 48u; opt.out_height = 32u;
    opt.max_working_bytes = 160000u;
    s = qwjpeg_stream_probe(&opt, &pr);
    CHECK(s == QW_STATUS_OK && pr.path == QW_JPEG_STREAM_PATH_PROGRESSIVE_ACCUMULATE,
          "accumulator path selected under budget");
    s = qwjpeg_decode_region_stream(&opt, accum, 48u * 32u * 4u, &st);
    CHECK(s == QW_STATUS_OK && st.path == QW_JPEG_STREAM_PATH_PROGRESSIVE_ACCUMULATE,
          "progressive accumulator decode");
    compare_rational(&st, accum, 48, 32, rgb, 193, 129, 48u, 32u, 1u, 4u,
                     0, 0, 1, "progressive accumulator vs reference formula");

    qwf_free(jpg);
    jpg = NULL;
    free(rgb);
    rgb = NULL;
    /* 4:4:4 progressive and 4:2:0 progressive exercise different slot counts. */
    {
        int k;
        static const int hh[2] = { 1, 2 };
        static const int vv[2] = { 1, 2 };
        for (k = 0; k < 2; ++k) {
            CHECK(encode_case(QWF_YCBCR, 129, 97, hh[k], vv[k], 0, 1, &jpg,
                              &size) == 0, "progressive layout encode");
            CHECK(qwjpeg_decode_rgb8(jpg, size, &rgb, &rw, &rh) == QW_STATUS_OK,
                  "progressive layout reference");
            reader_init(&mem, jpg, size);
            options_init(&opt, &mem, 129u, 97u);
            opt.sampling = 2u;
            opt.scale_num = 1u; opt.scale_den = 4u;
            opt.out_width = 32u; opt.out_height = 24u;
            opt.max_working_bytes = 180000u;
            s = qwjpeg_stream_probe(&opt, &pr);
            CHECK(s == QW_STATUS_OK, "layout accum probe");
            s = qwjpeg_decode_region_stream(&opt, accum, 32u * 24u * 4u, &st);
            CHECK(s == QW_STATUS_OK, "layout accum decode");
            compare_rational(&st, accum, 32, 24, rgb, 129, 97, 32u, 24u, 1u,
                             4u, 0, 0, 1, "progressive layout accum vs reference");
            qwf_free(jpg);
            free(rgb);
        }
    }
}

static void test_session_zero_read_and_resume(void)
{
    uint8_t *jpg = NULL, *rgb = NULL;
    uint32_t rw, rh;
    size_t size;
    uint8_t full[256 * 208 * 4];
    uint8_t crop[64 * 48 * 4];
    MemReader mem;
    QwJpegStreamOptions opt, cropopt;
    QwJpegStreamStats st;
    QwJpegStreamProbe p0, p1;
    QwJpegStreamSession *sess = NULL;
    uint64_t reads_before;
    QwStatus s;
    int x, y, i, maxd = 0;

    CHECK(encode_case(QWF_YCBCR, 257, 193, 2, 2, 0, 0, &jpg, &size) == 0,
          "session fixture encode");
    CHECK(qwjpeg_decode_rgb8(jpg, size, &rgb, &rw, &rh) == QW_STATUS_OK,
          "session whole reference");
    reader_init(&mem, jpg, size);
    options_init(&opt, &mem, 257u, 193u);
    s = qwjpeg_stream_session_create(&opt, &sess);
    CHECK(s == QW_STATUS_OK && sess != NULL, "session create");
    if (sess == NULL) { qwf_free(jpg); free(rgb); return; }

    /* session_plan must not call read_at at all. */
    options_init(&cropopt, &mem, 64u, 43u);
    cropopt.x = 100u; cropopt.y = 150u;
    reads_before = mem.reads;
    s = qwjpeg_stream_session_plan(sess, &cropopt, &p0);
    CHECK(s == QW_STATUS_OK && mem.reads == reads_before,
          "session_plan reads zero source bytes");
    CHECK(p0.supported && p0.path == QW_JPEG_STREAM_PATH_SEQUENTIAL_SCAN &&
          p0.out_width == 64u && p0.out_height == 43u &&
          p0.working_bytes > 0u, "session_plan fields");
    /* Compare against the reading probe. */
    s = qwjpeg_stream_probe(&cropopt, &p1);
    CHECK(s == QW_STATUS_OK && p1.working_bytes == p0.working_bytes &&
          p1.path == p0.path && p1.supported == p0.supported &&
          p1.out_width == p0.out_width && p1.out_height == p0.out_height,
          "session_plan matches stream_probe");

    /* First call: full image, creates row checkpoints. */
    options_init(&opt, &mem, 257u, 193u);
    s = qwjpeg_stream_session_decode(sess, &opt, full, 257u * 193u * 4u, &st);
    CHECK(s == QW_STATUS_OK && st.resumed == 0u && st.checkpoints > 0u &&
          st.index_bytes <= st.index_limit_bytes, "session first decode");
    CHECK(max_cmp_rgba_ref(full, rgb, 257, 193) == 0,
          "session full pixel exact");
    CHECK(st.checkpoints == (193u + 15u) / 16u, "one checkpoint per MCU row");

    /* Second call: bottom strip resumes from a row checkpoint without DRI. */
    memset(crop, 0, sizeof(crop));
    s = qwjpeg_stream_session_decode(sess, &cropopt, crop, 64u * 43u * 4u, &st);
    CHECK(s == QW_STATUS_OK, "session resumed crop decode");
    CHECK(st.resumed == 1u &&
          (st.flags & QW_JPEG_STREAM_FLAG_CHECKPOINT_RESUMED) != 0u &&
          st.resume_first_row >= 128u && st.resume_first_row <= 144u,
          "session resumed from nearest row checkpoint");
    CHECK(st.bytes_read < (uint64_t)size,
          "resumed call reads less than whole compressed stream");
    for (y = 0; y < 43; ++y)
        for (x = 0; x < 64; ++x) {
            const uint8_t *a = crop + ((size_t)y * 64u + x) * 4u;
            const uint8_t *b = rgb + (((size_t)(y + 150) * 257u + (x + 100)) * 3u);
            for (i = 0; i < 3; ++i) {
                int d = (int)a[i] - (int)b[i];
                if (d < 0) d = -d;
                if (d > maxd) maxd = d;
            }
        }
    CHECK(maxd == 0, "session resumed crop exact");

    qwjpeg_stream_session_close(sess);
    sess = NULL;
    qwf_free(jpg);
    jpg = NULL;
    /* Progressive source: plan is zero-read too, and decode still succeeds. */
    CHECK(encode_case(QWF_YCBCR, 65, 49, 2, 2, 0, 1, &jpg, &size) == 0,
          "progressive session encode");
    reader_init(&mem, jpg, size);
    options_init(&opt, &mem, 65u, 49u);
    s = qwjpeg_stream_session_create(&opt, &sess);
    CHECK(s == QW_STATUS_OK, "progressive session create");
    if (sess != NULL) {
        reads_before = mem.reads;
        s = qwjpeg_stream_session_plan(sess, &opt, &p0);
        CHECK(s == QW_STATUS_OK && mem.reads == reads_before &&
              p0.path == QW_JPEG_STREAM_PATH_PROGRESSIVE_COEFF,
              "progressive session_plan zero-read");
        s = qwjpeg_stream_session_decode(sess, &opt, full, 65u * 49u * 4u, &st);
        CHECK(s == QW_STATUS_OK && st.path == QW_JPEG_STREAM_PATH_PROGRESSIVE_COEFF,
              "progressive session decode");
        qwjpeg_stream_session_close(sess);
    }
    qwf_free(jpg);
    free(rgb);
}

static size_t find_marker(const uint8_t *d, size_t n, uint8_t want)
{
    size_t p = 2u;
    while (p + 4u <= n) {
        if (d[p] != 0xffu) return (size_t)-1;
        while (p < n && d[p] == 0xffu) ++p;
        if (p >= n) return (size_t)-1;
        {
            uint8_t m = d[p++];
            size_t len;
            if (m == 0xd9u) return (size_t)-1;
            if (m == 0xd8u || m == 0x01u) continue;
            if (p + 2u > n) return (size_t)-1;
            len = ((size_t)d[p] << 8) | d[p + 1u];
            if (len < 2u || p + len > n) return (size_t)-1;
            if (m == want) return p;
            if (m == 0xdau) return (size_t)-1;
            p += len;
        }
    }
    return (size_t)-1;
}

static void test_budgets_cancel_and_faults(void)
{
    uint8_t *jpg = NULL, *copy = NULL, *rgb = NULL;
    uint32_t rw = 0, rh = 0;
    size_t size = 0, total_blocks;
    uint8_t out[97 * 73 * 4];
    MemReader mem;
    QwJpegStreamOptions opt;
    QwJpegStreamStats st;
    QwJpegStreamProbe pr;
    QwStatus s;
    size_t mpos, i;

    CHECK(encode_case(QWF_YCBCR, 97, 73, 2, 2, 0, 0, &jpg, &size) == 0,
          "fault fixture encode");
    CHECK(qwjpeg_decode_rgb8(jpg, size, &rgb, &rw, &rh) == QW_STATUS_OK,
          "fault whole reference");
    total_blocks = (size_t)((97 + 15) / 16) * ((size_t)(73 + 15) / 16) * 6u;

    reader_init(&mem, jpg, size);
    options_init(&opt, &mem, 97u, 73u);
    s = qwjpeg_stream_probe(&opt, &pr);
    CHECK(s == QW_STATUS_OK && pr.working_bytes > 0u, "budget probe");
    memset(out, 0xa5, sizeof(out));
    mem.reads = 0u;
    opt.max_working_bytes = pr.working_bytes - 1u;
    s = qwjpeg_decode_region_stream(&opt, out, sizeof(out), &st);
    CHECK(s == QW_STATUS_ERR_RESOURCE_LIMIT && st.working_bytes == pr.working_bytes,
          "working one byte short is refused with required value");
    for (i = 0; i < sizeof(out); ++i) if (out[i] != 0xa5) { ++failures; break; }
    CHECK(i == sizeof(out), "refused call leaves caller output untouched");
    CHECK(st.source_blocks_decoded == 0u && st.source_mcus_scanned == 0u,
          "budget refusal happens before decoding");
    opt.max_working_bytes = 1u;
    s = qwjpeg_decode_region_stream(&opt, out, sizeof(out), &st);
    CHECK(s == QW_STATUS_ERR_RESOURCE_LIMIT, "one-byte budget refused");
    opt.max_working_bytes = 0u;

    mem.reads = 0u;
    options_init(&opt, &mem, 97u, 73u);
    opt.max_output_bytes = sizeof(out) - 1u;
    s = qwjpeg_decode_region_stream(&opt, out, sizeof(out), &st);
    CHECK(s == QW_STATUS_ERR_RESOURCE_LIMIT, "output budget refused");
    (!mem.reads) ? (void)0 : (void)mem.reads;
    for (i = 0; i < sizeof(out); ++i) if (out[i] != 0xa5) { ++failures; break; }
    CHECK(i == sizeof(out), "output budget refusal writes nothing");

    /* Exact working budget succeeds. */
    reader_init(&mem, jpg, size);
    options_init(&opt, &mem, 97u, 73u);
    opt.max_working_bytes = pr.working_bytes;
    s = qwjpeg_decode_region_stream(&opt, out, sizeof(out), &st);
    CHECK(s == QW_STATUS_OK && max_cmp_rgba_ref(out, rgb, 97, 73) == 0,
          "exact working budget succeeds");

    /* Short read is an IO error. */
    reader_init(&mem, jpg, size);
    mem.short_read = 1;
    options_init(&opt, &mem, 97u, 73u);
    s = qwjpeg_decode_region_stream(&opt, out, sizeof(out), &st);
    CHECK(s == QW_STATUS_ERR_IO, "short read reports IO");

    /* Truncated declared source is FORMAT. */
    reader_init(&mem, jpg, size * 2u / 3u);
    mem.data = jpg; mem.size = size; mem.total_size = size * 2u / 3u;
    options_init(&opt, &mem, 97u, 73u);
    s = qwjpeg_decode_region_stream(&opt, out, sizeof(out), &st);
    CHECK(s == QW_STATUS_ERR_FORMAT, "truncated stream is FORMAT");

    /* Cancellation in the middle of entropy decoding. */
    reader_init(&mem, jpg, size);
    mem.cancel_at = (uint64_t)size / 2u;
    options_init(&opt, &mem, 97u, 73u);
    s = qwjpeg_decode_region_stream(&opt, out, sizeof(out), &st);
    CHECK(s == QW_STATUS_ERR_CANCELLED, "mid-decode cancel returns CANCELLED");
    CHECK(st.source_blocks_decoded > 0u &&
          st.source_blocks_decoded < total_blocks,
          "cancel interrupts after some MCUs but before the whole scan");
    /* Next request on a clean reader still succeeds. */
    reader_init(&mem, jpg, size);
    options_init(&opt, &mem, 97u, 73u);
    s = qwjpeg_decode_region_stream(&opt, out, sizeof(out), &st);
    CHECK(s == QW_STATUS_OK && max_cmp_rgba_ref(out, rgb, 97, 73) == 0,
          "request after cancellation succeeds");

    /* Malformed Huffman table (oversubscribed code space). */
    copy = (uint8_t *)malloc(size);
    CHECK(copy != NULL, "copy allocation");
    if (copy != NULL) {
        memcpy(copy, jpg, size);
        mpos = find_marker(copy, size, 0xc4u);
        CHECK(mpos != (size_t)-1, "DHT marker found");
        if (mpos != (size_t)-1) {
            /* Length at mpos..mpos+1, payload[0]=spec, payload[1]=count[1]. */
            copy[mpos + 4u] = 0x00u;
            copy[mpos + 5u] = 0xffu;
            reader_init(&mem, copy, size);
            options_init(&opt, &mem, 97u, 73u);
            s = qwjpeg_stream_probe(&opt, &pr);
            CHECK(s == QW_STATUS_ERR_FORMAT, "bad DHT rejected by probe");
            reader_init(&mem, copy, size);
            options_init(&opt, &mem, 97u, 73u);
            s = qwjpeg_decode_region_stream(&opt, out, sizeof(out), &st);
            CHECK(s == QW_STATUS_ERR_FORMAT, "bad DHT rejected by decode");
        }
        free(copy);
    }

    /* Argument/overflow checks. */
    reader_init(&mem, jpg, size);
    options_init(&opt, &mem, 97u, 73u);
    opt.width = UINT32_MAX; opt.x = 1u;
    s = qwjpeg_decode_region_stream(&opt, out, sizeof(out), &st);
    CHECK(s == QW_STATUS_ERR_INVALID_ARGUMENT, "overflowing window rejected");
    reader_init(&mem, jpg, size);
    options_init(&opt, &mem, 97u, 73u);
    opt.out_width = UINT32_MAX; opt.out_height = UINT32_MAX;
    s = qwjpeg_decode_region_stream(&opt, out, sizeof(out), &st);
    CHECK(s != QW_STATUS_OK, "overflowing output geometry rejected");

    /* Unsupported CMYK is a clean fallback, not a decode failure. */
    {
        uint8_t *cmyk_jpg = NULL;
        size_t cmyk_size = 0u;
        QwfSpec spec;
        uint8_t cmyk_pixels[32 * 24 * 4];
        for (i = 0; i < sizeof(cmyk_pixels); ++i) cmyk_pixels[i] = (uint8_t)i;
        qwf_spec_default(&spec, 32, 24, QWF_CMYK);
        spec.quant = 2;
        CHECK(qwf_encode(&spec, cmyk_pixels, &cmyk_jpg, &cmyk_size) == 0,
              "CMYK fixture encode");
        if (cmyk_jpg != NULL) {
            reader_init(&mem, cmyk_jpg, cmyk_size);
            options_init(&opt, &mem, 32u, 24u);
            memset(&pr, 0, sizeof(pr));
            s = qwjpeg_stream_probe(&opt, &pr);
            CHECK(s == QW_STATUS_OK && pr.supported == 0u &&
                  pr.fallback == QW_JPEG_STREAM_FALLBACK_UNSUPPORTED_COMPONENTS,
                  "CMYK probe reports fallback");
            reader_init(&mem, cmyk_jpg, cmyk_size);
            options_init(&opt, &mem, 32u, 24u);
            s = qwjpeg_decode_region_stream(&opt, out, 32u * 24u * 4u, &st);
            CHECK(s == QW_STATUS_ERR_UNSUPPORTED &&
                  st.fallback == QW_JPEG_STREAM_FALLBACK_UNSUPPORTED_COMPONENTS,
                  "CMYK stream decode returns UNSUPPORTED + fallback");
            qwf_free(cmyk_jpg);
        }
    }
    qwf_free(jpg);
    free(rgb);
    (void)mem_cancel;
}

/* M7 LIMITED JPEG package limits: 12-bit precision, arithmetic coding and
 * lossless coding are valid-but-not-native stream sources.  The stream probe
 * must return OK with supported==0 and a stable fallback code (precision vs
 * coding), the region decoder must return UNSUPPORTED + fallback without
 * touching the caller output, and the whole-buffer decoder must reject the
 * same bytes without publishing pixels.  Fixtures are the normal baseline
 * stream with only the SOF marker / precision byte patched (valid framing, no
 * entropy decode is attempted for these modes). */
static void test_unsupported_coding_diagnostics(void)
{
    static const struct {
        const char *name;
        uint8_t marker;
        uint8_t precision;
        uint32_t fallback;
    } cases[] = {
        {"12-bit SOF0", 0xc0u, 12u,
         QW_JPEG_STREAM_FALLBACK_UNSUPPORTED_PRECISION},
        {"arithmetic SOF9", 0xc9u, 8u,
         QW_JPEG_STREAM_FALLBACK_UNSUPPORTED_CODING},
        {"lossless SOF3", 0xc3u, 8u,
         QW_JPEG_STREAM_FALLBACK_UNSUPPORTED_CODING},
    };
    uint8_t *base = NULL;
    size_t base_size = 0u, i;

    CHECK(encode_case(QWF_YCBCR, 16, 12, 1, 1, 0, 0, &base, &base_size) == 0,
          "unsupported-mode base fixture encode");
    if (base == NULL) return;
    for (i = 0u; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        uint8_t *jpg = (uint8_t *)malloc(base_size);
        size_t sof;
        MemReader mem;
        QwJpegStreamOptions opt;
        QwJpegStreamProbe pr;
        QwJpegStreamStats st;
        uint8_t out[16u * 12u * 4u];
        uint8_t *rgb = NULL;
        uint32_t rw = 0u, rh = 0u;
        QwStatus s;
        size_t k;
        int untouched = 1;

        CHECK(jpg != NULL, "unsupported-mode copy allocated");
        if (jpg == NULL) continue;
        memcpy(jpg, base, base_size);
        sof = find_marker(jpg, base_size, 0xc0u);
        CHECK(sof != (size_t)-1 && sof + 3u < base_size,
              "baseline SOF0 located");
        if (sof == (size_t)-1 || sof + 3u >= base_size) {
            free(jpg);
            continue;
        }
        jpg[sof - 1u] = cases[i].marker;      /* marker byte after 0xFF */
        jpg[sof + 2u] = cases[i].precision;   /* SOF precision */

        reader_init(&mem, jpg, base_size);
        options_init(&opt, &mem, 16u, 12u);
        memset(&pr, 0, sizeof(pr));
        s = qwjpeg_stream_probe(&opt, &pr);
        CHECK(s == QW_STATUS_OK && pr.supported == 0u &&
                  pr.fallback == cases[i].fallback && pr.width == 16u &&
                  pr.height == 12u,
              cases[i].name);

        memset(out, 0xa5, sizeof(out));
        reader_init(&mem, jpg, base_size);
        options_init(&opt, &mem, 16u, 12u);
        memset(&st, 0, sizeof(st));
        s = qwjpeg_decode_region_stream(&opt, out, sizeof(out), &st);
        CHECK(s == QW_STATUS_ERR_UNSUPPORTED &&
                  st.fallback == cases[i].fallback,
              "unsupported mode region decode returns UNSUPPORTED + fallback");
        for (k = 0u; k < sizeof(out); ++k) {
            if (out[k] != 0xa5u) {
                untouched = 0;
                break;
            }
        }
        CHECK(untouched, "unsupported mode leaves caller output untouched");

        s = qwjpeg_decode_rgb8(jpg, base_size, &rgb, &rw, &rh);
        CHECK(s != QW_STATUS_OK && rgb == NULL,
              "whole-buffer decode rejects unsupported mode");
        qwjpeg_free(rgb);
        free(jpg);
    }
    qwf_free(base);
}

int main(void)
{
    test_baseline_full_crop_gray();
    test_chroma_layouts();
    test_progressive_paths();
    test_session_zero_read_and_resume();
    test_budgets_cancel_and_faults();
    test_unsupported_coding_diagnostics();
    if (failures != 0) {
        fprintf(stderr, "%d stream test failure(s)\n", failures);
        return 1;
    }
    printf("jpeg_stream_test: all checks passed\n");
    return 0;
}
