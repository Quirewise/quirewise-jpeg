/* Test-only JPEG writer; see jpeg_fixture.h. */
#include "jpeg_fixture.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define QWF_MAX_COMPONENTS 4

static const int qwf_zigzag[64] = {
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5,
    12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63
};

/* ITU-T T.81 Annex K.3/K.4 default luminance tables. */
static const uint8_t qwf_dc_bits[17] = {0, 0, 1, 5, 1, 1, 1, 1, 1, 1,
                                        0, 0, 0, 0, 0, 0, 0};
static const uint8_t qwf_dc_vals[12] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11};
static const uint8_t qwf_ac_bits[17] = {0, 0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4,
                                        0, 0, 1, 125};
static const uint8_t qwf_ac_vals[162] = {
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06,
    0x13, 0x51, 0x61, 0x07, 0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08,
    0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0, 0x24, 0x33, 0x62, 0x72,
    0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28,
    0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45,
    0x46, 0x47, 0x48, 0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59,
    0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6a, 0x73, 0x74, 0x75,
    0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
    0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3,
    0xa4, 0xa5, 0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6,
    0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9,
    0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
    0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4,
    0xf5, 0xf6, 0xf7, 0xf8, 0xf9, 0xfa
};

/* ------------------------------------------------------------------ */
/* Growable output buffer                                              */
/* ------------------------------------------------------------------ */

typedef struct QwfBuf {
    uint8_t *data;
    size_t len;
    size_t cap;
    int failed;
} QwfBuf;

static void buf_put(QwfBuf *b, uint8_t value)
{
    if (b->failed) return;
    if (b->len == b->cap) {
        size_t cap = b->cap ? b->cap * 2u : 4096u;
        uint8_t *data = (uint8_t *)realloc(b->data, cap);
        if (!data) {
            b->failed = 1;
            return;
        }
        b->data = data;
        b->cap = cap;
    }
    b->data[b->len++] = value;
}

static void buf_u16(QwfBuf *b, unsigned value)
{
    buf_put(b, (uint8_t)(value >> 8));
    buf_put(b, (uint8_t)(value & 0xffu));
}

static void buf_marker(QwfBuf *b, uint8_t marker)
{
    buf_put(b, 0xffu);
    buf_put(b, marker);
}

/* ------------------------------------------------------------------ */
/* Entropy bit writer with 0xFF stuffing                               */
/* ------------------------------------------------------------------ */

typedef struct QwfBits {
    QwfBuf *out;
    uint32_t acc;
    int count;
} QwfBits;

static void bits_put(QwfBits *b, uint32_t value, int count)
{
    if (count <= 0) return;
    b->acc = (b->acc << count) | (value & ((1u << count) - 1u));
    b->count += count;
    while (b->count >= 8) {
        uint8_t byte = (uint8_t)((b->acc >> (b->count - 8)) & 0xffu);
        buf_put(b->out, byte);
        if (byte == 0xffu) buf_put(b->out, 0x00u);
        b->count -= 8;
    }
}

/* Pads the last byte with 1-bits, as the standard requires before a marker. */
static void bits_flush(QwfBits *b)
{
    if (b->count > 0) {
        int pad = 8 - b->count;
        bits_put(b, (1u << pad) - 1u, pad);
    }
    b->acc = 0;
    b->count = 0;
}

/* ------------------------------------------------------------------ */
/* Canonical Huffman encoding tables (encoder side)                    */
/* ------------------------------------------------------------------ */

typedef struct QwfHuff {
    uint16_t code[256];
    uint8_t len[256];
} QwfHuff;

static void huff_build(QwfHuff *h, const uint8_t *bits, const uint8_t *values,
                       int count)
{
    int code = 0;
    int k = 0;
    int length;
    int i;
    memset(h, 0, sizeof(*h));
    for (length = 1; length <= 16; ++length) {
        for (i = 0; i < bits[length]; ++i) {
            if (k >= count) return;
            h->code[values[k]] = (uint16_t)code;
            h->len[values[k]] = (uint8_t)length;
            ++code;
            ++k;
        }
        code <<= 1;
    }
}

static int qwf_category(int value)
{
    int magnitude = value < 0 ? -value : value;
    int bits = 0;
    while (magnitude) {
        ++bits;
        magnitude >>= 1;
    }
    return bits;
}

static void put_category_value(QwfBits *b, int value)
{
    int bits = qwf_category(value);
    if (bits) bits_put(b, (uint32_t)(value < 0 ? value + (1 << bits) - 1
                                                 : value),
                       bits);
}

/* ------------------------------------------------------------------ */
/* Encoder state                                                       */
/* ------------------------------------------------------------------ */

typedef struct QwfEnc {
    const QwfSpec *spec;
    int width;
    int height;
    int ncomp;
    int max_h;
    int max_v;
    int mcu_x;
    int mcu_y;
    int h[QWF_MAX_COMPONENTS];
    int v[QWF_MAX_COMPONENTS];
    int blocks_x[QWF_MAX_COMPONENTS];
    int blocks_y[QWF_MAX_COMPONENTS];
    int comp_w[QWF_MAX_COMPONENTS];
    int comp_h[QWF_MAX_COMPONENTS];
    int plane_w[QWF_MAX_COMPONENTS];
    uint8_t *plane[QWF_MAX_COMPONENTS];
    int quant;
    QwfHuff dc;
    QwfHuff ac;
} QwfEnc;

static int enc_component_count(QwfColor color)
{
    return color == QWF_GRAY ? 1 : (color == QWF_YCBCR ? 3 : 4);
}

static uint8_t to_byte(double v)
{
    int value = (int)(v + 0.5);
    if (value < 0) value = 0;
    if (value > 255) value = 255;
    return (uint8_t)value;
}

/* RGB to YCbCr, matching the decoder's inverse coefficients. */
static void rgb_to_ycbcr(const double rgb[3], double ycc[3])
{
    double r = rgb[0] * 255.0;
    double g = rgb[1] * 255.0;
    double b = rgb[2] * 255.0;
    ycc[0] = 0.299 * r + 0.587 * g + 0.114 * b;
    ycc[1] = -0.168736 * r - 0.331264 * g + 0.5 * b + 128.0;
    ycc[2] = 0.5 * r - 0.418688 * g - 0.081312 * b + 128.0;
}

/* Builds full-resolution component sources for the requested colour space. */
static uint8_t *build_sources(const QwfEnc *e, const uint8_t *pixels, int *ok)
{
    size_t count = (size_t)e->width * (size_t)e->height;
    uint8_t *sources = (uint8_t *)calloc(count * 4u, 1u);
    int x;
    int y;

    *ok = 0;
    if (!sources) return NULL;
    for (y = 0; y < e->height; ++y) {
        for (x = 0; x < e->width; ++x) {
            size_t index = (size_t)y * (size_t)e->width + (size_t)x;
            if (e->ncomp == 1) {
                sources[index] = pixels[index];
            } else if (e->spec->color == QWF_YCBCR) {
                double rgb[3];
                double ycc[3];
                rgb[0] = (double)pixels[index * 3u + 0u] / 255.0;
                rgb[1] = (double)pixels[index * 3u + 1u] / 255.0;
                rgb[2] = (double)pixels[index * 3u + 2u] / 255.0;
                rgb_to_ycbcr(rgb, ycc);
                sources[index] = to_byte(ycc[0]);
                sources[count + index] = to_byte(ycc[1]);
                sources[count * 2u + index] = to_byte(ycc[2]);
            } else {
                /* Adobe CMYK stores inverted ink values. This decoder's YCCK
                 * path reconstructs the ink value directly from YCbCr and then
                 * inverts it, so the fixture stores YCbCr of the ink values
                 * themselves and inverts only K, matching that convention. */
                double ink[3];
                double ycc[3];
                int k;
                for (k = 0; k < 3; ++k)
                    ink[k] = (double)pixels[index * 4u + (size_t)k] / 255.0;
                if (e->spec->color == QWF_CMYK) {
                    for (k = 0; k < 3; ++k)
                        sources[(size_t)k * count + index] =
                            (uint8_t)(255u - pixels[index * 4u + (size_t)k]);
                } else {
                    rgb_to_ycbcr(ink, ycc);
                    sources[index] = to_byte(ycc[0]);
                    sources[count + index] = to_byte(ycc[1]);
                    sources[count * 2u + index] = to_byte(ycc[2]);
                }
                sources[count * 3u + index] =
                    (uint8_t)(255u - pixels[index * 4u + 3u]);
            }
        }
    }
    return sources;
}

/* Reproduces the sampling grid: component sample (cx,cy) covers
 * [cx*ratio_x, (cx+1)*ratio_x) x [cy*ratio_y, (cy+1)*ratio_y) of the frame. */
static void build_planes(QwfEnc *e, const uint8_t *pixels, int *ok)
{
    size_t count = (size_t)e->width * (size_t)e->height;
    uint8_t *sources;
    int c;
    int x;
    int y;

    *ok = 0;
    sources = build_sources(e, pixels, ok);
    if (!sources) return;
    for (c = 0; c < e->ncomp; ++c) {
        int ratio_x = e->max_h / e->h[c];
        int ratio_y = e->max_v / e->v[c];
        int pw = e->plane_w[c];
        int ph = e->blocks_y[c] * 8;
        uint8_t *plane = (uint8_t *)calloc((size_t)pw * (size_t)ph, 1u);
        if (!plane) {
            free(sources);
            return;
        }
        e->plane[c] = plane;
        for (y = 0; y < e->comp_h[c]; ++y) {
            for (x = 0; x < e->comp_w[c]; ++x) {
                int sx0 = x * ratio_x;
                int sy0 = y * ratio_y;
                int sx1 = sx0 + ratio_x;
                int sy1 = sy0 + ratio_y;
                unsigned sum = 0;
                unsigned n = 0;
                int dy;
                int dx;
                if (sx1 > e->width) sx1 = e->width;
                if (sy1 > e->height) sy1 = e->height;
                for (dy = sy0; dy < sy1; ++dy) {
                    for (dx = sx0; dx < sx1; ++dx) {
                        sum += sources[(size_t)c * count +
                                       (size_t)dy * (size_t)e->width +
                                       (size_t)dx];
                        ++n;
                    }
                }
                plane[(size_t)y * (size_t)pw + (size_t)x] =
                    (uint8_t)(n ? (sum + n / 2u) / n : 0u);
            }
        }
        /* Pad to whole blocks by replicating the last real sample. */
        for (y = 0; y < ph; ++y) {
            int sy = y < e->comp_h[c] ? y : e->comp_h[c] - 1;
            for (x = e->comp_w[c]; x < pw; ++x)
                plane[(size_t)y * (size_t)pw + (size_t)x] =
                    plane[(size_t)sy * (size_t)pw +
                          (size_t)(e->comp_w[c] - 1)];
            if (y >= e->comp_h[c])
                memcpy(plane + (size_t)y * (size_t)pw,
                       plane + (size_t)sy * (size_t)pw, (size_t)pw);
        }
    }
    free(sources);
    *ok = 1;
}

/* ------------------------------------------------------------------ */
/* Forward DCT and quantisation                                        */
/* ------------------------------------------------------------------ */

static void fdct_block(const uint8_t *src, int stride, int quant, int *out)
{
    static const double c[8][8] = {
        {1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0},
        {0.98078528040323043, 0.83146961230254524, 0.55557023301960229,
         0.19509032201612828, -0.19509032201612828, -0.55557023301960229,
         -0.83146961230254524, -0.98078528040323043},
        {0.92387953251128674, 0.38268343236508978, -0.38268343236508978,
         -0.92387953251128674, -0.92387953251128674, -0.38268343236508978,
         0.38268343236508978, 0.92387953251128674},
        {0.83146961230254524, -0.19509032201612828, -0.98078528040323043,
         -0.55557023301960229, 0.55557023301960229, 0.98078528040323043,
         0.19509032201612828, -0.83146961230254524},
        {0.70710678118654757, -0.70710678118654757, -0.70710678118654757,
         0.70710678118654757, 0.70710678118654757, -0.70710678118654757,
         -0.70710678118654757, 0.70710678118654757},
        {0.55557023301960229, -0.98078528040323043, 0.19509032201612828,
         0.83146961230254524, -0.83146961230254524, -0.19509032201612828,
         0.98078528040323043, -0.55557023301960229},
        {0.38268343236508978, -0.92387953251128674, 0.92387953251128674,
         -0.38268343236508978, -0.38268343236508978, 0.92387953251128674,
         -0.92387953251128674, 0.38268343236508978},
        {0.19509032201612828, -0.55557023301960229, 0.83146961230254524,
         -0.98078528040323043, 0.98078528040323043, -0.83146961230254524,
         0.55557023301960229, -0.19509032201612828}
    };
    static const double cu[8] = {
        0.70710678118654757, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0
    };
    double tmp[64];
    int u;
    int v;
    int x;
    int y;

    for (y = 0; y < 8; ++y)
        for (x = 0; x < 8; ++x)
            tmp[y * 8 + x] = (double)src[(size_t)y * (size_t)stride +
                                         (size_t)x] - 128.0;
    /* Rows. */
    {
        double rows[64];
        for (y = 0; y < 8; ++y)
            for (u = 0; u < 8; ++u) {
                double sum = 0.0;
                for (x = 0; x < 8; ++x)
                    sum += tmp[y * 8 + x] * c[u][x];
                rows[y * 8 + u] = sum;
            }
        /* Columns. */
        for (v = 0; v < 8; ++v)
            for (u = 0; u < 8; ++u) {
                double sum = 0.0;
                for (y = 0; y < 8; ++y)
                    sum += rows[y * 8 + u] * c[v][y];
                out[v * 8 + u] = (int)lround(0.25 * cu[u] * cu[v] * sum /
                                             (double)quant);
            }
    }
}

/* ------------------------------------------------------------------ */
/* Markers and segments                                                */
/* ------------------------------------------------------------------ */

static void write_app0(QwfBuf *b)
{
    static const uint8_t jfif[] = {'J', 'F', 'I', 'F', 0};
    buf_marker(b, 0xe0);
    buf_u16(b, 16);
    for (size_t i = 0; i < sizeof(jfif); ++i) buf_put(b, jfif[i]);
    buf_u16(b, 0x0100); /* version 1.0 */
    buf_put(b, 0x00);   /* units: none */
    buf_u16(b, 1);
    buf_u16(b, 1);
    buf_put(b, 0);
    buf_put(b, 0);
}

static void write_app14(QwfBuf *b, int transform)
{
    static const uint8_t adobe[] = {'A', 'd', 'o', 'b', 'e'};
    buf_marker(b, 0xee);
    buf_u16(b, 2 + 12);
    for (size_t i = 0; i < sizeof(adobe); ++i) buf_put(b, adobe[i]);
    buf_u16(b, 100); /* version */
    buf_u16(b, 0);   /* flags 0 */
    buf_u16(b, 0);   /* flags 1 */
    buf_put(b, (uint8_t)transform);
}

static void write_dqt(QwfBuf *b, int quant)
{
    int i;
    buf_marker(b, 0xdb);
    buf_u16(b, 2 + 1 + 64);
    buf_put(b, 0x00); /* table 0, 8-bit */
    for (i = 0; i < 64; ++i) buf_put(b, (uint8_t)quant);
}

static void write_dht(QwfBuf *b)
{
    int i;
    buf_marker(b, 0xc4);
    buf_u16(b, (unsigned)(2 + 1 + 16 + 12 + 1 + 16 + 162));
    buf_put(b, 0x00); /* DC table 0 */
    for (i = 1; i <= 16; ++i) buf_put(b, qwf_dc_bits[i]);
    for (i = 0; i < 12; ++i) buf_put(b, qwf_dc_vals[i]);
    buf_put(b, 0x10); /* AC table 0 */
    for (i = 1; i <= 16; ++i) buf_put(b, qwf_ac_bits[i]);
    for (i = 0; i < 162; ++i) buf_put(b, qwf_ac_vals[i]);
}

static void write_sof(QwfBuf *b, const QwfEnc *e)
{
    int c;
    buf_marker(b, e->spec->progressive ? 0xc2u : 0xc0u);
    buf_u16(b, (unsigned)(2 + 6 + 3 * e->ncomp));
    buf_put(b, 8); /* precision */
    buf_u16(b, (unsigned)e->height);
    buf_u16(b, (unsigned)e->width);
    buf_put(b, (uint8_t)e->ncomp);
    for (c = 0; c < e->ncomp; ++c) {
        buf_put(b, (uint8_t)(c + 1)); /* component id */
        buf_put(b, (uint8_t)((e->h[c] << 4) | e->v[c]));
        buf_put(b, 0); /* quantisation table 0 */
    }
}

static void write_dri(QwfBuf *b, int interval)
{
    buf_marker(b, 0xdd);
    buf_u16(b, 4);
    buf_u16(b, (unsigned)interval);
}

static void write_sos(QwfBuf *b, const QwfEnc *e, int nscan,
                      const int *scan_comp, int ss, int se, int ah, int al)
{
    int i;
    buf_marker(b, 0xda);
    buf_u16(b, (unsigned)(2 + 1 + 2 * nscan + 3));
    buf_put(b, (uint8_t)nscan);
    for (i = 0; i < nscan; ++i) {
        buf_put(b, (uint8_t)(scan_comp[i] + 1));
        buf_put(b, 0x00); /* DC 0 / AC 0 */
    }
    buf_put(b, (uint8_t)ss);
    buf_put(b, (uint8_t)se);
    buf_put(b, (uint8_t)((ah << 4) | al));
}

/* ------------------------------------------------------------------ */
/* Block coding                                                        */
/* ------------------------------------------------------------------ */

static void encode_dc(QwfBits *bits, const QwfEnc *e, int *pred, int dc)
{
    int diff = dc - *pred;
    int category = qwf_category(diff);
    bits_put(bits, e->dc.code[category], e->dc.len[category]);
    put_category_value(bits, diff);
    *pred = dc;
}

static void encode_ac(QwfBits *bits, const QwfEnc *e, const int *block)
{
    int run = 0;
    int k;
    for (k = 1; k < 64; ++k) {
        int value = block[qwf_zigzag[k]];
        if (value == 0) {
            ++run;
            continue;
        }
        while (run > 15) {
            bits_put(bits, e->ac.code[0xf0], e->ac.len[0xf0]);
            run -= 16;
        }
        {
            int category = qwf_category(value);
            int symbol = (run << 4) | category;
            bits_put(bits, e->ac.code[symbol], e->ac.len[symbol]);
            put_category_value(bits, value);
        }
        run = 0;
    }
    if (run > 0) bits_put(bits, e->ac.code[0x00], e->ac.len[0x00]);
}

static void block_coeffs(const QwfEnc *e, int c, int bx, int by, int *out)
{
    const uint8_t *src = e->plane[c] + (size_t)by * 8u *
                                            (size_t)e->plane_w[c] +
                         (size_t)bx * 8u;
    fdct_block(src, e->plane_w[c], e->quant, out);
}

static void restart(QwfBits *bits, int *rst, int *pred)
{
    int i;
    bits_flush(bits);
    buf_marker(bits->out, (uint8_t)(0xd0 + *rst));
    *rst = (*rst + 1) & 7;
    for (i = 0; i < QWF_MAX_COMPONENTS; ++i) pred[i] = 0;
}

/* One baseline scan: every component interleaved, DC then AC. */
static void encode_baseline_scan(const QwfEnc *e, QwfBuf *out)
{
    QwfBits bits;
    int pred[QWF_MAX_COMPONENTS] = {0, 0, 0, 0};
    int rst = 0;
    int mx;
    int my;
    int mcu = 0;

    bits.out = out;
    bits.acc = 0;
    bits.count = 0;
    for (my = 0; my < e->mcu_y; ++my) {
        for (mx = 0; mx < e->mcu_x; ++mx) {
            int c;
            if (e->spec->restart_interval && mcu &&
                mcu % e->spec->restart_interval == 0)
                restart(&bits, &rst, pred);
            ++mcu;
            for (c = 0; c < e->ncomp; ++c) {
                int vv;
                int hh;
                for (vv = 0; vv < e->v[c]; ++vv) {
                    for (hh = 0; hh < e->h[c]; ++hh) {
                        int block[64];
                        int bx = mx * e->h[c] + hh;
                        int by = my * e->v[c] + vv;
                        block_coeffs(e, c, bx, by, block);
                        encode_dc(&bits, e, &pred[c], block[0]);
                        encode_ac(&bits, e, block);
                    }
                }
            }
        }
    }
    bits_flush(&bits);
}

/* Progressive DC scan (interleaved) or AC scan (one component, first pass). */
static void encode_progressive_scan(const QwfEnc *e, QwfBuf *out, int nscan,
                                    const int *scan_comp, int ss, int se)
{
    QwfBits bits;
    int pred[QWF_MAX_COMPONENTS] = {0, 0, 0, 0};
    int rst = 0;
    int unit = 0;
    int ux;
    int uy;
    int units_x;
    int units_y;

    bits.out = out;
    bits.acc = 0;
    bits.count = 0;
    if (nscan == 1) {
        const int c = scan_comp[0];
        /* Non-interleaved scans walk the real component blocks, not the padded
         * MCU grid; a single-component frame is non-interleaved even for DC. */
        units_x = (e->comp_w[c] + 7) / 8;
        units_y = (e->comp_h[c] + 7) / 8;
        for (uy = 0; uy < units_y; ++uy) {
            for (ux = 0; ux < units_x; ++ux) {
                int block[64];
                if (e->spec->restart_interval && unit &&
                    unit % e->spec->restart_interval == 0)
                    restart(&bits, &rst, pred);
                ++unit;
                block_coeffs(e, c, ux, uy, block);
                if (ss == 0)
                    encode_dc(&bits, e, &pred[c], block[0]);
                else
                    encode_ac(&bits, e, block);
            }
        }
    } else {
        units_x = e->mcu_x;
        units_y = e->mcu_y;
        for (uy = 0; uy < units_y; ++uy) {
            for (ux = 0; ux < units_x; ++ux) {
                int c;
                if (e->spec->restart_interval && unit &&
                    unit % e->spec->restart_interval == 0)
                    restart(&bits, &rst, pred);
                ++unit;
                for (c = 0; c < e->ncomp; ++c) {
                    int vv;
                    int hh;
                    for (vv = 0; vv < e->v[c]; ++vv)
                        for (hh = 0; hh < e->h[c]; ++hh) {
                            int block[64];
                            int bx = ux * e->h[c] + hh;
                            int by = uy * e->v[c] + vv;
                            block_coeffs(e, c, bx, by, block);
                            encode_dc(&bits, e, &pred[c], block[0]);
                        }
                }
            }
        }
    }
    bits_flush(&bits);
}

/* ------------------------------------------------------------------ */
/* Public entry points                                                 */
/* ------------------------------------------------------------------ */

void qwf_spec_default(QwfSpec *spec, int width, int height, QwfColor color)
{
    int i;
    memset(spec, 0, sizeof(*spec));
    spec->width = width;
    spec->height = height;
    spec->color = color;
    spec->quant = 3;
    for (i = 0; i < QWF_MAX_COMPONENTS; ++i) {
        spec->h_samp[i] = 1;
        spec->v_samp[i] = 1;
    }
}

int qwf_encode(const QwfSpec *spec, const uint8_t *pixels, uint8_t **out_data,
               size_t *out_size)
{
    QwfEnc e;
    QwfBuf out;
    int ok = 0;
    int c;
    int scan_comp[QWF_MAX_COMPONENTS];

    if (!spec || !pixels || !out_data || !out_size) return -1;
    *out_data = NULL;
    *out_size = 0;
    if (spec->width <= 0 || spec->height <= 0 || spec->width > 65535 ||
        spec->height > 65535)
        return -1;
    if (spec->quant < 1 || spec->quant > 255) return -1;

    memset(&e, 0, sizeof(e));
    memset(&out, 0, sizeof(out));
    e.spec = spec;
    e.width = spec->width;
    e.height = spec->height;
    e.ncomp = enc_component_count(spec->color);
    e.quant = spec->quant;
    for (c = 0; c < e.ncomp; ++c) {
        e.h[c] = spec->h_samp[c] ? spec->h_samp[c] : 1;
        e.v[c] = spec->v_samp[c] ? spec->v_samp[c] : 1;
        if (e.h[c] < 1 || e.h[c] > 4 || e.v[c] < 1 || e.v[c] > 4) return -1;
        if (e.h[c] > e.max_h) e.max_h = e.h[c];
        if (e.v[c] > e.max_v) e.max_v = e.v[c];
    }
    for (c = 0; c < e.ncomp; ++c) {
        if (e.max_h % e.h[c] != 0 || e.max_v % e.v[c] != 0) return -1;
    }
    e.mcu_x = (e.width + 8 * e.max_h - 1) / (8 * e.max_h);
    e.mcu_y = (e.height + 8 * e.max_v - 1) / (8 * e.max_v);
    for (c = 0; c < e.ncomp; ++c) {
        e.blocks_x[c] = e.mcu_x * e.h[c];
        e.blocks_y[c] = e.mcu_y * e.v[c];
        e.comp_w[c] = (e.width * e.h[c] + e.max_h - 1) / e.max_h;
        e.comp_h[c] = (e.height * e.v[c] + e.max_v - 1) / e.max_v;
        e.plane_w[c] = e.blocks_x[c] * 8;
    }
    huff_build(&e.dc, qwf_dc_bits, qwf_dc_vals, 12);
    huff_build(&e.ac, qwf_ac_bits, qwf_ac_vals, 162);
    build_planes(&e, pixels, &ok);
    if (!ok) goto done;

    buf_marker(&out, 0xd8);
    if (spec->color == QWF_GRAY || spec->color == QWF_YCBCR)
        write_app0(&out);
    else
        write_app14(&out, spec->color == QWF_YCCK ? 2 : 0);
    write_dqt(&out, e.quant);
    write_sof(&out, &e);
    write_dht(&out);
    if (spec->restart_interval)
        write_dri(&out, spec->restart_interval);

    if (spec->progressive) {
        int i;
        for (i = 0; i < e.ncomp; ++i) scan_comp[i] = i;
        write_sos(&out, &e, e.ncomp, scan_comp, 0, 0, 0, 0);
        encode_progressive_scan(&e, &out, e.ncomp, scan_comp, 0, 0);
        for (i = 0; i < e.ncomp; ++i) {
            int one = i;
            write_sos(&out, &e, 1, &one, 1, 63, 0, 0);
            encode_progressive_scan(&e, &out, 1, &one, 1, 63);
        }
    } else {
        int i;
        for (i = 0; i < e.ncomp; ++i) scan_comp[i] = i;
        write_sos(&out, &e, e.ncomp, scan_comp, 0, 63, 0, 0);
        encode_baseline_scan(&e, &out);
    }
    buf_marker(&out, 0xd9);

    if (out.failed) goto done;
    *out_data = out.data;
    *out_size = out.len;
    out.data = NULL;
    out.len = 0;

done:
    for (c = 0; c < QWF_MAX_COMPONENTS; ++c) free(e.plane[c]);
    free(out.data);
    return *out_data ? 0 : -1;
}

void qwf_free(void *data)
{
    free(data);
}
