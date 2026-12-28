/* First-party JPEG decoder.
 *
 * Supports baseline (SOF0) and progressive (SOF2) Huffman-coded images with
 * 8-bit samples, 1..4 components (grayscale, YCbCr, CMYK/YCCK), 1x/2x chroma sampling,
 * restart intervals and both sequential and progressive scans. The IDCT is a
 * straightforward separable double-precision transform; chroma upsampling
 * uses the standard 3:1 triangle filter for 2x sampling. */

#include "quirewise/jpeg/jpeg.h"
#include "quirewise/types/status.h"

#include <stdlib.h>
#include <string.h>

#define QW_JPEG_MAX_COMPONENTS 4
#define QW_JPEG_MAX_PIXELS ((size_t)100u * 1000u * 1000u)

static const uint8_t jpeg_zigzag[64] = {
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5,
    12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63
};

/* 8-point IDCT basis: cos((2x+1)u*pi/16), with the u==0 scaling. */
static const double jpeg_idct_basis[8][8] = {
    { 0.70710678118654757, 0.98078528040323043, 0.92387953251128674,
      0.83146961230254524, 0.70710678118654757, 0.55557023301960229,
      0.38268343236508978, 0.19509032201612828 },
    { 0.70710678118654757, 0.83146961230254524, 0.38268343236508978,
      -0.19509032201612828, -0.70710678118654757, -0.98078528040323043,
      -0.92387953251128674, -0.55557023301960229 },
    { 0.70710678118654757, 0.55557023301960229, -0.38268343236508978,
      -0.98078528040323043, -0.70710678118654757, 0.19509032201612828,
      0.92387953251128674, 0.83146961230254524 },
    { 0.70710678118654757, 0.19509032201612828, -0.92387953251128674,
      -0.55557023301960229, 0.70710678118654757, 0.83146961230254524,
      -0.38268343236508978, -0.98078528040323043 },
    { 0.70710678118654757, -0.19509032201612828, -0.92387953251128674,
      0.55557023301960229, 0.70710678118654757, -0.83146961230254524,
      -0.38268343236508978, 0.98078528040323043 },
    { 0.70710678118654757, -0.55557023301960229, -0.38268343236508978,
      0.98078528040323043, -0.70710678118654757, -0.19509032201612828,
      0.92387953251128674, -0.83146961230254524 },
    { 0.70710678118654757, -0.83146961230254524, 0.38268343236508978,
      0.19509032201612828, -0.70710678118654757, 0.98078528040323043,
      -0.92387953251128674, 0.55557023301960229 },
    { 0.70710678118654757, -0.98078528040323043, 0.92387953251128674,
      -0.83146961230254524, 0.70710678118654757, -0.55557023301960229,
      0.38268343236508978, -0.19509032201612828 }
};

/* libjpeg-turbo's YCbCr->RGB tables use these 16-bit fixed point constants and
 * a single +0.5 bias before the arithmetic shift.  Matching that conversion
 * (rather than truncating each double term toward zero) keeps negative
 * chroma contributions symmetrically rounded and avoids a one-codepoint bias
 * at saturated colour edges against the frozen Pillow reference. */
#define JPEG_FIX(x) ((int)((x) * 65536.0 + 0.5))

static int jpeg_ycbcr_r(int y, int cb, int cr)
{
    (void)cb;
    return y + (int)(((int64_t)JPEG_FIX(1.40200) * (cr - 128) + 32768) >> 16);
}

static int jpeg_ycbcr_g(int y, int cb, int cr)
{
    int64_t sum = (int64_t)(-JPEG_FIX(0.34414)) * (cb - 128) +
                  (int64_t)(-JPEG_FIX(0.71414)) * (cr - 128) + 32768;
    return y + (int)(sum >> 16);
}

static int jpeg_ycbcr_b(int y, int cb, int cr)
{
    (void)cr;
    return y + (int)(((int64_t)JPEG_FIX(1.77200) * (cb - 128) + 32768) >> 16);
}

typedef struct QwJpegHuffman {
    uint8_t bits[17];
    uint8_t values[256];
    int32_t mincode[17];
    int32_t maxcode[18];
    int32_t valptr[17];
    int valid;
} QwJpegHuffman;

typedef struct QwJpegComponent {
    int id;
    int h;
    int v;
    int tq;
    int td;
    int ta;
    int blocks_x; /* coefficient plane blocks (MCU based) */
    int blocks_y;
    int comp_blocks_x; /* actual blocks for non-interleaved scans */
    int comp_blocks_y;
    int scale_h; /* reduced-cell denominator of this component's x axis */
    int scale_v;
    int idct_nx; /* 8 / scale_h and 8 / scale_v: IDCT output samples per block */
    int idct_ny;
    int hs; /* effective upsampling ratio in the reduced domain */
    int vs;
    int blend_h; /* reproduce the full-size 2x triangle filter in the reduced grid */
    int blend_v;
    int plane_w;
    int plane_h;
    int limit_h; /* last valid sample row for vertical upsampling; the padded
                    block rows of the full-size plane are not image samples */
    int16_t *coeff;
    uint8_t *plane;
} QwJpegComponent;

typedef struct QwJpegDecoder {
    const uint8_t *data;
    size_t size;
    size_t pos;
    int width;
    int height;
    int ncomp;
    int max_h;
    int max_v;
    int mcu_x;
    int mcu_y;
    int scale; /* 1, 2, 4 or 8: output is 1/scale of the frame in each axis */
    int out_w;
    int out_h;
    int progressive;
    int restart_interval;
    int restart_pending;
    QwJpegComponent comp[QW_JPEG_MAX_COMPONENTS];
    uint16_t qtable[4][64];
    int qtable_valid[4];
    QwJpegHuffman dc[4];
    QwJpegHuffman ac[4];
    uint32_t bitbuf;
    int bitcnt;
    int hit_marker;
    int marker;
    int eof;
    int saw_jfif;
    int saw_adobe;
    int adobe_transform;
    int eobrun;
} QwJpegDecoder;

static int jpeg_byte(QwJpegDecoder *d)
{
    if (d->pos >= d->size) {
        d->eof = 1;
        return -1;
    }
    return d->data[d->pos++];
}

static int jpeg_u16(QwJpegDecoder *d)
{
    int hi = jpeg_byte(d);
    int lo = jpeg_byte(d);
    if (hi < 0 || lo < 0) return -1;
    return (hi << 8) | lo;
}

/* Read one entropy-coded byte, handling 0xFF00 stuffing. A real marker
 * rewinds the cursor to the marker byte and sets hit_marker so the outer
 * marker loop can process it normally. */
static int jpeg_entropy_byte(QwJpegDecoder *d)
{
    int b;
    size_t ffpos;
    if (d->hit_marker) return -1;
    if (d->pos >= d->size) {
        d->eof = 1;
        return -1;
    }
    b = d->data[d->pos++];
    if (b != 0xff) return b;
    ffpos = d->pos - 1;
    for (;;) {
        int c;
        if (d->pos >= d->size) {
            d->eof = 1;
            return -1;
        }
        c = d->data[d->pos];
        if (c == 0xff) {
            ffpos = d->pos;
            ++d->pos;
            continue;
        }
        if (c == 0x00) {
            ++d->pos;
            return 0xff;
        }
        d->pos = ffpos;
        d->marker = c;
        d->hit_marker = 1;
        return -1;
    }
}

static int jpeg_get_bit(QwJpegDecoder *d)
{
    int bit;
    if (d->bitcnt == 0) {
        int b = jpeg_entropy_byte(d);
        if (b < 0) return 0;
        d->bitbuf = (uint32_t)b;
        d->bitcnt = 8;
    }
    --d->bitcnt;
    bit = (int)((d->bitbuf >> d->bitcnt) & 1u);
    return bit;
}

static int jpeg_get_bits(QwJpegDecoder *d, int count)
{
    uint32_t value = 0;
    int i;
    if (count <= 0 || count > 16) return 0;
    for (i = 0; i < count; ++i) value = (value << 1) | jpeg_get_bit(d);
    return (int)value;
}

static int jpeg_huff_decode(QwJpegDecoder *d, const QwJpegHuffman *h)
{
    int32_t code = 0;
    int length;
    for (length = 1; length <= 16; ++length) {
        code = (code << 1) | jpeg_get_bit(d);
        if (h->maxcode[length] >= 0 && code <= h->maxcode[length])
            return h->values[h->valptr[length] + (int)(code - h->mincode[length])];
    }
    d->eof = 1;
    return 0;
}

static int jpeg_extend(int value, int bits)
{
    if (bits <= 0 || bits > 16) return 0;
    if (value < (1 << (bits - 1))) value -= (1 << bits) - 1;
    return value;
}

static void jpeg_huffman_build(QwJpegHuffman *h, const uint8_t *counts,
                               const uint8_t *values, int value_count)
{
    int code = 0;
    int k = 0;
    int i;
    memset(h, 0, sizeof(*h));
    memcpy(h->bits, counts, 17);
    memcpy(h->values, values, (size_t)value_count);
    for (i = 1; i <= 16; ++i) {
        h->valptr[i] = k;
        h->mincode[i] = code;
        code += counts[i];
        k += counts[i];
        h->maxcode[i] = counts[i] ? code - 1 : -1;
        code <<= 1;
    }
    h->maxcode[17] = 0x7fffffff;
    h->valid = 1;
}

/* ------------------------------------------------------------------ */
/* IDCT                                                                */
/* ------------------------------------------------------------------ */

static void jpeg_idct_block(const int16_t *coeff, const uint16_t *qt,
                            uint8_t *out, int stride)
{
    double tmp[64];
    int u;
    int v;
    int x;
    int y;
    int rows = 8;
    static const int16_t zeros[8] = {0};

    /* Scanned pages often have little high-frequency energy. Skip trailing
     * zero rows without changing the order of the remaining products. */
    while (rows > 1 && memcmp(coeff + (rows - 1) * 8, zeros, sizeof(zeros)) == 0)
        --rows;
    if (rows == 1 && memcmp(coeff + 1, zeros, 7 * sizeof(*coeff)) == 0) {
        double dc = (double)coeff[0] * qt[0] * jpeg_idct_basis[0][0] * 0.5;
        int value = (int)(dc * jpeg_idct_basis[0][0] * 0.5 + 128.5);
        if (value < 0) value = 0;
        if (value > 255) value = 255;
        for (y = 0; y < 8; ++y) memset(out + y * stride, value, 8);
        return;
    }
    /* Horizontal pass. */
    for (v = 0; v < rows; ++v) {
        double block[8];
        for (u = 0; u < 8; ++u)
            block[u] = (double)coeff[v * 8 + u] * qt[v * 8 + u];
        for (x = 0; x < 8; ++x) {
            double sum = 0.0;
            for (u = 0; u < 8; ++u)
                sum += block[u] * jpeg_idct_basis[x][u];
            tmp[v * 8 + x] = sum * 0.5;
        }
    }
    /* Vertical pass. */
    for (y = 0; y < 8; ++y) {
        for (x = 0; x < 8; ++x) {
            double sum = 0.0;
            for (v = 0; v < rows; ++v)
                sum += tmp[v * 8 + x] * jpeg_idct_basis[y][v];
            {
                int value = (int)(sum * 0.5 + 128.5);
                if (value < 0) value = 0;
                else if (value > 255) value = 255;
                out[y * stride + x] = (uint8_t)value;
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* Scaled IDCT for reduced-size output                                 */
/* ------------------------------------------------------------------ */

/* The full-size IDCT reconstructs a continuous 8x8 block; the reduced output
 * for denominator D is the area average of each DxD cell of that block. Because
 * the average of a separable cosine basis over a cell factorises, the reduced
 * block is
 *     out(x,y) = 128 + sum(u,v) coeff[v*8+u] * qt[v*8+u] * M(y,v) * M(x,u)
 * with M(x,u) = C(u) / (2D) * sum(i<D) cos((2*(x*D+i)+1) * u * pi / 16) and
 * C(0) = 1/sqrt(2), C(u>0) = 1. That is exactly an area average of the
 * full-size transform, not a resample of an already rendered block, so the
 * high-frequency terms cancel themselves instead of aliasing. For D = 8 every
 * AC term averages to exactly zero and only the DC term remains (1/8), which
 * the 1x1 case below uses directly.
 *
 * The tables below are M for D = 2 and D = 4; the zeros are exact. Verified
 * against a full-size 8x8 IDCT plus box average over random coefficient
 * blocks (maximum absolute error 1.6e-13, i.e. floating-point noise). */

static const double jpeg_idct_basis_half[2][8] = {
    { 0.35355339059327373, 0.3203644309676883, 0.0, -0.11249702789205195,
      0.0, 0.075168110866880716, 0.0, -0.06372444738801987 },
    { 0.35355339059327373, -0.3203644309676882, 0.0, 0.11249702789205199,
      0.0, -0.075168110866880494, 0.0, 0.0637244473880198 }
};

static const double jpeg_idct_basis_quarter[4][8] = {
    { 0.35355339059327373, 0.45306372317644394, 0.32664074121909414,
      0.15909482257160426, 0.0, -0.10630376184590704,
      -0.13529902503654925, -0.090119977750868469 },
    { 0.35355339059327373, 0.18766513875893265, -0.32664074121909414,
      -0.38408887835570815, 0.0, 0.25663998357966844,
      0.13529902503654917, -0.037328917025171271 },
    { 0.35355339059327373, -0.18766513875893254, -0.32664074121909431,
      0.38408887835570804, 0.0, -0.25663998357966827,
      0.13529902503654906, 0.037328917025171382 },
    { 0.35355339059327373, -0.45306372317644394, 0.32664074121909414,
      -0.15909482257160409, 0.0, 0.10630376184590729,
      -0.13529902503654923, 0.090119977750868233 }
};

/* Basis matrix for an n-sample area average along one axis. n = 2 and n = 4
 * use the reduced tables; n = 8 is the full-size basis, which carries no 1/2
 * factor (the caller applies it); n = 1 is DC only and never consults a table. */
static const double *jpeg_scale_basis(int n)
{
    if (n == 2) return &jpeg_idct_basis_half[0][0];
    if (n == 4) return &jpeg_idct_basis_quarter[0][0];
    return &jpeg_idct_basis[0][0];
}

/* Writes nx columns and ny rows of a block, each sample the area average of the
 * matching cell. nx and ny are independent because a subsampled component is
 * reduced less than luma: 4:4:0 at denominator 8 needs a 1x2 block, 4:2:2 at
 * denominator 2 an 8x4 block, and so on. */
static void jpeg_idct_block_scaled(const int16_t *coeff, const uint16_t *qt,
                                   uint8_t *out, int stride, int nx, int ny)
{
    double tmp[8][8]; /* [coefficient row][reduced column] */
    const double *basis_x;
    const double *basis_y;
    double factor_x;
    double factor_y;
    int rows = 8;
    int u;
    int v;
    int x;
    int y;
    static const int16_t zeros[8] = {0};

    if (nx == 1 && ny == 1) {
        /* Area average of the whole block: DC / 8. AC terms integrate to zero. */
        int value = (int)((double)coeff[0] * (double)qt[0] * 0.125 + 128.5);
        if (value < 0) value = 0;
        else if (value > 255) value = 255;
        *out = (uint8_t)value;
        return;
    }
    if (ny == 1) {
        /* A DC-only vertical basis ignores every coefficient row above row 0. */
        rows = 1;
    } else {
        /* Skip trailing all-zero coefficient rows exactly like the full-size
         * path: a zero row contributes nothing to any output sample. */
        while (rows > 1 &&
               memcmp(coeff + (rows - 1) * 8, zeros, sizeof(zeros)) == 0)
            --rows;
    }
    if (rows == 1 && memcmp(coeff + 1, zeros, 7 * sizeof(*coeff)) == 0) {
        int value = (int)((double)coeff[0] * (double)qt[0] * 0.125 + 128.5);
        if (value < 0) value = 0;
        else if (value > 255) value = 255;
        for (y = 0; y < ny; ++y) memset(out + y * stride, value, (size_t)nx);
        return;
    }
    basis_x = jpeg_scale_basis(nx);
    basis_y = jpeg_scale_basis(ny);
    factor_x = nx == 8 ? 0.5 : 1.0;
    factor_y = ny == 8 ? 0.5 : 1.0;

    for (v = 0; v < rows; ++v) {
        double block[8];
        for (u = 0; u < 8; ++u)
            block[u] = (double)coeff[v * 8 + u] * (double)qt[v * 8 + u];
        if (nx == 1) {
            tmp[v][0] = block[0] * 0.35355339059327373;
        } else {
            for (x = 0; x < nx; ++x) {
                const double *row = basis_x + x * 8;
                double sum = 0.0;
                for (u = 0; u < 8; ++u) sum += block[u] * row[u];
                tmp[v][x] = sum * factor_x;
            }
        }
    }
    for (y = 0; y < ny; ++y) {
        if (ny == 1) {
            for (x = 0; x < nx; ++x) {
                int value =
                    (int)(tmp[0][x] * 0.35355339059327373 + 128.5);
                if (value < 0) value = 0;
                else if (value > 255) value = 255;
                out[x] = (uint8_t)value;
            }
            return;
        }
        {
            const double *row = basis_y + y * 8;
            for (x = 0; x < nx; ++x) {
                double sum = 0.0;
                for (v = 0; v < rows; ++v) sum += tmp[v][x] * row[v];
                {
                    int value = (int)(sum * factor_y + 128.5);
                    if (value < 0) value = 0;
                    else if (value > 255) value = 255;
                    out[y * stride + x] = (uint8_t)value;
                }
            }
        }
    }
}

/*
 * Edge blocks: cells that cross the right or bottom edge of the component must
 * average only the samples that exist, otherwise the encoded padding would leak
 * into the last partial cell. Those blocks are rendered at full size into a
 * local 8x8 and box-averaged with explicit clipping; it is at most one block
 * column and one block row per component, so the cost is negligible and the
 * fast path above stays exact for every interior block.
 */
static void jpeg_idct_block_clipped(const int16_t *coeff, const uint16_t *qt,
                                    uint8_t *out, int stride, int cols,
                                    int rows, int sx, int sy, int avail_w,
                                    int avail_h)
{
    uint8_t block[64];
    int i;
    int j;
    int x;
    int y;

    jpeg_idct_block(coeff, qt, block, 8);
    for (j = 0; j < rows; ++j) {
        int y0 = j * sy;
        int h = avail_h - y0;
        if (h > sy) h = sy;
        for (i = 0; i < cols; ++i) {
            int x0 = i * sx;
            int w = avail_w - x0;
            unsigned sum = 0;
            unsigned count;
            if (w > sx) w = sx;
            count = (unsigned)w * (unsigned)h;
            for (y = 0; y < h; ++y)
                for (x = 0; x < w; ++x)
                    sum += block[(size_t)(y0 + y) * 8u + (size_t)(x0 + x)];
            out[(size_t)j * (size_t)stride + (size_t)i] =
                (uint8_t)((sum + count / 2u) / count);
        }
    }
}

/* ------------------------------------------------------------------ */
/* Marker parsing                                                      */
/* ------------------------------------------------------------------ */

static const uint8_t *jpeg_segment(QwJpegDecoder *d, size_t *out_size)
{
    int length = jpeg_u16(d);
    const uint8_t *segment;
    if (length < 2) {
        d->eof = 1;
        return NULL;
    }
    length -= 2;
    if (d->pos + (size_t)length > d->size) {
        d->eof = 1;
        return NULL;
    }
    segment = d->data + d->pos;
    d->pos += (size_t)length;
    *out_size = (size_t)length;
    return segment;
}

static int jpeg_parse_dqt(QwJpegDecoder *d, const uint8_t *segment, size_t size)
{
    size_t pos = 0;
    while (pos < size) {
        uint8_t spec = segment[pos++];
        int precision = spec >> 4;
        int table = spec & 15;
        int i;
        if (table > 3 || precision > 1) return -1;
        if ((size_t)(precision ? 128 : 64) > size - pos) return -1;
        for (i = 0; i < 64; ++i) {
            int value;
            if (precision) {
                value = (segment[pos] << 8) | segment[pos + 1];
                pos += 2;
            } else {
                value = segment[pos++];
            }
            d->qtable[table][jpeg_zigzag[i]] = (uint16_t)value;
        }
        d->qtable_valid[table] = 1;
    }
    return 0;
}

static int jpeg_parse_dht(QwJpegDecoder *d, const uint8_t *segment, size_t size)
{
    size_t pos = 0;
    while (pos < size) {
        uint8_t spec;
        int table_class;
        int table;
        uint8_t counts[17];
        uint8_t values[256];
        int total = 0;
        int i;
        if (size - pos < 17) return -1;
        spec = segment[pos++];
        table_class = spec >> 4;
        table = spec & 15;
        if (table_class > 1 || table > 3) return -1;
        counts[0] = 0;
        for (i = 1; i <= 16; ++i) {
            counts[i] = segment[pos++];
            total += counts[i];
        }
        if (total > 256 || (size_t)total > size - pos) return -1;
        memcpy(values, segment + pos, (size_t)total);
        pos += (size_t)total;
        if (table_class == 0)
            jpeg_huffman_build(&d->dc[table], counts, values, total);
        else
            jpeg_huffman_build(&d->ac[table], counts, values, total);
    }
    return 0;
}

/*
 * Chooses how much one axis of a component is reduced so that its cells line up
 * with the reduced output grid. `ratio` is max_sampling / component_sampling,
 * i.e. how many luma samples one component sample covers. With denominator D:
 *   ratio divides D  -> reduce the component by D/ratio, so one reduced cell is
 *                       exactly one output sample and no upsampling is needed;
 *   D divides ratio  -> keep the component (reduce by 1) and upsample by
 *                       ratio/D, which is still less work than full size;
 *   otherwise        -> reduce by D and keep the original ratio (rare 3:1
 *                       sampling), matching the full-size relationship.
 * Stores the resulting upsampling ratio in *reduced_ratio.
 */
static int jpeg_reduce_axis(int scale, int ratio, int *reduced_ratio)
{
    int reduce;
    if (ratio < 1) ratio = 1;
    if (scale % ratio == 0) {
        reduce = scale / ratio;
        if (reduce < 1) reduce = 1;
        *reduced_ratio = 1;
    } else if (ratio % scale == 0) {
        reduce = 1;
        *reduced_ratio = ratio / scale;
    } else {
        reduce = scale;
        *reduced_ratio = ratio;
    }
    return reduce;
}

static int jpeg_parse_sof(QwJpegDecoder *d, int marker, const uint8_t *segment,
                          size_t size)
{
    int precision;
    int n;
    int i;
    if (marker != 0xc0 && marker != 0xc2) return -1;
    if (size < 6) return -1;
    precision = segment[0];
    if (precision != 8) return -1;
    d->height = (segment[1] << 8) | segment[2];
    d->width = (segment[3] << 8) | segment[4];
    n = segment[5];
    if (n < 1 || n > QW_JPEG_MAX_COMPONENTS) return -1;
    if ((size_t)(6 + n * 3) != size) return -1;
    if (d->width <= 0 || d->height <= 0) return -1;
    if ((size_t)d->width * (size_t)d->height > QW_JPEG_MAX_PIXELS) return -1;
    d->ncomp = n;
    d->progressive = marker == 0xc2;
    d->max_h = 1;
    d->max_v = 1;
    for (i = 0; i < n; ++i) {
        const uint8_t *c = segment + 6 + i * 3;
        QwJpegComponent *comp = &d->comp[i];
        comp->id = c[0];
        comp->h = c[1] >> 4;
        comp->v = c[1] & 15;
        comp->tq = c[2];
        comp->td = 0;
        comp->ta = 0;
        if (comp->h < 1 || comp->h > 4 || comp->v < 1 || comp->v > 4) return -1;
        if (comp->tq > 3) return -1;
        if (comp->h > d->max_h) d->max_h = comp->h;
        if (comp->v > d->max_v) d->max_v = comp->v;
        {
            int j;
            for (j = 0; j < i; ++j)
                if (d->comp[j].id == comp->id) return -1;
        }
    }
    d->mcu_x = (d->width + 8 * d->max_h - 1) / (8 * d->max_h);
    d->mcu_y = (d->height + 8 * d->max_v - 1) / (8 * d->max_v);
    d->out_w = (d->width + d->scale - 1) / d->scale;
    d->out_h = (d->height + d->scale - 1) / d->scale;
    for (i = 0; i < n; ++i) {
        QwJpegComponent *comp = &d->comp[i];
        int comp_w = (d->width * comp->h + d->max_h - 1) / d->max_h;
        int comp_h = (d->height * comp->v + d->max_v - 1) / d->max_v;
        comp->blocks_x = d->mcu_x * comp->h;
        comp->blocks_y = d->mcu_y * comp->v;
        comp->comp_blocks_x = (comp_w + 7) / 8;
        comp->comp_blocks_y = (comp_h + 7) / 8;
        /* Each component is reduced by its own factor so that one reduced cell
         * covers exactly one output sample; subsampled chroma therefore keeps
         * more resolution than luma. */
        comp->scale_h = jpeg_reduce_axis(d->scale, d->max_h / comp->h,
                                         &comp->hs);
        comp->scale_v = jpeg_reduce_axis(d->scale, d->max_v / comp->v,
                                         &comp->vs);
        comp->idct_nx = 8 / comp->scale_h;
        comp->idct_ny = 8 / comp->scale_v;
        /* At denominator 2 a 2x-subsampled component is not reduced at all, so
         * its reduced grid is the full-size chroma grid; the full-size path
         * would still have run its 3:1 triangle filter there. Averaging the
         * even/odd filter pair gives a symmetric [1/8, 3/4, 1/8] kernel, which
         * reproduces that step instead of dropping it. At larger denominators
         * the component is already averaged over several chroma samples and
         * that extra smoothing would pull in the neighbouring output cell, so
         * the blend is limited to the unreduced case. */
        comp->blend_h = d->scale == 2 && comp->scale_h == 1 &&
                        d->max_h / comp->h == 2;
        comp->blend_v = d->scale == 2 && comp->scale_v == 1 &&
                        d->max_v / comp->v == 2;
        /* Coefficient blocks stay full size (progressive scans need them);
         * the sample plane shrinks with the IDCT output. */
        comp->plane_w = comp->blocks_x * comp->idct_nx;
        comp->plane_h = comp->blocks_y * comp->idct_ny;
        comp->limit_h = d->scale == 1
            ? (d->height * comp->v + d->max_v - 1) / d->max_v
            : comp->plane_h;
        {
            /* Never let upsampling read past a component plane. This is a
             * no-op for every standard sampling ratio, but a stream whose
             * sampling factors do not divide the frame maximum (e.g. 3 of 4)
             * makes the full-size copy run to the frame width while the plane
             * is block-padded to less; keep that read inside the allocation. */
            int need_w = (d->width + d->scale - 1) / d->scale / comp->hs +
                         ((d->width + d->scale - 1) / d->scale % comp->hs != 0);
            int need_h = (d->height + d->scale - 1) / d->scale / comp->vs +
                         ((d->height + d->scale - 1) / d->scale % comp->vs != 0);
            if (comp->plane_w < need_w) comp->plane_w = need_w;
            if (comp->plane_h < need_h) comp->plane_h = need_h;
        }
        comp->coeff = (int16_t *)calloc((size_t)comp->blocks_x *
                                            (size_t)comp->blocks_y * 64u,
                                        sizeof(int16_t));
        comp->plane = (uint8_t *)calloc((size_t)comp->plane_w *
                                            (size_t)comp->plane_h,
                                        1u);
        if (!comp->coeff || !comp->plane) return -1;
    }
    return 0;
}

static void jpeg_decode_block_baseline(QwJpegDecoder *d, QwJpegComponent *comp,
                                       int16_t *block, int *pred)
{
    int t = jpeg_huff_decode(d, &d->dc[comp->td]);
    int diff = jpeg_extend(t ? jpeg_get_bits(d, t) : 0, t);
    int k;
    *pred += diff;
    block[0] = (int16_t)*pred;
    k = 1;
    while (k < 64) {
        int rs = jpeg_huff_decode(d, &d->ac[comp->ta]);
        int r = rs >> 4;
        int s = rs & 15;
        if (s == 0) {
            if (r != 15) break;
            k += 16;
            continue;
        }
        k += r;
        if (k > 63) break;
        block[jpeg_zigzag[k]] = (int16_t)jpeg_extend(jpeg_get_bits(d, s), s);
        ++k;
    }
}

static void jpeg_decode_block_progressive_dc_first(QwJpegDecoder *d,
                                                   QwJpegComponent *comp,
                                                   int16_t *block, int *pred,
                                                   int al)
{
    int t = jpeg_huff_decode(d, &d->dc[comp->td]);
    int diff = jpeg_extend(t ? jpeg_get_bits(d, t) : 0, t);
    *pred += diff;
    /* Scale signed coefficients in the unsigned domain. The low 16 bits
     * are the stored coefficient, even when the predictor is negative. */
    block[0] = (int16_t)((uint32_t)*pred << al);
}

static void jpeg_decode_block_progressive_dc_refine(QwJpegDecoder *d,
                                                    int16_t *block, int al)
{
    if (jpeg_get_bit(d)) block[0] |= (int16_t)(1 << al);
}

static void jpeg_decode_block_progressive_ac_first(QwJpegDecoder *d,
                                                   QwJpegComponent *comp,
                                                   int16_t *block, int ss,
                                                   int se, int al)
{
    int k = ss;
    if (d->eobrun > 0) {
        --d->eobrun;
        return;
    }
    if (k == 0) k = 1;
    while (k <= se) {
        int rs = jpeg_huff_decode(d, &d->ac[comp->ta]);
        int r = rs >> 4;
        int s = rs & 15;
        if (s == 0) {
            if (r != 15) {
                d->eobrun = 1 << r;
                if (r) d->eobrun += jpeg_get_bits(d, r);
                --d->eobrun;
                break;
            }
            k += 16;
            continue;
        }
        k += r;
        if (k > se) break;
        block[jpeg_zigzag[k]] = (int16_t)((uint32_t)jpeg_extend(jpeg_get_bits(d, s), s) << al);
        ++k;
    }
}

static int jpeg_decode_block_progressive_ac_refine(QwJpegDecoder *d,
                                                    QwJpegComponent *comp,
                                                    int16_t *block, int ss,
                                                    int se, int al)
{
    int k = ss;
    int p1 = 1 << al;
    int m1 = -(1 << al);
    if (k == 0) k = 1;
    while (k <= se && d->eobrun == 0) {
        int rs = jpeg_huff_decode(d, &d->ac[comp->ta]);
        int r = rs >> 4;
        int s = rs & 15;
        int newval = 0;
        if (s != 0) {
            if (s != 1) return -1;
            newval = jpeg_get_bit(d) ? p1 : m1;
        } else if (r != 15) {
            d->eobrun = 1 << r;
            if (r) d->eobrun += jpeg_get_bits(d, r);
            break;
        }
        while (k <= se) {
            int16_t *coef = &block[jpeg_zigzag[k]];
            if (*coef != 0) {
                if (jpeg_get_bit(d)) {
                    if ((*coef & p1) == 0)
                        *coef = (int16_t)(*coef + (*coef > 0 ? p1 : m1));
                }
            } else {
                if (r == 0) break;
                --r;
            }
            ++k;
        }
        if (s != 0) {
            if (k > se) return -1;
            block[jpeg_zigzag[k]] = (int16_t)newval;
        }
        ++k;
    }
    /* EOB runs suppress new coefficients, but every existing nonzero
     * coefficient still consumes its refinement bit, including this block. */
    if (d->eobrun > 0) {
        for (; k <= se; ++k) {
            int16_t *coef = &block[jpeg_zigzag[k]];
            if (*coef != 0 && jpeg_get_bit(d) && (*coef & p1) == 0)
                *coef = (int16_t)(*coef + (*coef > 0 ? p1 : m1));
        }
        --d->eobrun;
    }
    return 0;
}

static int jpeg_decode_block(QwJpegDecoder *d, QwJpegComponent *comp,
                             int16_t *block, int *pred, int ss, int se,
                             int ah, int al)
{
    if (!d->progressive) {
        if (!d->dc[comp->td].valid || !d->ac[comp->ta].valid) return -1;
        jpeg_decode_block_baseline(d, comp, block, pred);
        return 0;
    }
    if (ss == 0) {
        if (ah == 0) {
            if (!d->dc[comp->td].valid) return -1;
            jpeg_decode_block_progressive_dc_first(d, comp, block, pred, al);
        } else {
            jpeg_decode_block_progressive_dc_refine(d, block, al);
        }
        return 0;
    }
    if (!d->ac[comp->ta].valid) return -1;
    if (ah == 0)
        jpeg_decode_block_progressive_ac_first(d, comp, block, ss, se, al);
    else
        return jpeg_decode_block_progressive_ac_refine(d, comp, block, ss, se,
                                                       al);
    return 0;
}

/* Decode one scan after SOS. */
static int jpeg_decode_scan(QwJpegDecoder *d, int ss, int se, int ah, int al,
                            int nscan, const int *scan_comps)
{
    int pred[4] = { 0, 0, 0, 0 };
    int non_interleaved = nscan == 1;
    int total;
    int mcu;
    int i;

    if (non_interleaved) {
        QwJpegComponent *c = &d->comp[scan_comps[0]];
        total = c->comp_blocks_x * c->comp_blocks_y;
    } else {
        total = d->mcu_x * d->mcu_y;
    }

    for (mcu = 0; mcu < total; ++mcu) {
        if (d->restart_interval && mcu &&
            (mcu % d->restart_interval) == 0) {
            int b;
            d->bitcnt = 0;
            d->hit_marker = 0;
            do {
                b = jpeg_byte(d);
            } while (b == 0xff);
            if (b < 0xd0 || b > 0xd7) return -1;
            d->eobrun = 0;
            for (i = 0; i < 4; ++i) pred[i] = 0;
        }

        if (non_interleaved) {
            QwJpegComponent *comp = &d->comp[scan_comps[0]];
            int bx = mcu % comp->comp_blocks_x;
            int by = mcu / comp->comp_blocks_x;
            int16_t *block = comp->coeff +
                             ((size_t)by * (size_t)comp->blocks_x +
                              (size_t)bx) * 64u;
            if (jpeg_decode_block(d, comp, block, &pred[0], ss, se, ah, al) != 0)
                return -1;
            if (d->eof) return -1;
        } else {
            int bx = mcu % d->mcu_x;
            int by = mcu / d->mcu_x;
            for (i = 0; i < nscan; ++i) {
                QwJpegComponent *comp = &d->comp[scan_comps[i]];
                int v;
                int h;
                for (v = 0; v < comp->v; ++v) {
                    for (h = 0; h < comp->h; ++h) {
                        int bx2 = bx * comp->h + h;
                        int by2 = by * comp->v + v;
                        int16_t *block = comp->coeff +
                                         ((size_t)by2 * (size_t)comp->blocks_x +
                                          (size_t)bx2) * 64u;
                        if (jpeg_decode_block(d, comp, block, &pred[i], ss, se,
                                              ah, al) != 0)
                            return -1;
                    }
                }
            }
            if (d->eof) return -1;
        }
    }
    return 0;
}

/* ------------------------------------------------------------------ */
/* Output: IDCT + upsampling + colour conversion                       */
/* ------------------------------------------------------------------ */

static void jpeg_upsample_row(const QwJpegComponent *comp, int max_h, int hs,
                              int vs, int y, int width, uint8_t *out)
{
    int sy = y / vs;
    const uint8_t *row;
    const uint8_t *near;
    const uint8_t *far;
    int x;

    if (sy >= comp->limit_h) sy = comp->limit_h - 1;
    row = comp->plane + (size_t)sy * (size_t)comp->plane_w;

    if (hs == 1 && vs == 1) {
        if (!comp->blend_h && !comp->blend_v) {
            for (x = 0; x < width; ++x) out[x] = row[x];
            return;
        }
        /* Reproduce the full-size 3:1 triangle filter as the symmetric
         * [1/8, 3/4, 1/8] average of its even and odd phases. */
        if (comp->blend_v) {
                const uint8_t *prev =
                    comp->plane + (size_t)(sy > 0 ? sy - 1 : 0) *
                                  (size_t)comp->plane_w;
            const uint8_t *next =
                comp->plane + (size_t)(sy + 1 < comp->limit_h ? sy + 1
                                                              : comp->limit_h - 1) *
                                  (size_t)comp->plane_w;
            for (x = 0; x < width; ++x)
                out[x] = (uint8_t)((prev[x] + 6 * (int)row[x] + next[x] + 4) >>
                                   3);
        } else {
            for (x = 0; x < width; ++x) out[x] = row[x];
        }
        if (comp->blend_h) {
            int previous = out[0];
            for (x = 0; x < width; ++x) {
                int current = out[x];
                int following = x + 1 < width ? out[x + 1] : current;
                out[x] = (uint8_t)((previous + 6 * current + following + 4) >>
                                   3);
                previous = current;
            }
        }
        return;
    }

    /* Vertical blending for 2x sampling. */
    if (vs == 2) {
        int sy2 = (y & 1) ? sy + 1 : sy - 1;
        if (sy2 < 0) sy2 = 0;
        if (sy2 >= comp->limit_h) sy2 = comp->limit_h - 1;
        near = row;
        far = comp->plane + (size_t)sy2 * (size_t)comp->plane_w;
        /* curr[x] = 3*near + far, computed on the fly below. */
    } else {
        near = row;
        far = row;
    }

    if (hs == 2) {
        int w = (width + 1) / 2;
        for (x = 0; x < w; ++x) {
            int cur = 3 * (int)near[x] + (int)far[x];
            int prev = (x == 0) ? cur : (3 * (int)near[x - 1] + (int)far[x - 1]);
            int next = (x + 1 < w) ? (3 * (int)near[x + 1] + (int)far[x + 1])
                                   : cur;
            int even = (3 * cur + prev + 8) >> 4;
            int odd = (3 * cur + next + 8) >> 4;
            if (vs == 2) {
                out[x * 2] = (uint8_t)(even & 0xff);
                if (x * 2 + 1 < width) out[x * 2 + 1] = (uint8_t)(odd & 0xff);
            } else {
                out[x * 2] = (uint8_t)even;
                if (x * 2 + 1 < width) out[x * 2 + 1] = (uint8_t)odd;
            }
        }
        return;
    }

    /* General fallback: nearest neighbour. */
    for (x = 0; x < width; ++x) {
        /* The exact sampling fraction, which also covers ratios that are not a
         * whole number (e.g. 3:1 chroma). */
        int sx = x * comp->h / max_h;
        if (sx >= comp->plane_w) sx = comp->plane_w - 1;
        if (vs == 2) {
            int cur = (3 * (int)row[sx] + (int)far[sx] + 2) >> 2;
            out[x] = (uint8_t)cur;
        } else {
            out[x] = row[sx];
        }
    }
}

static int qwjpeg_decode_image_impl(const uint8_t *data, size_t size,
                                    uint32_t denominator,
                                    QwJpegImage *out_image)
{
    QwJpegDecoder d;
    int marker;
    int seen_sof = 0;
    uint8_t *rows[4] = {NULL, NULL, NULL, NULL};
    int channels;
    uint8_t *pixels = NULL;
    size_t pixel_count;
    int y;
    int x;
    int scale;

    if (out_image) {
        out_image->pixels = NULL;
        out_image->size = 0;
        out_image->width = 0;
        out_image->height = 0;
        out_image->channels = 0;
    }
    if (denominator != 1u && denominator != 2u && denominator != 4u &&
        denominator != 8u)
        return QW_STATUS_ERR_INVALID_ARGUMENT;
    if (!data || !out_image || size < 2) return QW_STATUS_ERR_FORMAT;
    if (data[0] != 0xff || data[1] != 0xd8) return QW_STATUS_ERR_FORMAT;

    scale = (int)denominator;
    memset(&d, 0, sizeof(d));
    d.data = data;
    d.size = size;
    d.pos = 2;
    d.scale = scale;

    for (;;) {
        int b;
        if (d.pos >= d.size) break;
        b = jpeg_byte(&d);
        if (b != 0xff) continue;
        do { b = jpeg_byte(&d); } while (b == 0xff);
        if (b < 0) break;
        marker = b;
        if (marker == 0xd8 || marker == 0x01) continue;
        if (marker == 0xd9) break;

        if (marker >= 0xe0 && marker <= 0xef) {
            size_t len;
            const uint8_t *seg = jpeg_segment(&d, &len);
            if (!seg) break;
            if (marker == 0xe0 && len >= 5u && memcmp(seg, "JFIF", 4u) == 0)
                d.saw_jfif = 1;
            if (marker == 0xee && len >= 12u && memcmp(seg, "Adobe", 5u) == 0) {
                d.saw_adobe = 1;
                d.adobe_transform = seg[11];
            }
            continue;
        }
        if (marker == 0xdb) {
            size_t len;
            const uint8_t *seg = jpeg_segment(&d, &len);
            if (!seg || jpeg_parse_dqt(&d, seg, len) != 0) goto fail;
            continue;
        }
        if (marker == 0xc4) {
            size_t len;
            const uint8_t *seg = jpeg_segment(&d, &len);
            if (!seg || jpeg_parse_dht(&d, seg, len) != 0) goto fail;
            continue;
        }
        if (marker == 0xdd) {
            size_t len;
            const uint8_t *seg = jpeg_segment(&d, &len);
            if (!seg || len != 2) goto fail;
            d.restart_interval = (seg[0] << 8) | seg[1];
            continue;
        }
        if (marker == 0xfe) {
            size_t len;
            if (!jpeg_segment(&d, &len)) break;
            continue;
        }
        if (marker == 0xc0 || marker == 0xc2) {
            size_t len;
            const uint8_t *seg = jpeg_segment(&d, &len);
            if (!seg || jpeg_parse_sof(&d, marker, seg, len) != 0) goto fail;
            seen_sof = 1;
            continue;
        }
        if (marker == 0xda) {
            size_t len;
            const uint8_t *seg = jpeg_segment(&d, &len);
            int nscan;
            int i;
            int ss;
            int se;
            int ah;
            int al;
            int comp_index[4];
            if (!seg || !seen_sof) goto fail;
            if (len < 4) goto fail;
            nscan = seg[0];
            if (nscan < 1 || nscan > d.ncomp) goto fail;
            if (len != (size_t)(4 + nscan * 2)) goto fail;
            for (i = 0; i < nscan; ++i) {
                int id = seg[1 + i * 2];
                int tables = seg[2 + i * 2];
                int j;
                comp_index[i] = -1;
                for (j = 0; j < d.ncomp; ++j)
                    if (d.comp[j].id == id) comp_index[i] = j;
                if (comp_index[i] < 0) goto fail;
                if ((tables >> 4) > 3 || (tables & 15) > 3) goto fail;
                d.comp[comp_index[i]].td = tables >> 4;
                d.comp[comp_index[i]].ta = tables & 15;
                if (!d.dc[d.comp[comp_index[i]].td].valid &&
                    !d.progressive)
                    goto fail;
                if (!d.ac[d.comp[comp_index[i]].ta].valid &&
                    !d.progressive)
                    goto fail;
            }
            ss = seg[1 + nscan * 2];
            se = seg[2 + nscan * 2];
            ah = seg[3 + nscan * 2] >> 4;
            al = seg[3 + nscan * 2] & 15;
            d.bitcnt = 0;
            d.hit_marker = 0;
            d.marker = 0;
            d.eobrun = 0;
            {
                int scan_rc = jpeg_decode_scan(&d, ss, se, ah, al, nscan, comp_index);
                if (scan_rc != 0) goto fail;
            }
            /* The entropy reader rewound the terminating marker; the outer
             * loop picks it up from the current position. */
            continue;
        }
        /* Unknown marker: skip its segment. */
        {
            size_t skipped;
            if (!jpeg_segment(&d, &skipped)) break;
        }
    }

    if (!seen_sof || d.ncomp < 1) goto fail;

    /* IDCT every block into component planes. */
    {
        int c;
        for (c = 0; c < d.ncomp; ++c) {
            QwJpegComponent *comp = &d.comp[c];
            int by;
            int bx;
            if (d.scale == 1) {
                /* Full size: unchanged block loop, byte for byte. */
                for (by = 0; by < comp->blocks_y; ++by) {
                    for (bx = 0; bx < comp->blocks_x; ++bx) {
                        const int16_t *block =
                            comp->coeff +
                            ((size_t)by * (size_t)comp->blocks_x +
                             (size_t)bx) * 64u;
                        jpeg_idct_block(block, d.qtable[comp->tq],
                                        comp->plane +
                                            (size_t)by * 8u *
                                                (size_t)comp->plane_w +
                                            (size_t)bx * 8u,
                                        comp->plane_w);
                    }
                }
            } else {
                /* Reduced size: interior blocks use the nx x ny IDCT; a block
                 * that crosses the right or bottom edge of the component is
                 * clipped so that the last partial cell averages only samples
                 * that exist in the image, not the padding of the encoded
                 * block. */
                int cw = (d.width * comp->h + d.max_h - 1) / d.max_h;
                int ch = (d.height * comp->v + d.max_v - 1) / d.max_v;
                int cells_x = (cw + comp->scale_h - 1) / comp->scale_h;
                int cells_y = (ch + comp->scale_v - 1) / comp->scale_v;
                for (by = 0; by < comp->blocks_y; ++by) {
                    int out_y = by * comp->idct_ny;
                    if (out_y >= cells_y) break;
                    for (bx = 0; bx < comp->blocks_x; ++bx) {
                        const int16_t *block;
                        uint8_t *dst;
                        int out_x = bx * comp->idct_nx;
                        int cell_cols;
                        int cell_rows;
                        if (out_x >= cells_x) break;
                        cell_cols = cells_x - out_x;
                        if (cell_cols > comp->idct_nx) cell_cols = comp->idct_nx;
                        cell_rows = cells_y - out_y;
                        if (cell_rows > comp->idct_ny) cell_rows = comp->idct_ny;
                        block = comp->coeff +
                                ((size_t)by * (size_t)comp->blocks_x +
                                 (size_t)bx) * 64u;
                        dst = comp->plane +
                              (size_t)out_y * (size_t)comp->plane_w +
                              (size_t)out_x;
                        if (comp->idct_nx == 8 && comp->idct_ny == 8) {
                            /* Not reduced on either axis: the padding columns
                             * are never read, so the plain block is enough. */
                            jpeg_idct_block(block, d.qtable[comp->tq], dst,
                                            comp->plane_w);
                        } else if (cell_cols == comp->idct_nx &&
                                   cell_rows == comp->idct_ny &&
                                   (out_x + cell_cols) * comp->scale_h <= cw &&
                                   (out_y + cell_rows) * comp->scale_v <= ch) {
                            jpeg_idct_block_scaled(block, d.qtable[comp->tq],
                                                   dst, comp->plane_w,
                                                   comp->idct_nx, comp->idct_ny);
                        } else {
                            jpeg_idct_block_clipped(block, d.qtable[comp->tq],
                                                    dst, comp->plane_w,
                                                    cell_cols, cell_rows,
                                                    comp->scale_h,
                                                    comp->scale_v,
                                                    cw - out_x * comp->scale_h,
                                                    ch - out_y * comp->scale_v);
                        }
                    }
                }
                /* Unused cells of the last block would otherwise read as zero
                 * during upsampling; replicate the last real cell instead, the
                 * same edge extension the full-size planes have. */
                if (cells_x < comp->plane_w) {
                    int py;
                    for (py = 0; py < comp->plane_h && py < cells_y; ++py)
                        memset(comp->plane + (size_t)py *
                                                   (size_t)comp->plane_w +
                                   (size_t)cells_x,
                               comp->plane[(size_t)py *
                                               (size_t)comp->plane_w +
                                           (size_t)(cells_x - 1)],
                               (size_t)(comp->plane_w - cells_x));
                }
                if (cells_y < comp->plane_h) {
                    int py;
                    for (py = cells_y; py < comp->plane_h; ++py)
                        memcpy(comp->plane +
                                   (size_t)py * (size_t)comp->plane_w,
                               comp->plane +
                                   (size_t)(cells_y - 1) *
                                       (size_t)comp->plane_w,
                               (size_t)comp->plane_w);
                }
            }
            /* Conversion only reads planes. Release coefficients before RGB allocation. */
            free(comp->coeff);
            comp->coeff = NULL;
        }
    }

    channels = d.ncomp >= 3 ? 3 : 1;
    pixel_count = (size_t)d.out_w * (size_t)d.out_h;
    pixels = (uint8_t *)malloc(pixel_count * (size_t)channels);
    if (!pixels) goto fail;

    {
        int c;
        for (c = 0; c < 4; ++c) rows[c] = NULL;
        for (c = 0; c < d.ncomp && c < 4; ++c) {
            rows[c] = (uint8_t *)malloc((size_t)d.out_w);
            if (!rows[c]) {
                for (c = 0; c < 4; ++c) free(rows[c]);
                free(pixels);
                goto fail;
            }
        }
    }

    {
        int rgb_direct = 0;
        int cmyk = d.ncomp == 4;
        int ycck = cmyk && d.saw_adobe && d.adobe_transform == 2;
        /* Four-component JPEGs without an Adobe marker (as written by
         * TIFF compression 7) carry direct CMYK ink values. */
        int cmyk_direct = cmyk && !d.saw_adobe;
        if (d.ncomp == 3) {
            if (d.saw_adobe) {
                rgb_direct = d.adobe_transform == 0;
            } else if (!d.saw_jfif && d.comp[0].id == 'R' &&
                       d.comp[1].id == 'G' && d.comp[2].id == 'B') {
                rgb_direct = 1;
            }
        }
        for (y = 0; y < d.out_h; ++y) {
            int c;
            for (c = 0; c < d.ncomp && c < 4; ++c)
                jpeg_upsample_row(&d.comp[c], d.max_h, d.comp[c].hs,
                                  d.comp[c].vs, y, d.out_w, rows[c]);
            for (x = 0; x < d.out_w; ++x) {
                if (channels == 1) {
                    pixels[(size_t)y * (size_t)d.out_w + (size_t)x] =
                        rows[0][x];
                } else if (cmyk) {
                    int k = rows[3][x];
                    int r;
                    int g;
                    int b;
                    uint8_t *dst;
                    if (ycck) {
                        /* YCCK carries YCbCr of the ink values; K is stored
                         * inverted. Recover ink, then convert to RGB. */
                        int yy = rows[0][x];
                        int cb = rows[1][x] - 128;
                        int cr = rows[2][x] - 128;
                        int c_ink = yy + (int)(1.402 * cr + 0.5);
                        int m_ink = yy -
                            (int)(0.344136 * cb + 0.714136 * cr + 0.5);
                        int y_ink = yy + (int)(1.772 * cb + 0.5);
                        int k_ink = 255 - k;
                        if (c_ink < 0) c_ink = 0;
                        else if (c_ink > 255) c_ink = 255;
                        if (m_ink < 0) m_ink = 0;
                        else if (m_ink > 255) m_ink = 255;
                        if (y_ink < 0) y_ink = 0;
                        else if (y_ink > 255) y_ink = 255;
                        r = (255 - c_ink) * (255 - k_ink) / 255;
                        g = (255 - m_ink) * (255 - k_ink) / 255;
                        b = (255 - y_ink) * (255 - k_ink) / 255;
                    } else if (cmyk_direct) {
                        r = ((255 - rows[0][x]) * (255 - k)) / 255;
                        g = ((255 - rows[1][x]) * (255 - k)) / 255;
                        b = ((255 - rows[2][x]) * (255 - k)) / 255;
                    } else {
                        /* Plain Adobe CMYK stores inverted samples. */
                        r = rows[0][x] * k / 255;
                        g = rows[1][x] * k / 255;
                        b = rows[2][x] * k / 255;
                    }
                    if (r < 0) r = 0;
                    else if (r > 255) r = 255;
                    if (g < 0) g = 0;
                    else if (g > 255) g = 255;
                    if (b < 0) b = 0;
                    else if (b > 255) b = 255;
                    dst = pixels +
                          ((size_t)y * (size_t)d.out_w + (size_t)x) * 3u;
                    dst[0] = (uint8_t)r;
                    dst[1] = (uint8_t)g;
                    dst[2] = (uint8_t)b;
                } else if (rgb_direct) {
                    uint8_t *dst = pixels +
                                   ((size_t)y * (size_t)d.out_w + (size_t)x) *
                                       3u;
                    dst[0] = rows[0][x];
                    dst[1] = rows[1][x];
                    dst[2] = rows[2][x];
                } else {
                    int yy = rows[0][x];
                    int cb = rows[1][x];
                    int cr = rows[2][x];
                    int r = jpeg_ycbcr_r(yy, cb, cr);
                    int g = jpeg_ycbcr_g(yy, cb, cr);
                    int b = jpeg_ycbcr_b(yy, cb, cr);
                    uint8_t *dst = pixels +
                                   ((size_t)y * (size_t)d.out_w + (size_t)x) *
                                       3u;
                    if (r < 0) r = 0;
                    else if (r > 255) r = 255;
                    if (g < 0) g = 0;
                    else if (g > 255) g = 255;
                    if (b < 0) b = 0;
                    else if (b > 255) b = 255;
                    dst[0] = (uint8_t)r;
                    dst[1] = (uint8_t)g;
                    dst[2] = (uint8_t)b;
                }
            }
        }
    }

    {
        int c;
        for (c = 0; c < 4; ++c) free(rows[c]);
    }
    out_image->pixels = pixels;
    out_image->size = pixel_count * (size_t)channels;
    out_image->width = (uint32_t)d.out_w;
    out_image->height = (uint32_t)d.out_h;
    out_image->channels = channels;
    {
        int c;
        for (c = 0; c < d.ncomp; ++c) {
            free(d.comp[c].coeff);
            free(d.comp[c].plane);
        }
    }
    return 0;

fail:
    {
        int c;
        for (c = 0; c < d.ncomp; ++c) {
            free(d.comp[c].coeff);
            free(d.comp[c].plane);
        }
    }
    {
        int c;
        for (c = 0; c < 4; ++c) free(rows[c]);
    }
    free(pixels);
    return QW_STATUS_ERR_FORMAT;}

void qwjpeg_image_free(QwJpegImage *image)
{
    if (!image) return;
    free(image->pixels);
    image->pixels = NULL;
    image->size = 0;
    image->width = 0;
    image->height = 0;
    image->channels = 0;
}

QwStatus qwjpeg_decode_image(const uint8_t *data, size_t size,
                             QwJpegImage *out_image)
{
    return (QwStatus)qwjpeg_decode_image_impl(data, size, 1u, out_image);
}

QwStatus qwjpeg_decode_image_scaled(const uint8_t *data, size_t size,
                                    uint32_t denominator,
                                    QwJpegImage *out_image)
{
    return (QwStatus)qwjpeg_decode_image_impl(data, size, denominator,
                                              out_image);
}
