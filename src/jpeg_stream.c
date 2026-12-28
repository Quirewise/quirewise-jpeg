/* M7 positional-reader streaming / region JPEG decoder.
 *
 * This file is deliberately separate from the whole-buffer decoder: the old
 * entry points remain byte-for-byte compatible, while the stream path never
 * asks the caller for the complete compressed stream and never allocates a
 * full-frame pixel plane.  It supports baseline (SOF0) and progressive (SOF2)
 * 8-bit Huffman frames with 1 or 3 components, all 1..4 sampling factors,
 * restart intervals, grayscale/YCbCr/RGB-direct and the existing chroma
 * upsampling rules.
 *
 * Memory strategy:
 *   - baseline interleaved: decode one MCU row at a time, retain only that
 *     row's coefficients and target component band planes;
 *   - progressive target ROI: retain only target block coefficients plus one
 *     64-bit non-zero mask per frame block (needed to consume refinement bits
 *     for every block, not just target blocks);
 *   - progressive large window / overview: retain no coefficients; accumulate
 *     linear IDCT contributions into per-output component float accumulators.
 *     Refinement still needs per-block non-zero and sign masks.
 * No path allocates a full-frame pixel or coefficient plane for the 100MP
 * overview case.  See the public header for the contract.
 */

#include "quirewise/jpeg/jpeg.h"
#include "quirewise/types/status.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define JS_MAX_COMPONENTS 4
#define JS_IO_BUF 4096u
#define JS_SEG_STACK 8192u
#define JS_MAX_DIMENSION 65535u

#define JS_NO_ROW 0xffffffffu

static const uint8_t js_zigzag[64] = {
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5,
    12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63
};

/* Same basis table and normalization as the whole-buffer decoder. */
static const double js_idct_basis[8][8] = {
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

typedef struct JsHuffman {
    uint8_t bits[17];
    uint8_t values[256];
    int32_t mincode[17];
    int32_t maxcode[18];
    int32_t valptr[17];
    int valid;
} JsHuffman;

typedef struct JsComponent {
    int id;
    int h, v;
    int tq;
    int td, ta;
    uint32_t cw, ch;            /* actual component sample size */
    uint32_t blocks_x, blocks_y; /* MCU-padded block grid */
    uint32_t comp_blocks_x, comp_blocks_y;
} JsComponent;

typedef struct JsScan {
    int ncomp;
    int comp_index[4];
    int ss, se, ah, al;
} JsScan;

typedef struct JsHeader {
    uint32_t width, height;
    int ncomp;
    int max_h, max_v;
    uint32_t mcu_x, mcu_y;
    JsComponent comp[JS_MAX_COMPONENTS];
    uint16_t qt[4][64];
    int qt_valid[4];
    JsHuffman dc[4];
    JsHuffman ac[4];
    int progressive;
    int baseline;
    int restart_interval;
    int saw_jfif;
    int saw_adobe;
    int adobe_transform;
    int color;
    int rgb_direct;
    int supported;
    uint32_t fallback;
    uint64_t first_sos_offset;
    uint64_t entropy_start;
    JsScan first_scan;
} JsHeader;

typedef struct JsIo {
    QwJpegStreamReadAtFn read_at;
    void *user;
    QwJpegStreamCancelFn cancel;
    void *cancel_user;
    uint64_t total_size;
    uint64_t bytes_requested;
    uint64_t bytes_read;
    uint64_t next_off;
    uint64_t buf_start;
    size_t buf_pos;
    size_t buf_len;
    size_t chunk;
    int cancelled;
    uint8_t buf[JS_IO_BUF];
} JsIo;

static int js_cancelled(JsIo *io)
{
    if (io->cancel != NULL && io->cancel(io->cancel_user) != 0) return 1;
    return 0;
}

static QwStatus js_pread(JsIo *io, uint64_t off, uint8_t *dst, size_t n)
{
    size_t got = 0;
    QwStatus status;
    if (n == 0u) return QW_STATUS_OK;
    if (io->cancelled) return QW_STATUS_ERR_CANCELLED;
    if (js_cancelled(io)) {
        io->cancelled = 1;
        return QW_STATUS_ERR_CANCELLED;
    }
    if (io->read_at == NULL || off > io->total_size ||
        (uint64_t)n > io->total_size - off) {
        return QW_STATUS_ERR_FORMAT;
    }
    io->bytes_requested += (uint64_t)n;
    status = io->read_at(io->user, off, dst, n, &got);
    if (got > n) {
        io->bytes_read += (uint64_t)n;
        return QW_STATUS_ERR_IO;
    }
    io->bytes_read += (uint64_t)got;
    if (status != QW_STATUS_OK) {
        /* A callback that fails may or may not have filled data; bytes_read
         * still records what it reported. */
        return status;
    }
    if (got != n) return QW_STATUS_ERR_IO;
    if (js_cancelled(io)) {
        io->cancelled = 1;
        return QW_STATUS_ERR_CANCELLED;
    }
    return QW_STATUS_OK;
}

static void js_io_init(JsIo *io, const QwJpegStreamOptions *options)
{
    memset(io, 0, sizeof(*io));
    io->read_at = options->read_at;
    io->user = options->user;
    io->cancel = options->cancel;
    io->cancel_user = options->cancel_user;
    io->total_size = options->total_size;
    io->chunk = io->total_size < 65536u ? 512u : JS_IO_BUF;
    io->next_off = 0u;
}

static void js_io_seek(JsIo *io, uint64_t off)
{
    io->next_off = off;
    io->buf_start = off;
    io->buf_pos = 0u;
    io->buf_len = 0u;
    io->cancelled = 0;
}

static uint64_t js_io_tell(const JsIo *io)
{
    if (io->buf_pos < io->buf_len)
        return io->buf_start + (uint64_t)io->buf_pos;
    return io->next_off;
}

/* Returns 1 with a byte, 0 at declared EOF, negative status on I/O/cancel. */
static int js_io_byte(JsIo *io, int *out)
{
    if (io->buf_pos >= io->buf_len) {
        uint64_t want;
        QwStatus status;
        if (io->next_off >= io->total_size) return 0;
        want = (uint64_t)io->chunk;
        if (want > io->total_size - io->next_off)
            want = io->total_size - io->next_off;
        status = js_pread(io, io->next_off, io->buf, (size_t)want);
        if (status != QW_STATUS_OK) return -(int)status;
        io->buf_start = io->next_off;
        io->next_off += want;
        io->buf_pos = 0u;
        io->buf_len = (size_t)want;
    }
    *out = io->buf[io->buf_pos++];
    return 1;
}

static QwStatus js_io_skip(JsIo *io, uint64_t count)
{
    uint64_t here = js_io_tell(io);
    if (count > io->total_size - here) return QW_STATUS_ERR_FORMAT;
    /* If the destination stays inside the cached bytes, advance the cursor;
     * otherwise seek (no callback is needed for a segment that is skipped). */
    if (here >= io->buf_start &&
        here + count <= io->buf_start + (uint64_t)io->buf_len) {
        io->buf_pos = (size_t)(here + count - io->buf_start);
        return QW_STATUS_OK;
    }
    js_io_seek(io, here + count);
    return QW_STATUS_OK;
}

static QwStatus js_io_read_exact(JsIo *io, uint8_t *dst, size_t n)
{
    size_t done = 0u;
    while (done < n) {
        int b = 0;
        int r = js_io_byte(io, &b);
        if (r < 0) return (QwStatus)(-r);
        if (r == 0) {
            QwStatus st = js_pread(io, js_io_tell(io), dst + done, n - done);
            return st == QW_STATUS_OK ? QW_STATUS_ERR_FORMAT : st;
        }
        dst[done++] = (uint8_t)b;
    }
    return QW_STATUS_OK;
}

static int js_read_u16_at(JsIo *io, uint64_t off, uint16_t *out)
{
    uint8_t b[2];
    if (js_pread(io, off, b, 2u) != QW_STATUS_OK) return -1;
    *out = (uint16_t)(((uint16_t)b[0] << 8) | b[1]);
    return 0;
}

static void js_huffman_build(JsHuffman *h, const uint8_t *counts,
                             const uint8_t *values, int value_count)
{
    int code = 0;
    int k = 0;
    int i;
    memset(h, 0, sizeof(*h));
    memcpy(h->bits, counts, 17u);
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

static int js_is_sof_marker(int m)
{
    if (m < 0xc0 || m > 0xcf) return 0;
    if (m == 0xc4 || m == 0xc8 || m == 0xcc) return 0;
    return 1;
}

/* ------------------------------------------------------------------ */
/* Header parsing (positional, no heap allocation)                     */
/* ------------------------------------------------------------------ */

static QwStatus js_parse_dqt(JsIo *io, uint64_t pos, size_t len, JsHeader *h)
{
    uint64_t at = pos;
    while (len > 0u) {
        uint8_t spec;
        uint8_t buf[128];
        unsigned precision, table, i;
        size_t vbytes;
        QwStatus st;
        if (len < 1u) return QW_STATUS_ERR_FORMAT;
        st = js_pread(io, at, &spec, 1u);
        if (st != QW_STATUS_OK) return st;
        at += 1u;
        len -= 1u;
        precision = (unsigned)(spec >> 4);
        table = (unsigned)(spec & 0x0fu);
        if (precision > 1u || table > 3u) return QW_STATUS_ERR_UNSUPPORTED;
        vbytes = precision ? 128u : 64u;
        if (vbytes > len) return QW_STATUS_ERR_FORMAT;
        st = js_pread(io, at, buf, vbytes);
        if (st != QW_STATUS_OK) return st;
        at += vbytes;
        len -= vbytes;
        for (i = 0u; i < 64u; ++i) {
            unsigned value = precision
                ? (((unsigned)buf[i * 2u] << 8) | buf[i * 2u + 1u])
                : (unsigned)buf[i];
            h->qt[table][js_zigzag[i]] = (uint16_t)value;
        }
        h->qt_valid[table] = 1;
    }
    return len == 0u ? QW_STATUS_OK : QW_STATUS_ERR_FORMAT;
}

static QwStatus js_parse_dht(JsIo *io, uint64_t pos, size_t len, JsHeader *h)
{
    uint64_t at = pos;
    while (len > 0u) {
        uint8_t spec;
        uint8_t counts[17];
        uint8_t values[256];
        unsigned table_class, table, i, total = 0u;
        int code_space = 1;
        QwStatus st;
        if (len < 17u) return QW_STATUS_ERR_FORMAT;
        st = js_pread(io, at, &spec, 1u);
        if (st != QW_STATUS_OK) return st;
        at += 1u;
        len -= 1u;
        table_class = (unsigned)(spec >> 4);
        table = (unsigned)(spec & 0x0fu);
        if (table_class > 1u || table > 3u) return QW_STATUS_ERR_UNSUPPORTED;
        st = js_pread(io, at, counts + 1, 16u);
        if (st != QW_STATUS_OK) return st;
        at += 16u;
        len -= 16u;
        counts[0] = 0;
        for (i = 1u; i <= 16u; ++i) {
            code_space = code_space * 2 - (int)counts[i];
            if (code_space < 0) return QW_STATUS_ERR_FORMAT;
            total += counts[i];
        }
        if (total == 0u || total > 256u || (size_t)total > len)
            return QW_STATUS_ERR_FORMAT;
        st = js_pread(io, at, values, total);
        if (st != QW_STATUS_OK) return st;
        at += total;
        len -= total;
        if (table_class == 0u)
            js_huffman_build(&h->dc[table], counts, values, (int)total);
        else
            js_huffman_build(&h->ac[table], counts, values, (int)total);
    }
    return len == 0u ? QW_STATUS_OK : QW_STATUS_ERR_FORMAT;
}

static QwStatus js_parse_scan_payload(JsHeader *h, const uint8_t *seg,
                                      size_t seg_len, JsScan *scan)
{
    int nscan;
    int i;
    if (seg_len < 4u) return QW_STATUS_ERR_FORMAT;
    nscan = seg[0];
    if (nscan < 1 || nscan > h->ncomp ||
        seg_len != (size_t)(4 + nscan * 2))
        return QW_STATUS_ERR_FORMAT;
    memset(scan, 0, sizeof(*scan));
    scan->ncomp = nscan;
    for (i = 0; i < nscan; ++i) {
        int id = seg[1 + i * 2];
        int tables = seg[2 + i * 2];
        int j;
        int found = -1;
        for (j = 0; j < h->ncomp; ++j) {
            if (h->comp[j].id == id) {
                found = j;
                break;
            }
        }
        if (found < 0) return QW_STATUS_ERR_FORMAT;
        for (j = 0; j < i; ++j) {
            if (scan->comp_index[j] == found) return QW_STATUS_ERR_FORMAT;
        }
        if ((tables >> 4) > 3 || (tables & 15) > 3)
            return QW_STATUS_ERR_FORMAT;
        scan->comp_index[i] = found;
        h->comp[found].td = tables >> 4;
        h->comp[found].ta = tables & 15;
    }
    scan->ss = seg[1 + nscan * 2];
    scan->se = seg[2 + nscan * 2];
    scan->ah = seg[3 + nscan * 2] >> 4;
    scan->al = seg[3 + nscan * 2] & 15;
    if (!h->supported) return QW_STATUS_OK;
    if (!h->progressive) {
        return scan->ss == 0 && scan->se == 63 && scan->ah == 0 &&
               scan->al == 0 ? QW_STATUS_OK : QW_STATUS_ERR_FORMAT;
    }
    if (scan->ss > scan->se || scan->se > 63 ||
        (scan->ss == 0 && scan->se != 0) ||
        (scan->ss > 0 && nscan != 1) || scan->ah > 13 || scan->al > 13 ||
        (scan->ah != 0 && scan->ah != scan->al + 1))
        return QW_STATUS_ERR_FORMAT;
    return QW_STATUS_OK;
}

static QwStatus js_parse_frame(JsIo *io, uint64_t pos, size_t len, int marker,
                               JsHeader *h, int *seen_sof)
{
    uint8_t head[6];
    uint8_t comps[3 * 4];
    int precision, ncomp, i;
    int progressive_marker = (marker == 0xc2 || marker == 0xc6 ||
                              marker == 0xca || marker == 0xce);
    QwStatus st;
    if (*seen_sof) return QW_STATUS_ERR_FORMAT;
    if (len < 6u) return QW_STATUS_ERR_FORMAT;
    st = js_pread(io, pos, head, 6u);
    if (st != QW_STATUS_OK) return st;
    precision = head[0];
    h->height = (uint32_t)(((uint32_t)head[1] << 8) | head[2]);
    h->width = (uint32_t)(((uint32_t)head[3] << 8) | head[4]);
    ncomp = head[5];
    if (h->width == 0u || h->height == 0u) return QW_STATUS_ERR_FORMAT;
    if (h->width > JS_MAX_DIMENSION || h->height > JS_MAX_DIMENSION)
        return QW_STATUS_ERR_RESOURCE_LIMIT;
    if (ncomp < 1 || ncomp > 255 || len != (size_t)(6 + ncomp * 3))
        return QW_STATUS_ERR_FORMAT;
    if (ncomp > JS_MAX_COMPONENTS) {
        h->fallback = QW_JPEG_STREAM_FALLBACK_UNSUPPORTED_COMPONENTS;
        h->supported = 0;
    }
    if (marker != 0xc0 && marker != 0xc2) {
        h->supported = 0;
        if (h->fallback == QW_JPEG_STREAM_FALLBACK_NONE) {
            h->fallback = (precision != 8)
                ? QW_JPEG_STREAM_FALLBACK_UNSUPPORTED_PRECISION
                : QW_JPEG_STREAM_FALLBACK_UNSUPPORTED_CODING;
        }
    } else if (precision != 8) {
        h->supported = 0;
        h->fallback = QW_JPEG_STREAM_FALLBACK_UNSUPPORTED_PRECISION;
    } else if (ncomp != 1 && ncomp != 3) {
        h->supported = 0;
        h->fallback = QW_JPEG_STREAM_FALLBACK_UNSUPPORTED_COMPONENTS;
    }
    if (ncomp <= JS_MAX_COMPONENTS) {
        st = js_pread(io, pos + 6u, comps, (size_t)(ncomp * 3));
        if (st != QW_STATUS_OK) return st;
        h->ncomp = ncomp;
        for (i = 0; i < ncomp; ++i) {
            JsComponent *c = &h->comp[i];
            int j;
            c->id = comps[i * 3];
            c->h = comps[i * 3 + 1] >> 4;
            c->v = comps[i * 3 + 1] & 15;
            c->tq = comps[i * 3 + 2];
            if (c->h < 1 || c->h > 4 || c->v < 1 || c->v > 4 ||
                c->tq > 3)
                return QW_STATUS_ERR_FORMAT;
            for (j = 0; j < i; ++j) {
                if (h->comp[j].id == c->id) return QW_STATUS_ERR_FORMAT;
            }
        }
    }
    h->progressive = progressive_marker;
    h->baseline = !progressive_marker;
    *seen_sof = 1;
    return QW_STATUS_OK;
}

static void js_finish_header(JsHeader *h)
{
    int i;
    h->max_h = 1;
    h->max_v = 1;
    if (h->ncomp <= 0 || h->ncomp > JS_MAX_COMPONENTS) return;
    for (i = 0; i < h->ncomp; ++i) {
        if (h->comp[i].h > h->max_h) h->max_h = h->comp[i].h;
        if (h->comp[i].v > h->max_v) h->max_v = h->comp[i].v;
    }
    h->mcu_x = (h->width + 8u * (uint32_t)h->max_h - 1u) /
               (8u * (uint32_t)h->max_h);
    h->mcu_y = (h->height + 8u * (uint32_t)h->max_v - 1u) /
               (8u * (uint32_t)h->max_v);
    for (i = 0; i < h->ncomp; ++i) {
        JsComponent *c = &h->comp[i];
        c->cw = (h->width * (uint32_t)c->h + (uint32_t)h->max_h - 1u) /
                (uint32_t)h->max_h;
        c->ch = (h->height * (uint32_t)c->v + (uint32_t)h->max_v - 1u) /
                (uint32_t)h->max_v;
        c->blocks_x = h->mcu_x * (uint32_t)c->h;
        c->blocks_y = h->mcu_y * (uint32_t)c->v;
        c->comp_blocks_x = (c->cw + 7u) / 8u;
        c->comp_blocks_y = (c->ch + 7u) / 8u;
        if (c->blocks_x < c->comp_blocks_x) c->blocks_x = c->comp_blocks_x;
        if (c->blocks_y < c->comp_blocks_y) c->blocks_y = c->comp_blocks_y;
    }
    if (h->ncomp == 1) {
        h->color = QW_JPEG_STREAM_COLOR_GRAY;
    } else if (h->ncomp == 3) {
        h->rgb_direct = 0;
        if (h->saw_adobe)
            h->rgb_direct = h->adobe_transform == 0;
        else if (!h->saw_jfif && h->comp[0].id == 'R' &&
                 h->comp[1].id == 'G' && h->comp[2].id == 'B')
            h->rgb_direct = 1;
        h->color = h->rgb_direct ? QW_JPEG_STREAM_COLOR_RGB
                                 : QW_JPEG_STREAM_COLOR_YCBCR;
    } else if (h->ncomp == 4) {
        h->color = (h->saw_adobe && h->adobe_transform == 2)
            ? QW_JPEG_STREAM_COLOR_YCCK : QW_JPEG_STREAM_COLOR_CMYK;
    } else {
        h->color = QW_JPEG_STREAM_COLOR_UNKNOWN;
    }
}

static QwStatus js_parse_header(JsIo *io, JsHeader *h)
{
    uint64_t pos = 2u;
    int seen_sof = 0;
    int seen_sos = 0;
    uint8_t soi[2];
    QwStatus st;
    memset(h, 0, sizeof(*h));
    h->supported = 1;
    if (io->total_size < 2u) return QW_STATUS_ERR_FORMAT;
    st = js_pread(io, 0u, soi, 2u);
    if (st != QW_STATUS_OK) return st;
    if (soi[0] != 0xffu || soi[1] != 0xd8u) return QW_STATUS_ERR_FORMAT;
    while (!seen_sos) {
        uint8_t b;
        int marker;
        uint64_t marker_off;
        uint16_t len;
        uint64_t payload;
        size_t payload_len;
        if (pos >= io->total_size) return QW_STATUS_ERR_FORMAT;
        st = js_pread(io, pos, &b, 1u);
        if (st != QW_STATUS_OK) return st;
        if (b != 0xffu) return QW_STATUS_ERR_FORMAT;
        marker_off = pos;
        ++pos;
        do {
            if (pos >= io->total_size) return QW_STATUS_ERR_FORMAT;
            st = js_pread(io, pos, &b, 1u);
            if (st != QW_STATUS_OK) return st;
            ++pos;
        } while (b == 0xffu);
        if (b == 0x00u || (b >= 0xd0u && b <= 0xd7u))
            return QW_STATUS_ERR_FORMAT;
        marker = b;
        if (marker == 0x01 || marker == 0xd8) continue;
        if (marker == 0xd9) return QW_STATUS_ERR_FORMAT;
        if (pos > io->total_size - 2u) return QW_STATUS_ERR_FORMAT;
        if (js_read_u16_at(io, pos, &len) != 0) return QW_STATUS_ERR_FORMAT;
        pos += 2u;
        if (len < 2u) return QW_STATUS_ERR_FORMAT;
        payload = pos;
        payload_len = (size_t)(len - 2u);
        if ((uint64_t)payload_len > io->total_size - pos)
            return QW_STATUS_ERR_FORMAT;
        pos += (uint64_t)payload_len;

        if (marker == 0xdb) {
            st = js_parse_dqt(io, payload, payload_len, h);
            if (st != QW_STATUS_OK) return st;
        } else if (marker == 0xc4) {
            st = js_parse_dht(io, payload, payload_len, h);
            if (st != QW_STATUS_OK) return st;
        } else if (marker == 0xdd) {
            uint8_t d[2];
            if (payload_len != 2u) return QW_STATUS_ERR_FORMAT;
            st = js_pread(io, payload, d, 2u);
            if (st != QW_STATUS_OK) return st;
            h->restart_interval = (d[0] << 8) | d[1];
        } else if (js_is_sof_marker(marker)) {
            st = js_parse_frame(io, payload, payload_len, marker, h, &seen_sof);
            if (st != QW_STATUS_OK) return st;
        } else if (marker == 0xe0 || marker == 0xee) {
            uint8_t a[16];
            size_t n = payload_len < sizeof(a) ? payload_len : sizeof(a);
            if (n > 0u) {
                st = js_pread(io, payload, a, n);
                if (st != QW_STATUS_OK) return st;
            }
            if (marker == 0xe0 && n >= 5u &&
                memcmp(a, "JFIF", 4u) == 0)
                h->saw_jfif = 1;
            if (marker == 0xee && n >= 12u &&
                memcmp(a, "Adobe", 5u) == 0) {
                h->saw_adobe = 1;
                h->adobe_transform = a[11];
            }
        } else if ((marker >= 0xe0 && marker <= 0xef) ||
                   marker == 0xfe) {
            /* opaque APP/COM payload, skipped without a callback */
        } else if (marker == 0xda) {
            uint8_t seg[2 + 4 + 2 * JS_MAX_COMPONENTS + 2];
            if (!seen_sof || payload_len < 4u ||
                payload_len > sizeof(seg))
                return QW_STATUS_ERR_FORMAT;
            st = js_pread(io, payload, seg, payload_len);
            if (st != QW_STATUS_OK) return st;
            st = js_parse_scan_payload(h, seg, payload_len, &h->first_scan);
            if (st != QW_STATUS_OK) return st;
            h->first_sos_offset = marker_off;
            h->entropy_start = pos;
            seen_sos = 1;
        } else if (marker >= 0xe0 && marker <= 0xef) {
            /* handled above */
        } else {
            /* Unknown/reserved marker with a length: skip it for header
             * robustness.  Codings we cannot decode are detected at SOF or
             * during scan handling. */
        }
    }
    if (!seen_sof) return QW_STATUS_ERR_FORMAT;
    js_finish_header(h);
    if (h->supported && (h->ncomp != 1 && h->ncomp != 3))
        h->supported = 0;
    if (h->supported && h->fallback == 0u &&
        (h->width == 0u || h->height == 0u))
        return QW_STATUS_ERR_FORMAT;
    return QW_STATUS_OK;
}

/* ------------------------------------------------------------------ */
/* Request geometry / mapping                                          */
/* ------------------------------------------------------------------ */

typedef struct JsRequest {
    uint32_t sampling;       /* 1 = nearest window, 2 = rational full image */
    uint32_t window_x, window_y, window_w, window_h;
    uint32_t out_w, out_h;
    uint32_t scaled_w, scaled_h;
    uint32_t scale_num, scale_den;
    int64_t origin_x, origin_y;
    uint64_t out_bytes;
    uint32_t *x_map;
    uint32_t *y_map;
    uint64_t map_bytes;
    uint32_t min_sx, max_sx, min_sy, max_sy;
    int has_pixels;
} JsRequest;

static uint32_t js_nearest_index(uint32_t index, uint32_t source,
                                 uint32_t target)
{
    uint64_t value = ((uint64_t)2u * index + 1u) * (uint64_t)source /
                     ((uint64_t)2u * target);
    return value >= source ? source - 1u : (uint32_t)value;
}

static uint32_t js_rational_index(int64_t scaled,
                                  uint32_t source_len, uint32_t scaled_len,
                                  uint32_t scale_num, uint32_t scale_den,
                                  int *valid)
{
    uint64_t value;
    /* Canonical sampling-2 mapping uses the rounded scaled content size
     * (dw/dh), not the unreduced scale ratio.  When src*num/den is not an
     * integer these differ by one source pixel for some rows/columns. */
    (void)scale_num;
    (void)scale_den;
    if (scaled < 0 || (uint64_t)scaled >= (uint64_t)scaled_len) {
        *valid = 0;
        return 0u;
    }
    value = ((uint64_t)2u * (uint64_t)scaled + 1u) *
            (uint64_t)source_len / ((uint64_t)2u * (uint64_t)scaled_len);
    if (value >= source_len) value = source_len - 1u;
    *valid = 1;
    return (uint32_t)value;
}

static QwStatus js_validate_request(const QwJpegStreamOptions *options,
                                    const JsHeader *h, JsRequest *rq)
{
    uint32_t sampling;
    uint32_t out_w, out_h;
    uint64_t out_bytes;
    memset(rq, 0, sizeof(*rq));
    if (options->width == 0u || options->height == 0u ||
        options->sampling > 2u)
        return QW_STATUS_ERR_INVALID_ARGUMENT;
    sampling = options->sampling == 0u ? 1u : options->sampling;
    if (sampling == 1u) {
        if (options->x > h->width || options->y > h->height ||
            options->width > h->width - options->x ||
            options->height > h->height - options->y)
            return QW_STATUS_ERR_INVALID_ARGUMENT;
        out_w = options->out_width ? options->out_width : options->width;
        out_h = options->out_height ? options->out_height : options->height;
        rq->window_x = options->x;
        rq->window_y = options->y;
        rq->window_w = options->width;
        rq->window_h = options->height;
        rq->scale_num = options->scale_num;
        rq->scale_den = options->scale_den;
        rq->min_sx = options->x;
        rq->max_sx = options->x + options->width - 1u;
        rq->min_sy = options->y;
        rq->max_sy = options->y + options->height - 1u;
        rq->has_pixels = 1;
    } else {
        uint64_t sw, sh;
        int64_t last_x, last_y;
        if (options->scale_num == 0u || options->scale_den == 0u ||
            options->x != 0u || options->y != 0u ||
            options->width > h->width || options->height > h->height)
            return QW_STATUS_ERR_INVALID_ARGUMENT;
        out_w = options->out_width ? options->out_width : options->width;
        out_h = options->out_height ? options->out_height : options->height;
        sw = ((uint64_t)h->width * options->scale_num +
              options->scale_den / 2u) / options->scale_den;
        sh = ((uint64_t)h->height * options->scale_num +
              options->scale_den / 2u) / options->scale_den;
        if (sw == 0u) sw = 1u;
        if (sh == 0u) sh = 1u;
        if (sw > UINT32_MAX || sh > UINT32_MAX)
            return QW_STATUS_ERR_RESOURCE_LIMIT;
        rq->scaled_w = (uint32_t)sw;
        rq->scaled_h = (uint32_t)sh;
        rq->origin_x = options->scale_origin_x;
        rq->origin_y = options->scale_origin_y;
        rq->window_x = 0u;
        rq->window_y = 0u;
        rq->window_w = options->width;
        rq->window_h = options->height;
        rq->scale_num = options->scale_num;
        rq->scale_den = options->scale_den;
        if (rq->origin_x > INT64_MAX - (int64_t)out_w ||
            rq->origin_y > INT64_MAX - (int64_t)out_h ||
            rq->origin_x < INT64_MIN + (int64_t)out_w ||
            rq->origin_y < INT64_MIN + (int64_t)out_h)
            return QW_STATUS_ERR_RESOURCE_LIMIT;
        last_x = rq->scaled_w - 1;
        last_y = rq->scaled_h - 1;
        {
            int64_t first_valid_x = rq->origin_x < 0 ? -rq->origin_x : 0;
            int64_t first_valid_y = rq->origin_y < 0 ? -rq->origin_y : 0;
            int64_t max_out_x = (int64_t)out_w - 1;
            int64_t max_out_y = (int64_t)out_h - 1;
            int64_t max_x = last_x - rq->origin_x;
            int64_t max_y = last_y - rq->origin_y;
            int vx, vy;
            if (max_x < max_out_x) max_out_x = max_x;
            if (max_y < max_out_y) max_out_y = max_y;
            if (first_valid_x <= max_out_x && first_valid_y <= max_out_y) {
                int64_t lx = first_valid_x + rq->origin_x;
                int64_t ly = first_valid_y + rq->origin_y;
                (void)lx;
                (void)ly;
                rq->min_sx = js_rational_index(
                    rq->origin_x + first_valid_x,
                    options->width, rq->scaled_w,
                    options->scale_num, options->scale_den, &vx);
                rq->max_sx = js_rational_index(
                    rq->origin_x + max_out_x,
                    options->width, rq->scaled_w,
                    options->scale_num, options->scale_den, &vx);
                rq->min_sy = js_rational_index(
                    rq->origin_y + first_valid_y,
                    options->height, rq->scaled_h,
                    options->scale_num, options->scale_den, &vy);
                rq->max_sy = js_rational_index(
                    rq->origin_y + max_out_y,
                    options->height, rq->scaled_h,
                    options->scale_num, options->scale_den, &vy);
                rq->has_pixels = 1;
            } else {
                rq->has_pixels = 0;
            }
        }
    }
    if (out_w == 0u || out_h == 0u) return QW_STATUS_ERR_INVALID_ARGUMENT;
    if ((uint64_t)out_w > UINT64_MAX / ((uint64_t)out_h * 4u))
        return QW_STATUS_ERR_RESOURCE_LIMIT;
    out_bytes = (uint64_t)out_w * (uint64_t)out_h * 4u;
    if (out_bytes > (uint64_t)SIZE_MAX) return QW_STATUS_ERR_RESOURCE_LIMIT;
    rq->sampling = sampling;
    rq->out_w = out_w;
    rq->out_h = out_h;
    rq->out_bytes = out_bytes;
    return QW_STATUS_OK;
}

/* ------------------------------------------------------------------ */
/* Plan, allocation ledger and maps                                    */
/* ------------------------------------------------------------------ */

enum {
    JS_MODE_STREAM = 0,
    JS_MODE_COEFF = 1,
    JS_MODE_ACCUM = 2
};

typedef struct JsPlan {
    int mode;
    uint32_t path;
    int ncomp;
    int out_components;       /* 1 for gray output, 3 for RGB */
    int stream_grayscale;     /* baseline non-interleaved grayscale stream */
    uint32_t bx0[4], bx1[4], by0[4], by1[4];
    uint32_t tbw[4], tbh[4];
    uint32_t row_blocks;
    uint32_t bands;
    uint32_t band_cblocks[4]; /* component block rows per band (stream) */
    uint32_t band_src_h;
    uint64_t map_bytes;
    uint64_t row_coeff_bytes;
    uint64_t band_plane_bytes;
    uint64_t prev_row_bytes;
    uint64_t coeff_bytes;
    uint64_t plane_bytes;
    uint64_t mask_nz_bytes;
    uint64_t mask_neg_bytes;
    uint64_t accum_bytes;
    uint32_t accum_slots[4];
    uint32_t accum_slot_total;
    uint64_t work_bytes;
    uint64_t target_coeff_bytes;
} JsPlan;

static uint64_t js_mul_sat(uint64_t a, uint64_t b)
{
    if (a != 0u && b > UINT64_MAX / a) return UINT64_MAX;
    return a * b;
}

static uint64_t js_add_sat(uint64_t a, uint64_t b)
{
    if (a > UINT64_MAX - b) return UINT64_MAX;
    return a + b;
}

static void js_compute_targets(const JsHeader *h, const JsRequest *rq,
                               int margin_blocks, uint32_t bx0[4],
                               uint32_t bx1[4], uint32_t by0[4],
                               uint32_t by1[4])
{
    int c;
    for (c = 0; c < 4; ++c) {
        bx0[c] = 1u;
        bx1[c] = 0u;
        by0[c] = 1u;
        by1[c] = 0u;
    }
    if (!rq->has_pixels) return;
    for (c = 0; c < h->ncomp; ++c) {
        const JsComponent *comp = &h->comp[c];
        uint64_t cx0, cx1, cy0, cy1;
        uint64_t bx_lo, bx_hi, by_lo, by_hi;
        if (comp->comp_blocks_x == 0u || comp->comp_blocks_y == 0u) continue;
        cx0 = (uint64_t)rq->min_sx * (uint64_t)comp->h /
              (uint64_t)h->max_h;
        cx1 = (uint64_t)rq->max_sx * (uint64_t)comp->h /
              (uint64_t)h->max_h;
        cy0 = (uint64_t)rq->min_sy * (uint64_t)comp->v /
              (uint64_t)h->max_v;
        cy1 = (uint64_t)rq->max_sy * (uint64_t)comp->v /
              (uint64_t)h->max_v;
        if (comp->h * 2 == h->max_h) {
            if (cx0 > 0u) --cx0;
            if (cx1 + 1u < comp->cw) ++cx1;
        }
        if (comp->v * 2 == h->max_v) {
            if (cy0 > 0u) --cy0;
            if (cy1 + 1u < comp->ch) ++cy1;
        }
        if (cx0 >= comp->cw) cx0 = comp->cw - 1u;
        if (cx1 >= comp->cw) cx1 = comp->cw - 1u;
        if (cy0 >= comp->ch) cy0 = comp->ch - 1u;
        if (cy1 >= comp->ch) cy1 = comp->ch - 1u;
        bx_lo = cx0 / 8u;
        bx_hi = cx1 / 8u;
        by_lo = cy0 / 8u;
        by_hi = cy1 / 8u;
        if (margin_blocks > 0) {
            uint64_t m = (uint64_t)margin_blocks;
            bx_lo = bx_lo > m ? bx_lo - m : 0u;
            by_lo = by_lo > m ? by_lo - m : 0u;
            bx_hi += m;
            by_hi += m;
        }
        if (bx_lo >= comp->comp_blocks_x) bx_lo = comp->comp_blocks_x - 1u;
        if (bx_hi >= comp->comp_blocks_x) bx_hi = comp->comp_blocks_x - 1u;
        if (by_lo >= comp->comp_blocks_y) by_lo = comp->comp_blocks_y - 1u;
        if (by_hi >= comp->comp_blocks_y) by_hi = comp->comp_blocks_y - 1u;
        bx0[c] = (uint32_t)bx_lo;
        bx1[c] = (uint32_t)bx_hi;
        by0[c] = (uint32_t)by_lo;
        by1[c] = (uint32_t)by_hi;
    }
}

/* Fills plan geometry and returns OK, or RESOURCE_LIMIT for arithmetic
 * overflow.  Budget selection happens separately so the required working set
 * can be reported on refusal. */
static QwStatus js_plan_geometry(const JsHeader *h, const JsRequest *rq,
                                 JsPlan *p)
{
    int c;
    int ncomp = h->ncomp;
    int stream;
    uint64_t map_bytes;
    memset(p, 0, sizeof(*p));
    p->ncomp = ncomp;
    p->out_components = ncomp == 1 ? 1 : 3;
    map_bytes = js_add_sat((uint64_t)rq->out_w * 4u,
                           (uint64_t)rq->out_h * 4u);
    p->map_bytes = map_bytes;
    js_compute_targets(h, rq, 1, p->bx0, p->bx1, p->by0, p->by1);
    for (c = 0; c < ncomp; ++c) {
        if (p->bx0[c] <= p->bx1[c])
            p->tbw[c] = p->bx1[c] - p->bx0[c] + 1u;
        else
            p->tbw[c] = 0u;
        if (p->by0[c] <= p->by1[c])
            p->tbh[c] = p->by1[c] - p->by0[c] + 1u;
        else
            p->tbh[c] = 0u;
        if (p->tbw[c] != 0u && p->tbh[c] != 0u) {
            uint64_t blocks = (uint64_t)p->tbw[c] * (uint64_t)p->tbh[c];
            uint64_t cb = js_mul_sat(blocks, 128u);
            uint64_t pb = js_mul_sat(blocks, 64u);
            uint64_t mask = js_mul_sat(
                (uint64_t)h->comp[c].blocks_x * (uint64_t)h->comp[c].blocks_y,
                8u);
            p->target_coeff_bytes = js_add_sat(p->target_coeff_bytes, cb);
            p->coeff_bytes = js_add_sat(p->coeff_bytes, cb);
            p->plane_bytes = js_add_sat(p->plane_bytes, pb);
            p->mask_nz_bytes = js_add_sat(p->mask_nz_bytes, mask);
        }
    }
    stream = !h->progressive &&
             ((ncomp == 1 && h->first_scan.ncomp == 1) ||
              (ncomp > 1 && h->first_scan.ncomp == ncomp));
    if (stream) {
        p->mode = JS_MODE_STREAM;
        p->path = QW_JPEG_STREAM_PATH_SEQUENTIAL_SCAN;
        if (ncomp == 1 && h->first_scan.ncomp == 1) {
            p->stream_grayscale = 1;
            p->row_blocks = h->comp[0].comp_blocks_x;
            p->bands = h->comp[0].comp_blocks_y;
            p->band_cblocks[0] = 1u;
            p->band_src_h = 8u;
        } else {
            uint64_t row_blocks = 0u;
            p->bands = h->mcu_y;
            p->band_src_h = 8u * (uint32_t)h->max_v;
            for (c = 0; c < ncomp; ++c) {
                row_blocks += (uint64_t)h->comp[c].h *
                              (uint64_t)h->comp[c].v;
                p->band_cblocks[c] = (uint32_t)h->comp[c].v;
            }
            row_blocks *= (uint64_t)h->mcu_x;
            if (row_blocks > UINT32_MAX) return QW_STATUS_ERR_RESOURCE_LIMIT;
            p->row_blocks = (uint32_t)row_blocks;
        }
        p->row_coeff_bytes = js_mul_sat((uint64_t)p->row_blocks, 128u);
        for (c = 0; c < ncomp; ++c) {
            uint64_t plane = js_mul_sat((uint64_t)p->tbw[c] * 8u,
                                        (uint64_t)p->band_cblocks[c] * 8u);
            plane = js_mul_sat(plane, 1u);
            (void)plane;
            p->band_plane_bytes = js_add_sat(
                p->band_plane_bytes,
                js_mul_sat((uint64_t)p->tbw[c] * 8u,
                           (uint64_t)p->band_cblocks[c] * 8u));
            p->prev_row_bytes = js_add_sat(p->prev_row_bytes,
                                           (uint64_t)p->tbw[c] * 8u);
        }
        return QW_STATUS_OK;
    }
    if (!h->progressive) {
        p->mode = JS_MODE_COEFF;
        p->path = QW_JPEG_STREAM_PATH_BASELINE_COEFF;
        return QW_STATUS_OK;
    }
    /* Progressive choice gets finalized in js_plan_budget. */
    p->mode = -1;
    p->path = QW_JPEG_STREAM_PATH_NONE;
    p->mask_neg_bytes = p->mask_nz_bytes;
    if (rq->out_w != 0u && rq->out_h != 0u) {
        uint64_t pixels = (uint64_t)rq->out_w * (uint64_t)rq->out_h;
        uint64_t slots = 0u;
        for (c = 0; c < ncomp; ++c) {
            uint32_t s = 1u;
            if (h->comp[c].h * 2 == h->max_h) s *= 2u;
            if (h->comp[c].v * 2 == h->max_v) s *= 2u;
            p->accum_slots[c] = s;
            slots += (uint64_t)s;
        }
        p->accum_slot_total = (uint32_t)slots;
        p->accum_bytes = js_mul_sat(js_mul_sat(pixels, slots), 4u);
    }
    return QW_STATUS_OK;
}

static QwStatus js_plan_budget(const JsHeader *h, const QwJpegStreamOptions *opt,
                               JsPlan *p, uint64_t *out_required)
{
    uint64_t margin = 65536u;
    uint64_t limit = opt->max_working_bytes;
    uint64_t work;
    (void)h;
    if (p->mode == JS_MODE_STREAM) {
        work = js_add_sat(js_add_sat(p->map_bytes, p->row_coeff_bytes),
                          js_add_sat(p->band_plane_bytes,
                                     p->prev_row_bytes));
        work = js_add_sat(work, margin);
        p->work_bytes = work;
        *out_required = work;
        if (work > (uint64_t)SIZE_MAX) return QW_STATUS_ERR_RESOURCE_LIMIT;
        if (limit != 0u && work > limit) return QW_STATUS_ERR_RESOURCE_LIMIT;
        return QW_STATUS_OK;
    }
    if (!h->progressive) {
        work = js_add_sat(js_add_sat(p->map_bytes, p->coeff_bytes),
                          p->plane_bytes);
        work = js_add_sat(work, margin);
        p->work_bytes = work;
        *out_required = work;
        if (work > (uint64_t)SIZE_MAX) return QW_STATUS_ERR_RESOURCE_LIMIT;
        if (limit != 0u && work > limit) return QW_STATUS_ERR_RESOURCE_LIMIT;
        return QW_STATUS_OK;
    }
    {
        uint64_t coeff_work = js_add_sat(
            js_add_sat(p->map_bytes, p->mask_nz_bytes),
            js_add_sat(js_add_sat(p->coeff_bytes, p->plane_bytes), margin));
        uint64_t accum_work = js_add_sat(
            js_add_sat(p->map_bytes,
                       js_add_sat(p->mask_nz_bytes, p->mask_neg_bytes)),
            js_add_sat(p->accum_bytes, margin));
        /* Small target ROs use retained coefficients (exact IDCT/upsample).
         * Large windows/overviews use output-sized accumulation so a 100MP
         * frame never needs a frame-sized coefficient or pixel plane. */
        if (p->coeff_bytes <= UINT64_C(8) * 1024u * 1024u &&
            (limit == 0u || coeff_work <= limit)) {
            p->mode = JS_MODE_COEFF;
            p->path = QW_JPEG_STREAM_PATH_PROGRESSIVE_COEFF;
            work = coeff_work;
        } else if (limit == 0u || accum_work <= limit) {
            p->mode = JS_MODE_ACCUM;
            p->path = QW_JPEG_STREAM_PATH_PROGRESSIVE_ACCUMULATE;
            work = accum_work;
        } else if (coeff_work <= limit) {
            p->mode = JS_MODE_COEFF;
            p->path = QW_JPEG_STREAM_PATH_PROGRESSIVE_COEFF;
            work = coeff_work;
        } else {
            p->mode = coeff_work <= accum_work ? JS_MODE_COEFF : JS_MODE_ACCUM;
            p->path = p->mode == JS_MODE_COEFF
                ? QW_JPEG_STREAM_PATH_PROGRESSIVE_COEFF
                : QW_JPEG_STREAM_PATH_PROGRESSIVE_ACCUMULATE;
            work = coeff_work <= accum_work ? coeff_work : accum_work;
            p->work_bytes = work;
            *out_required = work;
            return QW_STATUS_ERR_RESOURCE_LIMIT;
        }
        p->work_bytes = work;
        *out_required = work;
        if (work > (uint64_t)SIZE_MAX) return QW_STATUS_ERR_RESOURCE_LIMIT;
        return QW_STATUS_OK;
    }
}

static QwStatus js_build_maps(const JsHeader *h, const JsRequest *rq,
                              uint32_t *x_map, uint32_t *y_map)
{
    uint32_t ox, oy;
    (void)h;
    for (ox = 0u; ox < rq->out_w; ++ox) {
        if (rq->sampling == 2u) {
            int valid;
            uint32_t sx = js_rational_index(
                rq->origin_x + (int64_t)ox, rq->window_w, rq->scaled_w,
                rq->scale_num, rq->scale_den, &valid);
            x_map[ox] = valid ? sx : JS_NO_ROW;
        } else {
            x_map[ox] = rq->window_x +
                        js_nearest_index(ox, rq->window_w, rq->out_w);
        }
    }
    for (oy = 0u; oy < rq->out_h; ++oy) {
        if (rq->sampling == 2u) {
            int valid;
            uint32_t sy = js_rational_index(
                rq->origin_y + (int64_t)oy, rq->window_h, rq->scaled_h,
                rq->scale_num, rq->scale_den, &valid);
            y_map[oy] = valid ? sy : JS_NO_ROW;
        } else {
            y_map[oy] = rq->window_y +
                        js_nearest_index(oy, rq->window_h, rq->out_h);
        }
    }
    return QW_STATUS_OK;
}

typedef struct JsMem {
    uint64_t current;
    uint64_t peak;
    uint64_t limit; /* 0 = no cap */
} JsMem;

static void *js_mem_alloc(JsMem *mem, uint64_t bytes, int zero)
{
    void *p;
    if (bytes == 0u) return NULL;
    if (bytes > (uint64_t)SIZE_MAX) return NULL;
    if (mem->limit != 0u &&
        (mem->current > mem->limit || bytes > mem->limit - mem->current))
        return NULL;
    p = zero ? calloc((size_t)bytes, 1u) : malloc((size_t)bytes);
    if (p == NULL) return NULL;
    mem->current += bytes;
    if (mem->current > mem->peak) mem->peak = mem->current;
    return p;
}

static void js_mem_free(JsMem *mem, void *p, uint64_t bytes)
{
    if (p != NULL) free(p);
    if (mem->current >= bytes) mem->current -= bytes;
    else mem->current = 0u;
}

#include "jpeg_stream_entropy.inc"
#include "jpeg_stream_progressive.inc"
