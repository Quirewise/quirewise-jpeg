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

/* ------------------------------------------------------------------ */
/* Shared transform and entropy helpers                                */
/* ------------------------------------------------------------------ */

static void js_idct_block(const int16_t *coeff, const uint16_t *qt,
                          uint8_t *out, size_t stride)
{
    double tmp[64];
    int u, v, x, y;
    int rows = 8;
    static const int16_t zeros[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
    while (rows > 1 &&
           memcmp(coeff + (rows - 1) * 8, zeros, sizeof(zeros)) == 0)
        --rows;
    if (rows == 1 && memcmp(coeff + 1, zeros, 7u * sizeof(*coeff)) == 0) {
        double dc = (double)coeff[0] * (double)qt[0] *
                    js_idct_basis[0][0] * 0.5;
        int value = (int)(dc * js_idct_basis[0][0] * 0.5 + 128.5);
        if (value < 0) value = 0;
        else if (value > 255) value = 255;
        for (y = 0; y < 8; ++y)
            memset(out + (size_t)y * stride, value, 8u);
        return;
    }
    for (v = 0; v < rows; ++v) {
        double blk[8];
        for (u = 0; u < 8; ++u)
            blk[u] = (double)coeff[v * 8 + u] * (double)qt[v * 8 + u];
        for (x = 0; x < 8; ++x) {
            double sum = 0.0;
            for (u = 0; u < 8; ++u)
                sum += blk[u] * js_idct_basis[x][u];
            tmp[v * 8 + x] = sum * 0.5;
        }
    }
    for (y = 0; y < 8; ++y) {
        for (x = 0; x < 8; ++x) {
            double sum = 0.0;
            int value;
            for (v = 0; v < rows; ++v)
                sum += tmp[v * 8 + x] * js_idct_basis[y][v];
            value = (int)(sum * 0.5 + 128.5);
            if (value < 0) value = 0;
            else if (value > 255) value = 255;
            out[(size_t)y * stride + (size_t)x] = (uint8_t)value;
        }
    }
}

typedef struct JsEntropy {
    JsIo *io;
    uint32_t bitbuf;
    int bitcnt;
    int hit_marker;
    int marker;
    int eobrun;
    int error;
    QwStatus error_status;
} JsEntropy;

static void js_entropy_init(JsEntropy *e, JsIo *io)
{
    memset(e, 0, sizeof(*e));
    e->io = io;
}

/* Returns 1 with a data byte; 0 when a marker was reached (e->hit_marker set)
 * or the stream ended; sets e->error_status on I/O/cancel/truncation. The
 * marker code itself was consumed and is stored in e->marker. */
static int js_entropy_byte(JsEntropy *e, int *out)
{
    int b = 0;
    int r;
    if (e->error) return 0;
    if (e->hit_marker) {
        e->error = 1;
        if (e->error_status == QW_STATUS_OK)
            e->error_status = QW_STATUS_ERR_FORMAT;
        return 0;
    }
    r = js_io_byte(e->io, &b);
    if (r < 0) {
        e->error = 1;
        e->error_status = (QwStatus)(-r);
        return 0;
    }
    if (r == 0) {
        e->error = 1;
        e->error_status = QW_STATUS_ERR_FORMAT;
        return 0;
    }
    if (b != 0xff) {
        *out = b;
        return 1;
    }
    for (;;) {
        r = js_io_byte(e->io, &b);
        if (r < 0) {
            e->error = 1;
            e->error_status = (QwStatus)(-r);
            return 0;
        }
        if (r == 0) {
            e->error = 1;
            e->error_status = QW_STATUS_ERR_FORMAT;
            return 0;
        }
        if (b == 0xff) continue;
        if (b == 0x00) {
            *out = 0xff;
            return 1;
        }
        e->marker = b;
        e->hit_marker = 1;
        return 0;
    }
}

static int js_get_bit(JsEntropy *e)
{
    int b;
    if (e->bitcnt == 0) {
        if (!js_entropy_byte(e, &b)) {
            e->error = 1;
            if (e->error_status == QW_STATUS_OK)
                e->error_status = QW_STATUS_ERR_FORMAT;
            return 0;
        }
        e->bitbuf = (uint32_t)b;
        e->bitcnt = 8;
    }
    --e->bitcnt;
    return (int)((e->bitbuf >> e->bitcnt) & 1u);
}

static int js_get_bits(JsEntropy *e, int count)
{
    uint32_t value = 0;
    int i;
    if (count <= 0 || count > 16) return 0;
    for (i = 0; i < count; ++i)
        value = (value << 1) | (uint32_t)js_get_bit(e);
    return (int)value;
}

static int js_huff_decode(JsEntropy *e, const JsHuffman *h)
{
    int32_t code = 0;
    int length;
    if (!h->valid) {
        e->error = 1;
        e->error_status = QW_STATUS_ERR_FORMAT;
        return 0;
    }
    for (length = 1; length <= 16; ++length) {
        code = (code << 1) | js_get_bit(e);
        if (h->maxcode[length] >= 0 && code <= h->maxcode[length]) {
            int index = h->valptr[length] + (int)(code - h->mincode[length]);
            if (index < 0 || index >= 256) {
                e->error = 1;
                e->error_status = QW_STATUS_ERR_FORMAT;
                return 0;
            }
            return h->values[index];
        }
    }
    e->error = 1;
    e->error_status = QW_STATUS_ERR_FORMAT;
    return 0;
}

static int js_extend(int value, int bits)
{
    if (bits <= 0 || bits > 16) return 0;
    if (value < (1 << (bits - 1))) value -= (1 << bits) - 1;
    return value;
}

static QwStatus js_entropy_next_marker(JsEntropy *e, int *out_marker)
{
    int b, r;
    if (e->hit_marker) {
        *out_marker = e->marker;
        e->hit_marker = 0;
        return QW_STATUS_OK;
    }
    e->bitcnt = 0;
    e->bitbuf = 0;
    e->error = 0;
    e->error_status = QW_STATUS_OK;
    for (;;) {
        r = js_io_byte(e->io, &b);
        if (r < 0) return (QwStatus)(-r);
        if (r == 0) return QW_STATUS_ERR_FORMAT;
        if (b != 0xff) continue;
        do {
            r = js_io_byte(e->io, &b);
            if (r < 0) return (QwStatus)(-r);
            if (r == 0) return QW_STATUS_ERR_FORMAT;
        } while (b == 0xff);
        if (b == 0x00) continue;
        *out_marker = b;
        return QW_STATUS_OK;
    }
}

static QwStatus js_entropy_restart(JsEntropy *e, int *pred)
{
    int marker = 0;
    QwStatus st;
    e->bitcnt = 0;
    e->bitbuf = 0;
    e->hit_marker = 0;
    e->error = 0;
    e->error_status = QW_STATUS_OK;
    st = js_entropy_next_marker(e, &marker);
    if (st != QW_STATUS_OK) return st;
    if (marker < 0xd0 || marker > 0xd7) return QW_STATUS_ERR_FORMAT;
    e->eobrun = 0;
    pred[0] = pred[1] = pred[2] = pred[3] = 0;
    return QW_STATUS_OK;
}

#define JS_CHECKPOINT_CAP 8192u

typedef struct JsCheckpoint {
    uint32_t row;
    uint32_t bitbuf;
    int32_t bitcnt;
    int32_t pred[4];
    uint64_t io_offset;
} JsCheckpoint;

struct QwJpegStreamSession {
    QwJpegStreamReadAtFn read_at;
    void *user;
    uint64_t total_size;
    uint32_t width, height;
    int ncomp;
    int progressive;
    int stream_gray;
    uint64_t first_sos_offset;
    uint64_t entropy_start;
    JsHeader header;
    JsIo io;
    JsCheckpoint *checkpoints;
    uint32_t checkpoint_count;
    uint32_t checkpoint_cap;
    uint64_t index_bytes;
};

typedef struct JsRun {
    uint64_t first_band;
    uint64_t last_band;
    int have_band;
    uint32_t flags;
    uint32_t resumed;
    uint64_t resume_first_row;
    uint64_t checkpoints;
    uint64_t mcus_scanned;
    uint64_t blocks_decoded;
    uint64_t rows_scanned;
    uint64_t mcus_units;
} JsRun;

static void js_checkpoint_put(QwJpegStreamSession *s, JsRun *run,
                              uint32_t row, const JsEntropy *e,
                              const int32_t *pred)
{
    uint32_t lo = 0u, hi = s->checkpoint_count;
    JsCheckpoint *cp;
    if (s->checkpoints == NULL || s->checkpoint_count >= s->checkpoint_cap)
        return;
    while (lo < hi) {
        uint32_t mid = lo + (hi - lo) / 2u;
        if (s->checkpoints[mid].row < row) lo = mid + 1u;
        else hi = mid;
    }
    if (lo < s->checkpoint_count && s->checkpoints[lo].row == row) {
        cp = &s->checkpoints[lo];
    } else if (lo == s->checkpoint_count) {
        cp = &s->checkpoints[s->checkpoint_count++];
    } else {
        /* Rows are saved contiguously from a resumed band; an insertion
         * before an existing later row would require shifting. That only
         * happens after an out-of-order resume if the previous call had
         * scanned further than this one, in which case the row already
         * exists. Keep the latest existing value and do not shift. */
        return;
    }
    cp->row = row;
    cp->bitbuf = e->bitbuf;
    cp->bitcnt = e->bitcnt;
    memcpy(cp->pred, pred, sizeof(cp->pred));
    cp->io_offset = js_io_tell(e->io);
    if (run != NULL) run->checkpoints = s->checkpoint_count;
}

static const JsCheckpoint *js_checkpoint_find(const QwJpegStreamSession *s,
                                              uint32_t max_row)
{
    uint32_t lo = 0u, hi = s->checkpoint_count, found = s->checkpoint_count;
    if (s->checkpoints == NULL || s->checkpoint_count == 0u) return NULL;
    while (lo < hi) {
        uint32_t mid = lo + (hi - lo) / 2u;
        if (s->checkpoints[mid].row <= max_row) lo = mid + 1u;
        else hi = mid;
    }
    found = lo;
    if (found == 0u) return NULL;
    return &s->checkpoints[found - 1u];
}

static void js_session_refresh_signature(QwJpegStreamSession *s,
                                         const JsHeader *h, JsPlan *p)
{
    int same = s->width == h->width && s->height == h->height &&
               s->ncomp == h->ncomp &&
               s->progressive == h->progressive &&
               s->first_sos_offset == h->first_sos_offset &&
               s->entropy_start == h->entropy_start &&
               s->stream_gray == p->stream_grayscale;
    if (!same) {
        s->checkpoint_count = 0u;
        s->width = h->width;
        s->height = h->height;
        s->ncomp = h->ncomp;
        s->progressive = h->progressive;
        s->stream_gray = p->stream_grayscale;
        s->first_sos_offset = h->first_sos_offset;
        s->entropy_start = h->entropy_start;
    }
}

/* Baseline MJPG block decode, including AC-only baseline scans. */
static void js_decode_baseline_block(JsEntropy *e, const JsHeader *h,
                                     int comp_index, int16_t *block,
                                     int *pred)
{
    const JsComponent *comp = &h->comp[comp_index];
    int t = js_huff_decode(e, &h->dc[comp->td]);
    int diff = js_extend(t ? js_get_bits(e, t) : 0, t);
    int k;
    *pred += diff;
    block[0] = (int16_t)*pred;
    k = 1;
    while (k < 64) {
        int rs = js_huff_decode(e, &h->ac[comp->ta]);
        int r = rs >> 4;
        int s = rs & 15;
        if (s == 0) {
            if (r != 15) break;
            k += 16;
            continue;
        }
        k += r;
        if (k > 63) break;
        block[js_zigzag[k]] = (int16_t)js_extend(js_get_bits(e, s), s);
        ++k;
    }
}

static int js_ycbcr_r(int y, int cb, int cr)
{
    (void)cb;
    return y + (int)(((int64_t)91881 * (cr - 128) + 32768) >> 16);
}

static int js_ycbcr_g(int y, int cb, int cr)
{
    int64_t sum = (int64_t)(-22554) * (cb - 128) +
                  (int64_t)(-46802) * (cr - 128) + 32768;
    return y + (int)(sum >> 16);
}

static int js_ycbcr_b(int y, int cb, int cr)
{
    (void)cr;
    return y + (int)(((int64_t)116130 * (cb - 128) + 32768) >> 16);
}

static uint8_t js_clamp_u8(int v)
{
    if (v < 0) return 0u;
    if (v > 255) return 255u;
    return (uint8_t)v;
}

static void js_rgb_to_rgba(const JsHeader *h, int v0, int v1, int v2,
                           uint8_t *dst)
{
    int r, g, b;
    if (h->ncomp == 1) {
        r = g = b = v0;
    } else if (h->rgb_direct) {
        r = v0;
        g = v1;
        b = v2;
    } else {
        r = js_ycbcr_r(v0, v1, v2);
        g = js_ycbcr_g(v0, v1, v2);
        b = js_ycbcr_b(v0, v1, v2);
    }
    dst[0] = js_clamp_u8(r);
    dst[1] = js_clamp_u8(g);
    dst[2] = js_clamp_u8(b);
    dst[3] = 255u;
}

typedef struct JsBandComp {
    uint8_t *plane;
    uint8_t *prev_row;
    uint32_t x0;          /* global component column of plane[0] */
    uint32_t tbw;         /* target block columns */
    uint32_t stride;      /* tbw * 8 */
    uint32_t band_rows;   /* component rows in one decoded band */
    uint32_t band_base;   /* global component row of plane row 0 */
    uint32_t valid_w, valid_h;
    uint32_t full_plane_w;
    int hs, vs;
} JsBandComp;

static uint8_t js_band_sample(const JsBandComp *bc, uint32_t col,
                              uint32_t row)
{
    uint32_t lx;
    if (col < bc->x0) col = bc->x0;
    if (col >= bc->x0 + bc->stride) col = bc->x0 + bc->stride - 1u;
    lx = col - bc->x0;
    if (bc->plane != NULL && row >= bc->band_base &&
        row < bc->band_base + bc->band_rows) {
        return bc->plane[(size_t)(row - bc->band_base) * bc->stride + lx];
    }
    if (bc->prev_row != NULL && row + 1u == bc->band_base)
        return bc->prev_row[lx];
    if (bc->plane != NULL && row < bc->band_base)
        return (row == bc->band_base - 1u && bc->prev_row != NULL)
            ? bc->prev_row[lx]
            : bc->plane[lx];
    if (bc->plane != NULL)
        return bc->plane[(size_t)(bc->band_rows - 1u) * bc->stride + lx];
    return 0u;
}

static int js_band_component_value(const JsBandComp *bc, const JsHeader *h,
                                   int comp_index, uint32_t sx, uint32_t sy)
{
    const JsComponent *comp = &h->comp[comp_index];
    uint32_t syc, sy2;
    int vs = bc->vs;
    int hs = bc->hs;
    syc = sy / (uint32_t)vs;
    if (syc >= bc->valid_h) syc = bc->valid_h - 1u;
    sy2 = syc;
    if (vs == 2) {
        if (sy & 1u) sy2 = syc + 1u;
        else sy2 = syc > 0u ? syc - 1u : 0u;
        if (sy2 >= bc->valid_h) sy2 = bc->valid_h - 1u;
    }
    if (hs == 2) {
        uint32_t w = (h->width + 1u) / 2u;
        uint32_t x = sx / 2u;
        int n, f, pn, pf, nn, nf;
        int cur, prev, next, val;
        if (x >= w) x = w - 1u;
        n = js_band_sample(bc, x, syc);
        f = js_band_sample(bc, x, sy2);
        cur = 3 * n + f;
        if (x == 0u) {
            prev = cur;
        } else {
            pn = js_band_sample(bc, x - 1u, syc);
            pf = js_band_sample(bc, x - 1u, sy2);
            prev = 3 * pn + pf;
        }
        if (x + 1u < w) {
            nn = js_band_sample(bc, x + 1u, syc);
            nf = js_band_sample(bc, x + 1u, sy2);
            next = 3 * nn + nf;
        } else {
            next = cur;
        }
        val = (sx & 1u) ? ((3 * cur + next + 8) >> 4)
                        : ((3 * cur + prev + 8) >> 4);
        return val & 0xff;
    }
    {
        uint32_t col = sx * (uint32_t)comp->h / (uint32_t)h->max_h;
        int n, f;
        if (col >= bc->full_plane_w) col = bc->full_plane_w - 1u;
        n = js_band_sample(bc, col, syc);
        f = js_band_sample(bc, col, sy2);
        if (vs == 2) return (3 * n + f + 2) >> 2;
        return n;
    }
}

static int js_row_needs_band(const JsHeader *h, uint32_t sy, uint32_t band,
                             int gray)
{
    int c;
    (void)band;
    for (c = 0; c < h->ncomp; ++c) {
        const JsComponent *comp = &h->comp[c];
        int vs = h->max_v / comp->v;
        uint32_t ch = comp->ch;
        uint32_t syc = sy / (uint32_t)vs;
        uint32_t sy2;
        uint32_t rows_per_band = gray ? 8u : 8u * (uint32_t)comp->v;
        if (syc >= ch) syc = ch - 1u;
        sy2 = syc;
        if (vs == 2) {
            if (sy & 1u) sy2 = syc + 1u;
            else sy2 = syc > 0u ? syc - 1u : 0u;
            if (sy2 >= ch) sy2 = ch - 1u;
        }
        if (syc / rows_per_band > band || sy2 / rows_per_band > band)
            return 1;
        if (syc + 1u < band * rows_per_band ||
            sy2 + 1u < band * rows_per_band)
            return 1;
    }
    return 0;
}

/* Emits one output row whose required component bands have been decoded. */
static void js_stream_emit_row(const JsHeader *h, const JsRequest *rq,
                               const JsBandComp *bc, uint32_t *x_map,
                               uint32_t *y_map, uint32_t oy, uint8_t *out)
{
    uint8_t *dst = out + (size_t)oy * (size_t)rq->out_w * 4u;
    uint32_t sy = y_map[oy];
    uint32_t ox;
    for (ox = 0u; ox < rq->out_w; ++ox) {
        uint32_t sx = x_map[ox];
        uint8_t *p = dst + (size_t)ox * 4u;
        if (sx == JS_NO_ROW || sy == JS_NO_ROW) {
            p[0] = p[1] = p[2] = p[3] = 0u;
            continue;
        }
        {
            int v0 = js_band_component_value(&bc[0], h, 0, sx, sy);
            int v1 = 0, v2 = 0;
            if (h->ncomp == 3) {
                v1 = js_band_component_value(&bc[1], h, 1, sx, sy);
                v2 = js_band_component_value(&bc[2], h, 2, sx, sy);
            }
            js_rgb_to_rgba(h, v0, v1, v2, p);
        }
    }
}

/* Baseline interleaved MCU-row stream, and baseline grayscale block-row
 * stream.  Only one row's coefficients and the target-x band planes are
 * resident; entropy is decoded in scan order from the nearest session
 * checkpoint (or row 0). */
static QwStatus js_decode_stream_baseline(
    JsIo *io, JsHeader *h, const JsRequest *rq, JsPlan *p,
    uint32_t *x_map, uint32_t *y_map, uint8_t *out,
    QwJpegStreamSession *sess, JsRun *run, JsMem *mem)
{
    int c, i;
    const JsScan *scan = &h->first_scan;
    int gray = p->stream_grayscale;
    uint32_t band, start_band;
    uint32_t units_per_band;
    uint32_t unit_blocks = 0u;
    uint32_t comp_off[4] = { 0u, 0u, 0u, 0u };
    int16_t *row_coeff = NULL;
    uint8_t *band_mem = NULL;
    uint8_t *prev_mem = NULL;
    JsBandComp bc[4];
    JsEntropy e;
    int32_t pred[4] = { 0, 0, 0, 0 };
    const JsCheckpoint *cp = NULL;
    int skip_first_restart = 0;
    uint32_t next_emit = 0u;
    uint32_t last_band = 0u;
    int decoded_any = 0;
    int early_stop = 0;
    QwStatus status = QW_STATUS_OK;
    uint64_t band_mem_bytes = p->band_plane_bytes;
    uint64_t prev_mem_bytes = p->prev_row_bytes;
    uint64_t row_bytes = p->row_coeff_bytes;
    size_t band_off = 0u, prev_off = 0u;
    memset(bc, 0, sizeof(bc));

    if (!gray) {
        for (i = 0; i < scan->ncomp; ++i) {
            const JsComponent *comp = &h->comp[scan->comp_index[i]];
            comp_off[scan->comp_index[i]] = unit_blocks;
            unit_blocks += (uint32_t)comp->h * (uint32_t)comp->v;
        }
        units_per_band = h->mcu_x;
    } else {
        units_per_band = h->comp[0].comp_blocks_x;
    }
    if (row_bytes != 0u) {
        row_coeff = (int16_t *)js_mem_alloc(mem, row_bytes, 1);
        if (row_coeff == NULL) {
            status = (mem->limit != 0u && row_bytes > mem->limit)
                ? QW_STATUS_ERR_RESOURCE_LIMIT : QW_STATUS_ERR_OUT_OF_MEMORY;
            goto cleanup;
        }
    }
    if (band_mem_bytes != 0u) {
        band_mem = (uint8_t *)js_mem_alloc(mem, band_mem_bytes, 1);
        if (band_mem == NULL) {
            status = (mem->limit != 0u) ? QW_STATUS_ERR_RESOURCE_LIMIT
                                       : QW_STATUS_ERR_OUT_OF_MEMORY;
            goto cleanup;
        }
    }
    if (prev_mem_bytes != 0u) {
        prev_mem = (uint8_t *)js_mem_alloc(mem, prev_mem_bytes, 1);
        if (prev_mem == NULL) {
            status = (mem->limit != 0u) ? QW_STATUS_ERR_RESOURCE_LIMIT
                                       : QW_STATUS_ERR_OUT_OF_MEMORY;
            goto cleanup;
        }
    }
    for (c = 0; c < h->ncomp; ++c) {
        const JsComponent *comp = &h->comp[c];
        bc[c].tbw = p->tbw[c];
        bc[c].x0 = p->bx0[c] * 8u;
        bc[c].stride = p->tbw[c] * 8u;
        bc[c].band_rows = p->band_cblocks[c] * 8u;
        bc[c].valid_w = comp->cw;
        bc[c].valid_h = comp->ch;
        bc[c].full_plane_w = comp->blocks_x * 8u;
        bc[c].hs = h->max_h / comp->h;
        bc[c].vs = h->max_v / comp->v;
        if (p->tbw[c] != 0u) {
            size_t plane_len = (size_t)bc[c].stride *
                               (size_t)bc[c].band_rows;
            bc[c].plane = band_mem != NULL ? band_mem + band_off : NULL;
            band_off += plane_len;
            bc[c].prev_row = prev_mem != NULL ? prev_mem + prev_off : NULL;
            prev_off += bc[c].stride;
        }
    }
    if (!rq->has_pixels) {
        memset(out, 0, (size_t)rq->out_bytes);
        return QW_STATUS_OK;
    }
    start_band = rq->min_sy / p->band_src_h;
    if (start_band >= p->bands) start_band = p->bands - 1u;
    /* Vertical 2x sampling at the first target row may read the previous
     * component row, which is the last row of the preceding band.  Resume one
     * band earlier (or row 0) so that row exists in this call. */
    {
        uint32_t want = start_band > 0u ? start_band - 1u : 0u;
        if (sess != NULL) cp = js_checkpoint_find(sess, want);
    }
    if (cp != NULL) {
        band = cp->row;
        run->resumed = 1u;
        run->flags |= QW_JPEG_STREAM_FLAG_CHECKPOINT_RESUMED;
        run->resume_first_row = (uint64_t)band * p->band_src_h;
        if (run->resume_first_row > h->height)
            run->resume_first_row = h->height;
        js_io_seek(io, cp->io_offset);
        pred[0] = cp->pred[0];
        pred[1] = cp->pred[1];
        pred[2] = cp->pred[2];
        pred[3] = cp->pred[3];
        js_entropy_init(&e, io);
        e.bitbuf = cp->bitbuf;
        e.bitcnt = cp->bitcnt;
        skip_first_restart = 1;
    } else {
        band = 0u;
        js_io_seek(io, h->entropy_start);
        js_entropy_init(&e, io);
    }

    while (band < p->bands) {
        uint32_t u;
        if (js_cancelled(io)) {
            status = QW_STATUS_ERR_CANCELLED;
            goto cleanup;
        }
        if (row_coeff != NULL)
            memset(row_coeff, 0, (size_t)row_bytes);
        for (c = 0; c < h->ncomp; ++c) {
            bc[c].band_base = band * bc[c].band_rows;
        }
        for (u = 0u; u < units_per_band; ++u) {
            uint32_t unit_index = band * units_per_band + u;
            int resumed_unit = skip_first_restart && u == 0u;
            if (h->restart_interval != 0 && unit_index != 0u &&
                unit_index % (uint32_t)h->restart_interval == 0u &&
                !resumed_unit) {
                status = js_entropy_restart(&e, (int *)pred);
                if (status != QW_STATUS_OK) goto cleanup;
            }
            if (u == 0u) {
                if (resumed_unit) {
                    skip_first_restart = 0;
                } else if (sess != NULL) {
                    js_checkpoint_put(sess, run, band, &e, pred);
                }
            }
            if (gray) {
                const JsComponent *comp = &h->comp[0];
                int16_t *block = row_coeff + (size_t)u * 64u;
                js_decode_baseline_block(&e, h, 0, block, (int *)&pred[0]);
                if (e.error) {
                    status = e.error_status != QW_STATUS_OK
                        ? e.error_status : QW_STATUS_ERR_FORMAT;
                    goto cleanup;
                }
                run->blocks_decoded++;
                run->mcus_scanned++;
                (void)comp;
            } else {
                uint32_t mcu = u;
                for (i = 0; i < scan->ncomp; ++i) {
                    int ci = scan->comp_index[i];
                    const JsComponent *comp = &h->comp[ci];
                    int v, hx;
                    for (v = 0; v < comp->v; ++v) {
                        for (hx = 0; hx < comp->h; ++hx) {
                            size_t bi = (size_t)(mcu * unit_blocks +
                                                 comp_off[ci] +
                                                 (uint32_t)v *
                                                     (uint32_t)comp->h +
                                                 (uint32_t)hx);
                            int16_t *block = row_coeff + bi * 64u;
                            js_decode_baseline_block(&e, h, ci, block,
                                                     (int *)&pred[i]);
                            if (e.error) {
                                status = e.error_status != QW_STATUS_OK
                                    ? e.error_status : QW_STATUS_ERR_FORMAT;
                                goto cleanup;
                            }
                            run->blocks_decoded++;
                        }
                    }
                }
                run->mcus_scanned++;
            }
            if ((u & 63u) == 0u && js_cancelled(io)) {
                status = QW_STATUS_ERR_CANCELLED;
                goto cleanup;
            }
        }
        /* IDCT only target-x blocks whose block row belongs to this band. */
        for (c = 0; c < h->ncomp; ++c) {
            const JsComponent *comp = &h->comp[c];
            JsBandComp *b = &bc[c];
            uint32_t local_rows = p->band_cblocks[c];
            uint32_t v, bx;
            if (b->tbw == 0u || b->plane == NULL) continue;
            for (v = 0u; v < local_rows; ++v) {
                uint32_t by = band * local_rows + v;
                if (by < p->by0[c] || by > p->by1[c]) continue;
                for (bx = p->bx0[c]; bx <= p->bx1[c]; ++bx) {
                    const int16_t *block;
                    uint8_t *dst;
                    if (gray) {
                        block = row_coeff + (size_t)bx * 64u;
                    } else {
                        uint32_t mcu = bx / (uint32_t)comp->h;
                        uint32_t hx = bx % (uint32_t)comp->h;
                        size_t bi = (size_t)(mcu * unit_blocks +
                                             comp_off[c] +
                                             v * (uint32_t)comp->h + hx);
                        block = row_coeff + bi * 64u;
                    }
                    dst = b->plane +
                          (size_t)v * 8u * (size_t)b->stride +
                          (size_t)(bx - p->bx0[c]) * 8u;
                    js_idct_block(block, h->qt[comp->tq], dst, b->stride);
                }
            }
        }
        decoded_any = 1;
        last_band = band;
        /* Emit all output rows whose mapped source rows are ready. */
        while (next_emit < rq->out_h) {
            uint32_t sy = y_map[next_emit];
            if (sy == JS_NO_ROW) {
                next_emit++;
                continue;
            }
            if (js_row_needs_band(h, sy, band, gray)) break;
            js_stream_emit_row(h, rq, bc, x_map, y_map, next_emit, out);
            next_emit++;
            if ((next_emit & 63u) == 0u && js_cancelled(io)) {
                status = QW_STATUS_ERR_CANCELLED;
                goto cleanup;
            }
        }
        /* Save each component plane's last row for the next band's upper
         * chroma neighbour. */
        for (c = 0; c < h->ncomp; ++c) {
            JsBandComp *b = &bc[c];
            if (b->prev_row != NULL && b->plane != NULL && b->stride != 0u) {
                memcpy(b->prev_row,
                       b->plane + (size_t)(b->band_rows - 1u) * b->stride,
                       b->stride);
            }
        }
        if (next_emit >= rq->out_h) {
            if (band + 1u < p->bands) {
                early_stop = 1;
                run->flags |= QW_JPEG_STREAM_FLAG_EARLY_STOP;
            }
            break;
        }
        ++band;
        if ((band & 31u) == 0u && js_cancelled(io)) {
            status = QW_STATUS_ERR_CANCELLED;
            goto cleanup;
        }
    }
    if (!decoded_any || next_emit < rq->out_h) {
        /* Rows may not have been ready only if the source is shorter than the
         * request (validated earlier) or the scan ended before its declared
         * MCU count; both are format/truncation failures. */
        status = QW_STATUS_ERR_FORMAT;
        goto cleanup;
    }
    if (!early_stop) {
        int marker = 0;
        status = js_entropy_next_marker(&e, &marker);
        if (status != QW_STATUS_OK) goto cleanup;
        if (marker != 0xd9) {
            status = QW_STATUS_ERR_FORMAT;
            goto cleanup;
        }
    }
    if (decoded_any) {
        uint64_t first_row = run->resume_first_row;
        uint64_t last_row = ((uint64_t)last_band + 1u) * p->band_src_h;
        if (last_row > h->height) last_row = h->height;
        if (first_row < last_row)
            run->rows_scanned += last_row - first_row;
        else
            run->rows_scanned += last_row - first_row;
    }
    status = QW_STATUS_OK;

cleanup:
    if (row_coeff != NULL) js_mem_free(mem, row_coeff, row_bytes);
    if (band_mem != NULL) js_mem_free(mem, band_mem, band_mem_bytes);
    if (prev_mem != NULL) js_mem_free(mem, prev_mem, prev_mem_bytes);
    return status;
}

/* Forward declarations for the coefficient/accumulator scan paths, defined
 * below with the progressive scan decoder. */
static QwStatus js_decode_coeff_all(
    JsIo *io, JsHeader *h, const JsRequest *rq, JsPlan *p,
    uint32_t *x_map, uint32_t *y_map, uint8_t *out,
    QwJpegStreamSession *sess, JsRun *run, JsMem *mem);
static QwStatus js_decode_accum_all(
    JsIo *io, JsHeader *h, const JsRequest *rq, JsPlan *p,
    uint32_t *x_map, uint32_t *y_map, uint8_t *out,
    QwJpegStreamSession *sess, JsRun *run, JsMem *mem);

static void js_stats_basic(QwJpegStreamStats *st, const JsHeader *h,
                           const JsRequest *rq, const JsPlan *p,
                           const QwJpegStreamOptions *opt)
{
    if (st == NULL) return;
    memset(st, 0, sizeof(*st));
    st->struct_size = sizeof(*st);
    st->sampling = rq->sampling;
    st->source_width = h->width;
    st->source_height = h->height;
    st->out_width = rq->out_w;
    st->out_height = rq->out_h;
    st->baseline = h->baseline ? 1u : 0u;
    st->progressive = h->progressive ? 1u : 0u;
    st->components = (uint32_t)h->ncomp;
    st->color = (uint32_t)h->color;
    st->restart_interval = (uint32_t)h->restart_interval;
    st->fallback = h->fallback;
    st->path = p != NULL ? p->path : QW_JPEG_STREAM_PATH_NONE;
    st->index_limit_bytes = qwjpeg_stream_index_limit_bytes();
    st->session_fixed_bytes = qwjpeg_stream_session_fixed_bytes();
    if (rq->sampling == 2u) st->flags |= QW_JPEG_STREAM_FLAG_SCALED;
    if (opt != NULL) (void)opt;
}

static void js_stats_finish(QwJpegStreamStats *st, const JsHeader *h,
                            const JsRequest *rq, const JsPlan *p,
                            const JsRun *run, const JsIo *io,
                            const QwJpegStreamSession *sess, uint64_t work_peak)
{
    if (st == NULL) return;
    st->flags |= run->flags;
    st->bytes_requested = io->bytes_requested;
    st->bytes_read = io->bytes_read;
    st->source_rows_scanned = run->rows_scanned;
    st->source_pixels_scanned = run->rows_scanned * (uint64_t)h->width;
    st->source_mcus_scanned = run->mcus_scanned;
    st->source_blocks_decoded = run->blocks_decoded;
    st->output_pixels = (uint64_t)rq->out_w * (uint64_t)rq->out_h;
    st->output_bytes = rq->out_bytes;
    st->working_bytes = work_peak;
    st->peak_work_bytes = work_peak;
    st->resumed = run->resumed;
    st->resume_first_row = run->resume_first_row;
    st->checkpoints = sess != NULL ? sess->checkpoint_count : 0u;
    st->index_bytes = sess != NULL ? sess->index_bytes : 0u;
    st->path = p->path;
    st->fallback = h->fallback;
}

static QwStatus js_decode_region_impl(QwJpegStreamSession *sess, JsIo *io,
                                      const QwJpegStreamOptions *options,
                                      uint8_t *out_rgba, size_t out_size,
                                      QwJpegStreamStats *out_stats)
{
    JsHeader h;
    JsRequest rq;
    JsPlan plan;
    JsRun run;
    JsMem mem;
    uint32_t *x_map = NULL, *y_map = NULL;
    uint64_t xmap_bytes = 0u, ymap_bytes = 0u;
    QwStatus status;
    uint64_t required = 0u;
    int maps_built = 0;

    if (out_stats != NULL) {
        memset(out_stats, 0, sizeof(*out_stats));
        out_stats->struct_size = sizeof(*out_stats);
    }
    if (options == NULL || out_rgba == NULL) {
        return QW_STATUS_ERR_INVALID_ARGUMENT;
    }
    memset(&rq, 0, sizeof(rq));
    memset(&plan, 0, sizeof(plan));
    memset(&run, 0, sizeof(run));
    memset(&mem, 0, sizeof(mem));
    mem.limit = options->max_working_bytes;
    status = js_parse_header(io, &h);
    if (status != QW_STATUS_OK) return status;
    status = js_validate_request(options, &h, &rq);
    if (status != QW_STATUS_OK) return status;
    js_stats_basic(out_stats, &h, &rq, &plan, options);
    if (out_size != (size_t)rq.out_bytes) {
        return QW_STATUS_ERR_INVALID_ARGUMENT;
    }
    if (options->max_output_bytes != 0u &&
        rq.out_bytes > options->max_output_bytes)
        return QW_STATUS_ERR_RESOURCE_LIMIT;
    if (!h.supported) return QW_STATUS_ERR_UNSUPPORTED;
    status = js_plan_geometry(&h, &rq, &plan);
    if (status != QW_STATUS_OK) return status;
    {
        QwJpegStreamOptions budget_opts = *options;
        status = js_plan_budget(&h, &budget_opts, &plan, &required);
    }
    if (status != QW_STATUS_OK) {
        if (out_stats != NULL) {
            out_stats->path = plan.path;
            out_stats->working_bytes = plan.work_bytes;
            out_stats->peak_work_bytes = plan.work_bytes;
            out_stats->flags |= rq.sampling == 2u
                ? QW_JPEG_STREAM_FLAG_SCALED : 0u;
        }
        return status;
    }
    xmap_bytes = (uint64_t)rq.out_w * 4u;
    ymap_bytes = (uint64_t)rq.out_h * 4u;
    if (xmap_bytes + ymap_bytes > (uint64_t)SIZE_MAX)
        return QW_STATUS_ERR_RESOURCE_LIMIT;
    x_map = (uint32_t *)js_mem_alloc(&mem, xmap_bytes, 0);
    y_map = (uint32_t *)js_mem_alloc(&mem, ymap_bytes, 0);
    if (x_map == NULL || y_map == NULL) {
        status = (options->max_working_bytes != 0u)
            ? QW_STATUS_ERR_RESOURCE_LIMIT : QW_STATUS_ERR_OUT_OF_MEMORY;
        goto cleanup;
    }
    status = js_build_maps(&h, &rq, x_map, y_map);
    if (status != QW_STATUS_OK) goto cleanup;
    maps_built = 1;
    memset(out_rgba, 0, (size_t)rq.out_bytes);
    if (!rq.has_pixels) {
        if (out_stats != NULL) {
            js_stats_finish(out_stats, &h, &rq, &plan, &run, io, sess,
                            mem.peak);
            out_stats->flags |= rq.sampling == 2u
                ? QW_JPEG_STREAM_FLAG_SCALED : 0u;
            out_stats->working_bytes = mem.peak;
            out_stats->peak_work_bytes = mem.peak;
        }
        status = QW_STATUS_OK;
        goto cleanup;
    }
    if (sess != NULL)
        js_session_refresh_signature(sess, &h, &plan);
    if (sess != NULL) sess->header = h;
    if (plan.mode == JS_MODE_STREAM) {
        status = js_decode_stream_baseline(io, &h, &rq, &plan, x_map, y_map,
                                           out_rgba, sess, &run, &mem);
    } else if (plan.mode == JS_MODE_COEFF) {
        status = js_decode_coeff_all(io, &h, &rq, &plan, x_map, y_map,
                                     out_rgba, sess, &run, &mem);
    } else {
        status = js_decode_accum_all(io, &h, &rq, &plan, x_map, y_map,
                                     out_rgba, sess, &run, &mem);
    }
    if (out_stats != NULL) {
        js_stats_finish(out_stats, &h, &rq, &plan, &run, io, sess, mem.peak);
        if (status == QW_STATUS_OK && plan.mode == JS_MODE_STREAM)
            out_stats->flags |= QW_JPEG_STREAM_FLAG_SEQUENTIAL_SCAN;
        if (rq.sampling == 2u) out_stats->flags |= QW_JPEG_STREAM_FLAG_SCALED;
        if (status == QW_STATUS_OK) {
            out_stats->working_bytes = mem.peak;
            out_stats->peak_work_bytes = mem.peak;
        }
    }

cleanup:
    if (x_map != NULL) js_mem_free(&mem, x_map, xmap_bytes);
    if (y_map != NULL) js_mem_free(&mem, y_map, ymap_bytes);
    (void)maps_built;
    (void)required;
    return status;
}

/* ------------------------------------------------------------------ */
/* Public probe / helpers / session API                                */
/* ------------------------------------------------------------------ */

uint64_t qwjpeg_stream_session_fixed_bytes(void)
{
    return QW_JPEG_STREAM_SESSION_FIXED_BYTES;
}

uint64_t qwjpeg_stream_index_limit_bytes(void)
{
    return QW_JPEG_STREAM_INDEX_LIMIT_BYTES;
}

uint64_t qwjpeg_stream_working_bytes(uint32_t width, uint32_t height,
                                     uint32_t out_width, uint32_t out_height)
{
    uint64_t bx, by, blocks, masks, accum, maps, work;
    if (width == 0u || height == 0u || out_width == 0u || out_height == 0u)
        return 0u;
    bx = ((uint64_t)width + 7u) / 8u;
    by = ((uint64_t)height + 7u) / 8u;
    /* Conservative: assume three 4:4:4 components for the all-block
     * progressive masks, and the larger of output accumulation or an 8 MiB
     * retained-coefficient target set. */
    blocks = js_mul_sat(bx, by);
    blocks = js_mul_sat(blocks, 3u);
    masks = js_mul_sat(blocks, 16u);
    accum = js_mul_sat(
        js_mul_sat((uint64_t)out_width, (uint64_t)out_height), 12u);
    maps = js_mul_sat(((uint64_t)out_width + out_height), 4u);
    work = js_add_sat(masks, js_add_sat(maps, UINT64_C(65536)));
    {
        uint64_t coeff = js_add_sat(UINT64_C(8) * 1024u * 1024u,
                                    js_add_sat(masks, maps));
        uint64_t acc = js_add_sat(masks, accum);
        if (coeff > acc) acc = coeff;
        work = js_add_sat(work, acc);
    }
    return work;
}

QwStatus qwjpeg_stream_probe(const QwJpegStreamOptions *options,
                             QwJpegStreamProbe *out_probe)
{
    JsIo io;
    JsHeader h;
    JsRequest rq;
    JsPlan plan;
    QwStatus status;
    uint64_t required = 0u;
    if (out_probe != NULL) {
        memset(out_probe, 0, sizeof(*out_probe));
        out_probe->struct_size = sizeof(*out_probe);
    }
    if (options == NULL || out_probe == NULL ||
        options->struct_size != sizeof(*options) || options->read_at == NULL ||
        options->flags != 0u || options->reserved != 0u ||
        options->total_size == 0u)
        return QW_STATUS_ERR_INVALID_ARGUMENT;
    js_io_init(&io, options);
    status = js_parse_header(&io, &h);
    if (status != QW_STATUS_OK) return status;
    status = js_validate_request(options, &h, &rq);
    if (status != QW_STATUS_OK) return status;
    out_probe->width = h.width;
    out_probe->height = h.height;
    out_probe->components = (uint32_t)h.ncomp;
    out_probe->color = (uint32_t)h.color;
    out_probe->progressive = h.progressive ? 1u : 0u;
    out_probe->restart_interval = (uint32_t)h.restart_interval;
    out_probe->max_h_samp = (uint32_t)h.max_h;
    out_probe->max_v_samp = (uint32_t)h.max_v;
    out_probe->supported = (uint32_t)h.supported;
    out_probe->fallback = h.fallback;
    out_probe->sampling = rq.sampling;
    out_probe->out_width = rq.out_w;
    out_probe->out_height = rq.out_h;
    out_probe->output_bytes = rq.out_bytes;
    out_probe->rows_scanned_estimate = rq.sampling == 2u
        ? (rq.has_pixels ? (uint64_t)h.height : 0u)
        : (uint64_t)options->y + options->height;
    out_probe->session_fixed_bytes = qwjpeg_stream_session_fixed_bytes();
    out_probe->index_limit_bytes = qwjpeg_stream_index_limit_bytes();
    if (!h.supported) {
        out_probe->path = QW_JPEG_STREAM_PATH_NONE;
        out_probe->working_bytes = js_add_sat(
            js_add_sat((uint64_t)rq.out_w * 4u, (uint64_t)rq.out_h * 4u),
            UINT64_C(65536));
        out_probe->mcus_scanned_estimate = 0u;
        return QW_STATUS_OK;
    }
    memset(&plan, 0, sizeof(plan));
    status = js_plan_geometry(&h, &rq, &plan);
    if (status != QW_STATUS_OK) return status;
    {
        QwJpegStreamOptions budget_opts = *options;
        status = js_plan_budget(&h, &budget_opts, &plan, &required);
        /* Probe is informational: report the required working set even when
         * the caller's current cap is too small; decode performs refusal. */
        if (status != QW_STATUS_OK && status != QW_STATUS_ERR_RESOURCE_LIMIT)
            return status;
    }
    out_probe->path = plan.path;
    out_probe->working_bytes = plan.work_bytes;
    if (plan.mode == JS_MODE_STREAM) {
        uint64_t bottom = rq.sampling == 2u ? h.height
                                            : (uint64_t)options->y + options->height;
        uint64_t mcu_rows = (bottom + 8u * (uint64_t)h.max_v - 1u) /
                            (8u * (uint64_t)h.max_v);
        if (plan.stream_grayscale)
            out_probe->mcus_scanned_estimate =
                (bottom + 7u) / 8u * (uint64_t)h.comp[0].comp_blocks_x;
        else
            out_probe->mcus_scanned_estimate =
                mcu_rows * (uint64_t)h.mcu_x;
    } else {
        uint64_t units = 0u;
        if (h.first_scan.ncomp == 1)
            units = (uint64_t)h.comp[h.first_scan.comp_index[0]].comp_blocks_x *
                    (uint64_t)h.comp[h.first_scan.comp_index[0]].comp_blocks_y;
        else
            units = (uint64_t)h.mcu_x * (uint64_t)h.mcu_y;
        out_probe->mcus_scanned_estimate = units;
    }
    (void)required;
    return QW_STATUS_OK;
}

QwStatus qwjpeg_decode_region_stream(const QwJpegStreamOptions *options,
                                     uint8_t *out_rgba, size_t out_size,
                                     QwJpegStreamStats *out_stats)
{
    JsIo io;
    if (out_stats != NULL) {
        memset(out_stats, 0, sizeof(*out_stats));
        out_stats->struct_size = sizeof(*out_stats);
    }
    if (options == NULL || out_rgba == NULL ||
        options->struct_size != sizeof(*options) || options->read_at == NULL ||
        options->flags != 0u || options->reserved != 0u ||
        options->total_size == 0u)
        return QW_STATUS_ERR_INVALID_ARGUMENT;
    js_io_init(&io, options);
    return js_decode_region_impl(NULL, &io, options, out_rgba, out_size,
                                 out_stats);
}

QwStatus qwjpeg_stream_session_create(const QwJpegStreamOptions *options,
                                      QwJpegStreamSession **out_session)
{
    JsIo io;
    JsHeader h;
    QwJpegStreamSession *s = NULL;
    QwStatus status;
    uint32_t cap;
    uint64_t index_bytes;
    if (out_session != NULL) *out_session = NULL;
    if (options == NULL || out_session == NULL ||
        options->struct_size != sizeof(*options) || options->read_at == NULL ||
        options->flags != 0u || options->reserved != 0u ||
        options->total_size == 0u)
        return QW_STATUS_ERR_INVALID_ARGUMENT;
    js_io_init(&io, options);
    status = js_parse_header(&io, &h);
    if (status != QW_STATUS_OK) return status;
    if (!h.supported) return QW_STATUS_ERR_UNSUPPORTED;
    s = (QwJpegStreamSession *)calloc(1u, sizeof(*s));
    if (s == NULL) return QW_STATUS_ERR_OUT_OF_MEMORY;
    cap = JS_CHECKPOINT_CAP;
    index_bytes = (uint64_t)cap * sizeof(JsCheckpoint);
    if (index_bytes > QW_JPEG_STREAM_INDEX_LIMIT_BYTES) {
        cap = (uint32_t)(QW_JPEG_STREAM_INDEX_LIMIT_BYTES /
                         sizeof(JsCheckpoint));
        index_bytes = (uint64_t)cap * sizeof(JsCheckpoint);
    }
    s->checkpoints = (JsCheckpoint *)calloc((size_t)cap,
                                            sizeof(JsCheckpoint));
    if (s->checkpoints == NULL) {
        free(s);
        return QW_STATUS_ERR_OUT_OF_MEMORY;
    }
    s->checkpoint_cap = cap;
    s->checkpoint_count = 0u;
    s->index_bytes = index_bytes;
    s->read_at = options->read_at;
    s->user = options->user;
    s->total_size = options->total_size;
    s->width = h.width;
    s->height = h.height;
    s->ncomp = h.ncomp;
    s->progressive = h.progressive;
    s->stream_gray = (!h.progressive && h.ncomp == 1 &&
                      h.first_scan.ncomp == 1) ? 1 : 0;
    s->first_sos_offset = h.first_sos_offset;
    s->entropy_start = h.entropy_start;
    s->header = h;
    *out_session = s;
    return QW_STATUS_OK;
}

void qwjpeg_stream_session_close(QwJpegStreamSession *session)
{
    if (session == NULL) return;
    free(session->checkpoints);
    session->checkpoints = NULL;
    free(session);
}

QwStatus qwjpeg_stream_session_decode(QwJpegStreamSession *session,
                                      const QwJpegStreamOptions *options,
                                      uint8_t *out_rgba, size_t out_size,
                                      QwJpegStreamStats *out_stats)
{
    if (out_stats != NULL) {
        memset(out_stats, 0, sizeof(*out_stats));
        out_stats->struct_size = sizeof(*out_stats);
    }
    if (session == NULL || options == NULL || out_rgba == NULL ||
        options->struct_size != sizeof(*options) ||
        options->read_at != session->read_at ||
        options->user != session->user ||
        options->total_size != session->total_size ||
        options->flags != 0u || options->reserved != 0u)
        return QW_STATUS_ERR_INVALID_ARGUMENT;
    js_io_init(&session->io, options);
    return js_decode_region_impl(session, &session->io, options, out_rgba,
                                 out_size, out_stats);
}

uint64_t qwjpeg_stream_session_index_bytes(const QwJpegStreamSession *session)
{
    return session != NULL ? session->index_bytes : 0u;
}

QwStatus qwjpeg_stream_session_plan(const QwJpegStreamSession *session,
                                    const QwJpegStreamOptions *options,
                                    QwJpegStreamProbe *out_probe)
{
    JsHeader h;
    JsRequest rq;
    JsPlan plan;
    QwStatus status;
    uint64_t required = 0u;
    if (out_probe != NULL) {
        memset(out_probe, 0, sizeof(*out_probe));
        out_probe->struct_size = sizeof(*out_probe);
    }
    if (session == NULL || options == NULL || out_probe == NULL ||
        options->struct_size != sizeof(*options) ||
        options->flags != 0u || options->reserved != 0u)
        return QW_STATUS_ERR_INVALID_ARGUMENT;
    h = session->header;
    status = js_validate_request(options, &h, &rq);
    if (status != QW_STATUS_OK) return status;
    out_probe->width = h.width;
    out_probe->height = h.height;
    out_probe->components = (uint32_t)h.ncomp;
    out_probe->color = (uint32_t)h.color;
    out_probe->progressive = h.progressive ? 1u : 0u;
    out_probe->restart_interval = (uint32_t)h.restart_interval;
    out_probe->max_h_samp = (uint32_t)h.max_h;
    out_probe->max_v_samp = (uint32_t)h.max_v;
    out_probe->supported = (uint32_t)h.supported;
    out_probe->fallback = h.fallback;
    out_probe->sampling = rq.sampling;
    out_probe->out_width = rq.out_w;
    out_probe->out_height = rq.out_h;
    out_probe->output_bytes = rq.out_bytes;
    out_probe->rows_scanned_estimate = rq.sampling == 2u
        ? (rq.has_pixels ? (uint64_t)h.height : 0u)
        : (uint64_t)options->y + options->height;
    out_probe->session_fixed_bytes = qwjpeg_stream_session_fixed_bytes();
    out_probe->index_limit_bytes = qwjpeg_stream_index_limit_bytes();
    if (!h.supported) {
        out_probe->path = QW_JPEG_STREAM_PATH_NONE;
        out_probe->working_bytes = js_add_sat(
            js_add_sat((uint64_t)rq.out_w * 4u, (uint64_t)rq.out_h * 4u),
            UINT64_C(65536));
        return QW_STATUS_OK;
    }
    memset(&plan, 0, sizeof(plan));
    status = js_plan_geometry(&h, &rq, &plan);
    if (status != QW_STATUS_OK) return status;
    {
        QwJpegStreamOptions budget_opts = *options;
        status = js_plan_budget(&h, &budget_opts, &plan, &required);
        if (status != QW_STATUS_OK && status != QW_STATUS_ERR_RESOURCE_LIMIT)
            return status;
    }
    out_probe->path = plan.path;
    out_probe->working_bytes = plan.work_bytes;
    if (plan.mode == JS_MODE_STREAM) {
        uint64_t bottom = rq.sampling == 2u ? h.height
                                            : (uint64_t)options->y + options->height;
        uint64_t mcu_rows = (bottom + 8u * (uint64_t)h.max_v - 1u) /
                            (8u * (uint64_t)h.max_v);
        if (plan.stream_grayscale)
            out_probe->mcus_scanned_estimate =
                (bottom + 7u) / 8u * (uint64_t)h.comp[0].comp_blocks_x;
        else
            out_probe->mcus_scanned_estimate =
                mcu_rows * (uint64_t)h.mcu_x;
    } else {
        uint64_t units;
        if (h.first_scan.ncomp == 1)
            units = (uint64_t)h.comp[h.first_scan.comp_index[0]].comp_blocks_x *
                    (uint64_t)h.comp[h.first_scan.comp_index[0]].comp_blocks_y;
        else
            units = (uint64_t)h.mcu_x * (uint64_t)h.mcu_y;
        out_probe->mcus_scanned_estimate = units;
    }
    (void)required;
    return QW_STATUS_OK;
}

/* ------------------------------------------------------------------ */
/* Progressive / multi-scan support                                    */
/* ------------------------------------------------------------------ */

static QwStatus js_parse_dqt_mem(const uint8_t *seg, size_t len, JsHeader *h)
{
    size_t pos = 0u;
    while (pos < len) {
        uint8_t spec;
        unsigned precision, table, i;
        size_t vbytes;
        if (len - pos < 1u) return QW_STATUS_ERR_FORMAT;
        spec = seg[pos++];
        precision = (unsigned)(spec >> 4);
        table = (unsigned)(spec & 15u);
        if (precision > 1u || table > 3u) return QW_STATUS_ERR_UNSUPPORTED;
        vbytes = precision ? 128u : 64u;
        if (vbytes > len - pos) return QW_STATUS_ERR_FORMAT;
        for (i = 0u; i < 64u; ++i) {
            unsigned value = precision
                ? (((unsigned)seg[pos + i * 2u] << 8) | seg[pos + i * 2u + 1u])
                : (unsigned)seg[pos + i];
            h->qt[table][js_zigzag[i]] = (uint16_t)value;
        }
        h->qt_valid[table] = 1;
        pos += vbytes;
    }
    return QW_STATUS_OK;
}

static QwStatus js_parse_dht_mem(const uint8_t *seg, size_t len, JsHeader *h)
{
    size_t pos = 0u;
    while (pos < len) {
        uint8_t spec;
        uint8_t counts[17];
        unsigned table_class, table, i, total = 0u;
        int code_space = 1;
        if (len - pos < 17u) return QW_STATUS_ERR_FORMAT;
        spec = seg[pos++];
        table_class = (unsigned)(spec >> 4);
        table = (unsigned)(spec & 15u);
        if (table_class > 1u || table > 3u) return QW_STATUS_ERR_UNSUPPORTED;
        counts[0] = 0u;
        for (i = 1u; i <= 16u; ++i) {
            counts[i] = seg[pos++];
            code_space = code_space * 2 - (int)counts[i];
            if (code_space < 0) return QW_STATUS_ERR_FORMAT;
            total += counts[i];
        }
        if (total == 0u || total > 256u || (size_t)total > len - pos)
            return QW_STATUS_ERR_FORMAT;
        if (table_class == 0u)
            js_huffman_build(&h->dc[table], counts, seg + pos, (int)total);
        else
            js_huffman_build(&h->ac[table], counts, seg + pos, (int)total);
        pos += total;
    }
    return QW_STATUS_OK;
}

static QwStatus js_io_next_marker(JsIo *io, int *out_marker)
{
    int b;
    for (;;) {
        int r = js_io_byte(io, &b);
        if (r < 0) return (QwStatus)(-r);
        if (r == 0) return QW_STATUS_ERR_FORMAT;
        if (b != 0xff) continue;
        do {
            r = js_io_byte(io, &b);
            if (r < 0) return (QwStatus)(-r);
            if (r == 0) return QW_STATUS_ERR_FORMAT;
        } while (b == 0xff);
        if (b == 0x00) continue;
        *out_marker = b;
        return QW_STATUS_OK;
    }
}

static QwStatus js_read_sos_header(JsIo *io, JsHeader *h, JsScan *scan)
{
    uint8_t lb[2];
    uint8_t seg[32];
    unsigned len;
    size_t plen;
    QwStatus st;
    st = js_io_read_exact(io, lb, 2u);
    if (st != QW_STATUS_OK) return st;
    len = ((unsigned)lb[0] << 8) | lb[1];
    if (len < 6u) return QW_STATUS_ERR_FORMAT;
    plen = (size_t)len - 2u;
    if (plen > sizeof(seg)) return QW_STATUS_ERR_FORMAT;
    st = js_io_read_exact(io, seg, plen);
    if (st != QW_STATUS_OK) return st;
    return js_parse_scan_payload(h, seg, plen, scan);
}

static QwStatus js_process_marker_segment(JsIo *io, int marker, JsHeader *h)
{
    uint8_t lb[2];
    unsigned len;
    size_t plen;
    QwStatus st;
    if (marker == 0xd8 || marker == 0x01) return QW_STATUS_OK;
    st = js_io_read_exact(io, lb, 2u);
    if (st != QW_STATUS_OK) return st;
    len = ((unsigned)lb[0] << 8) | lb[1];
    if (len < 2u) return QW_STATUS_ERR_FORMAT;
    plen = (size_t)len - 2u;
    if (marker == 0xdb || marker == 0xc4) {
        uint8_t seg[JS_SEG_STACK];
        if (plen > sizeof(seg)) return QW_STATUS_ERR_UNSUPPORTED;
        st = js_io_read_exact(io, seg, plen);
        if (st != QW_STATUS_OK) return st;
        return marker == 0xdb ? js_parse_dqt_mem(seg, plen, h)
                              : js_parse_dht_mem(seg, plen, h);
    }
    if (marker == 0xdd) {
        uint8_t d[2];
        if (plen != 2u) return QW_STATUS_ERR_FORMAT;
        st = js_io_read_exact(io, d, 2u);
        if (st != QW_STATUS_OK) return st;
        h->restart_interval = (d[0] << 8) | d[1];
        return QW_STATUS_OK;
    }
    /* APPn, COM and unknown segments are opaque; skip without reading their
     * payload (the read cursor still advances across them). */
    return js_io_skip(io, plen);
}

/* Progressive coefficient decode for the retained-target path.  `coeff` is
 * NULL for blocks outside the target; `nz` is always present and tracks
 * non-zero AC coefficients for every frame block, as refinement scans consume
 * bits for every non-zero coefficient regardless of target membership. */
static int js_prog_block_coeff(JsEntropy *e, const JsHeader *h, int ci,
                               int16_t *coeff, uint64_t *nz, int *pred,
                               int ss, int se, int ah, int al)
{
    const JsComponent *comp = &h->comp[ci];
    if (ss == 0) {
        if (ah == 0) {
            int t, diff;
            if (!h->dc[comp->td].valid) return -1;
            t = js_huff_decode(e, &h->dc[comp->td]);
            diff = js_extend(t ? js_get_bits(e, t) : 0, t);
            *pred += diff;
            if (coeff != NULL)
                coeff[0] = (int16_t)((uint32_t)*pred << al);
        } else {
            if (js_get_bit(e) && coeff != NULL)
                coeff[0] |= (int16_t)(1 << al);
        }
        return e->error ? -1 : 0;
    }
    if (!h->ac[comp->ta].valid) return -1;
    if (ah == 0) {
        int k = ss;
        if (k == 0) k = 1;
        if (e->eobrun > 0) {
            --e->eobrun;
            return e->error ? -1 : 0;
        }
        while (k <= se) {
            int rs = js_huff_decode(e, &h->ac[comp->ta]);
            int r = rs >> 4;
            int s = rs & 15;
            if (s == 0) {
                if (r != 15) {
                    e->eobrun = 1 << r;
                    if (r) e->eobrun += js_get_bits(e, r);
                    --e->eobrun;
                    break;
                }
                k += 16;
                continue;
            }
            k += r;
            if (k > se) break;
            {
                int idx = js_zigzag[k];
                int16_t val = (int16_t)((uint32_t)js_extend(js_get_bits(e, s), s) << al);
                if (coeff != NULL) coeff[idx] = val;
                if (val != 0) *nz |= (UINT64_C(1) << idx);
                else *nz &= ~(UINT64_C(1) << idx);
            }
            ++k;
        }
        return e->error ? -1 : 0;
    }
    {
        int k = ss;
        int p1 = 1 << al;
        int m1 = -p1;
        if (k == 0) k = 1;
        while (k <= se && e->eobrun == 0) {
            int rs = js_huff_decode(e, &h->ac[comp->ta]);
            int r = rs >> 4;
            int s = rs & 15;
            int newval = 0;
            if (s != 0) {
                if (s != 1) return -1;
                newval = js_get_bit(e) ? p1 : m1;
            } else if (r != 15) {
                e->eobrun = 1 << r;
                if (r) e->eobrun += js_get_bits(e, r);
                break;
            }
            while (k <= se) {
                int idx = js_zigzag[k];
                if ((*nz & (UINT64_C(1) << idx)) != 0u) {
                    int bit = js_get_bit(e);
                    if (coeff != NULL && bit != 0) {
                        int16_t *c = &coeff[idx];
                        if ((*c & p1) == 0)
                            *c = (int16_t)(*c + (*c > 0 ? p1 : m1));
                    }
                } else {
                    if (r == 0) break;
                    --r;
                }
                ++k;
            }
            if (s != 0) {
                int idx;
                if (k > se) return -1;
                idx = js_zigzag[k];
                if (coeff != NULL) coeff[idx] = (int16_t)newval;
                *nz |= (UINT64_C(1) << idx);
            }
            ++k;
        }
        if (e->eobrun > 0) {
            for (; k <= se; ++k) {
                int idx = js_zigzag[k];
                if ((*nz & (UINT64_C(1) << idx)) != 0u) {
                    int bit = js_get_bit(e);
                    if (coeff != NULL && bit != 0) {
                        int16_t *c = &coeff[idx];
                        if ((*c & p1) == 0)
                            *c = (int16_t)(*c + (*c > 0 ? p1 : m1));
                    }
                }
            }
            --e->eobrun;
        }
        return e->error ? -1 : 0;
    }
}

/* Progressive coefficient decode for the output-accumulation path.  Instead
 * of retaining coefficients, each block's changes for this scan are collected
 * in `delta[64]` (natural IDCT order) and then folded into the output-sized
 * float accumulators.  Non-zero and sign masks are the only per-frame state. */
static int js_prog_block_accum(JsEntropy *e, const JsHeader *h, int ci,
                               uint64_t *nz, uint64_t *neg, int *pred,
                               int ss, int se, int ah, int al,
                               int32_t delta[64])
{
    const JsComponent *comp = &h->comp[ci];
    if (ss == 0) {
        if (ah == 0) {
            int t, diff;
            int32_t val;
            if (!h->dc[comp->td].valid) return -1;
            t = js_huff_decode(e, &h->dc[comp->td]);
            diff = js_extend(t ? js_get_bits(e, t) : 0, t);
            *pred += diff;
            val = (int32_t)((uint32_t)*pred << al);
            /* Sign-extend the 16-bit coefficient storage semantics. */
            delta[0] += (int32_t)(int16_t)val;
        } else {
            if (js_get_bit(e)) delta[0] += 1 << al;
        }
        return e->error ? -1 : 0;
    }
    if (!h->ac[comp->ta].valid) return -1;
    if (ah == 0) {
        int k = ss;
        if (k == 0) k = 1;
        if (e->eobrun > 0) {
            --e->eobrun;
            return e->error ? -1 : 0;
        }
        while (k <= se) {
            int rs = js_huff_decode(e, &h->ac[comp->ta]);
            int r = rs >> 4;
            int s = rs & 15;
            if (s == 0) {
                if (r != 15) {
                    e->eobrun = 1 << r;
                    if (r) e->eobrun += js_get_bits(e, r);
                    --e->eobrun;
                    break;
                }
                k += 16;
                continue;
            }
            k += r;
            if (k > se) break;
            {
                int idx = js_zigzag[k];
                int16_t val = (int16_t)((uint32_t)js_extend(js_get_bits(e, s), s) << al);
                uint64_t bit = UINT64_C(1) << idx;
                delta[idx] += (int32_t)val;
                if (val != 0) {
                    *nz |= bit;
                    if (val < 0) *neg |= bit;
                    else *neg &= ~bit;
                } else {
                    *nz &= ~bit;
                }
            }
            ++k;
        }
        return e->error ? -1 : 0;
    }
    {
        int k = ss;
        int p1 = 1 << al;
        int m1 = -p1;
        if (k == 0) k = 1;
        while (k <= se && e->eobrun == 0) {
            int rs = js_huff_decode(e, &h->ac[comp->ta]);
            int r = rs >> 4;
            int s = rs & 15;
            int newval = 0;
            if (s != 0) {
                if (s != 1) return -1;
                newval = js_get_bit(e) ? p1 : m1;
            } else if (r != 15) {
                e->eobrun = 1 << r;
                if (r) e->eobrun += js_get_bits(e, r);
                break;
            }
            while (k <= se) {
                int idx = js_zigzag[k];
                uint64_t bit = UINT64_C(1) << idx;
                if ((*nz & bit) != 0u) {
                    if (js_get_bit(e) != 0)
                        delta[idx] += ((*neg & bit) != 0u) ? -p1 : p1;
                } else {
                    if (r == 0) break;
                    --r;
                }
                ++k;
            }
            if (s != 0) {
                int idx;
                uint64_t bit;
                if (k > se) return -1;
                idx = js_zigzag[k];
                bit = UINT64_C(1) << idx;
                *nz |= bit;
                if (newval < 0) *neg |= bit;
                else *neg &= ~bit;
                delta[idx] += newval;
            }
            ++k;
        }
        if (e->eobrun > 0) {
            for (; k <= se; ++k) {
                int idx = js_zigzag[k];
                uint64_t bit = UINT64_C(1) << idx;
                if ((*nz & bit) != 0u && js_get_bit(e) != 0)
                    delta[idx] += ((*neg & bit) != 0u) ? -p1 : p1;
            }
            --e->eobrun;
        }
        return e->error ? -1 : 0;
    }
}

/* ------------------------------------------------------------------ */
/* Accumulator path helpers                                            */
/* ------------------------------------------------------------------ */

typedef struct JsAccumState {
    const JsHeader *h;
    const JsRequest *rq;
    float *accum;
    uint32_t *x_map;
    uint32_t *y_map;
    uint32_t x_lo, x_hi; /* valid output interval [lo, hi) */
    uint32_t y_lo, y_hi;
    int out_comps;
    uint32_t slot_off[4];
    uint32_t slot_total;
} JsAccumState;

typedef struct JsAccSample {
    uint32_t cx, cy;
    int weight;
    uint32_t slot;
} JsAccSample;

static uint32_t js_map_lower(const uint32_t *map, uint32_t lo, uint32_t hi,
                             uint32_t value)
{
    while (lo < hi) {
        uint32_t mid = lo + (hi - lo) / 2u;
        if (map[mid] < value) lo = mid + 1u;
        else hi = mid;
    }
    return lo;
}

static void js_valid_output_interval(const uint32_t *map, uint32_t n,
                                     uint32_t *lo, uint32_t *hi)
{
    uint32_t i = 0u;
    while (i < n && map[i] == JS_NO_ROW) ++i;
    if (i == n) {
        *lo = 0u;
        *hi = 0u;
        return;
    }
    while (n > i && map[n - 1u] == JS_NO_ROW) --n;
    *lo = i;
    *hi = n;
}

/* Express the existing chroma upsampling of one output pixel as a short
 * weighted sum of component-plane samples.  Weights sum to *denom (16 for
 * h2v2, 4 for vertical-only, 1 otherwise).  Duplicate sample positions at an
 * edge are kept; the caller simply adds their contributions. */
static int js_upsample_samples(const JsHeader *h, int ci, uint32_t sx,
                               uint32_t sy, JsAccSample out[4], int *denom)
{
    const JsComponent *comp = &h->comp[ci];
    int vs = h->max_v / comp->v;
    uint32_t syc = sy / (uint32_t)vs;
    uint32_t sy2;
    if (syc >= comp->ch) syc = comp->ch - 1u;
    sy2 = syc;
    if (vs == 2) {
        if (sy & 1u) sy2 = syc + 1u;
        else sy2 = syc > 0u ? syc - 1u : 0u;
        if (sy2 >= comp->ch) sy2 = comp->ch - 1u;
    }
    if (comp->h * 2 == h->max_h) {
        uint32_t w = (h->width + 1u) / 2u;
        uint32_t x = sx / 2u;
        uint32_t neigh;
        int vs2 = vs == 2;
        if (x >= w) x = w - 1u;
        if (sx & 1u) neigh = x + 1u < w ? x + 1u : x;
        else neigh = x > 0u ? x - 1u : x;
        out[0].cx = x;     out[0].cy = syc; out[0].weight = 9;
        if (vs2) {
            out[0].slot = 0u;
            out[1].cx = x;     out[1].cy = sy2; out[1].weight = 3; out[1].slot = 1u;
            out[2].cx = neigh; out[2].cy = syc; out[2].weight = 3; out[2].slot = 2u;
            out[3].cx = neigh; out[3].cy = sy2; out[3].weight = 1; out[3].slot = 3u;
        } else {
            out[0].slot = 0u;
            out[1].cx = x;     out[1].cy = syc; out[1].weight = 3; out[1].slot = 0u;
            out[2].cx = neigh; out[2].cy = syc; out[2].weight = 3; out[2].slot = 1u;
            out[3].cx = neigh; out[3].cy = syc; out[3].weight = 1; out[3].slot = 1u;
        }
        *denom = 16;
        return 4;
    }
    {
        uint32_t col = (uint32_t)((uint64_t)sx * (uint64_t)comp->h /
                                  (uint64_t)h->max_h);
        if (col >= comp->cw) col = comp->cw - 1u;
        if (vs == 2) {
            out[0].cx = col; out[0].cy = syc; out[0].weight = 3; out[0].slot = 0u;
            out[1].cx = col; out[1].cy = sy2; out[1].weight = 1; out[1].slot = 1u;
            *denom = 4;
            return 2;
        }
        out[0].cx = col; out[0].cy = syc; out[0].weight = 1; out[0].slot = 0u;
        *denom = 1;
        return 1;
    }
}

/* Fold one block's coefficient deltas (natural IDCT order) into the output
 * component accumulators.  Only output pixels whose mapped source pixel's
 * upsample support intersects this block are visited. */
static void js_accum_block(JsAccumState *acc, int ci, uint32_t bx,
                           uint32_t by, const int32_t delta[64])
{
    const JsHeader *h = acc->h;
    const JsComponent *comp = &h->comp[ci];
    const uint16_t *qt = h->qt[comp->tq];
    uint64_t cx0, cx1, cy0, cy1;
    uint64_t sx_lo, sx_end, sy_lo, sy_end;
    uint32_t ox0, ox1, oy0, oy1, ox, oy;
    int any = 0;
    int i;
    for (i = 0; i < 64; ++i) {
        if (delta[i] != 0) {
            any = 1;
            break;
        }
    }
    if (!any || acc->x_lo >= acc->x_hi || acc->y_lo >= acc->y_hi) return;
    cx0 = (uint64_t)bx * 8u;
    cx1 = cx0 + 7u;
    cy0 = (uint64_t)by * 8u;
    cy1 = cy0 + 7u;
    if (cx0 >= comp->cw || cy0 >= comp->ch) return;
    if (cx1 >= comp->cw) cx1 = comp->cw - 1u;
    if (cy1 >= comp->ch) cy1 = comp->ch - 1u;
    if (comp->h * 2 == h->max_h) {
        if (cx0 > 0u) --cx0;
        if (cx1 + 1u < comp->cw) ++cx1;
    }
    if (comp->v * 2 == h->max_v) {
        if (cy0 > 0u) --cy0;
        if (cy1 + 1u < comp->ch) ++cy1;
    }
    sx_lo = (cx0 * (uint64_t)h->max_h + (uint64_t)comp->h - 1u) /
            (uint64_t)comp->h;
    sx_end = ((cx1 + 1u) * (uint64_t)h->max_h + (uint64_t)comp->h - 1u) /
             (uint64_t)comp->h;
    sy_lo = (cy0 * (uint64_t)h->max_v + (uint64_t)comp->v - 1u) /
            (uint64_t)comp->v;
    sy_end = ((cy1 + 1u) * (uint64_t)h->max_v + (uint64_t)comp->v - 1u) /
             (uint64_t)comp->v;
    if (sx_lo >= (uint64_t)h->width || sy_lo >= (uint64_t)h->height) return;
    if (sx_end > (uint64_t)h->width) sx_end = h->width;
    if (sy_end > (uint64_t)h->height) sy_end = h->height;
    ox0 = js_map_lower(acc->x_map, acc->x_lo, acc->x_hi, (uint32_t)sx_lo);
    ox1 = js_map_lower(acc->x_map, acc->x_lo, acc->x_hi, (uint32_t)sx_end);
    oy0 = js_map_lower(acc->y_map, acc->y_lo, acc->y_hi, (uint32_t)sy_lo);
    oy1 = js_map_lower(acc->y_map, acc->y_lo, acc->y_hi, (uint32_t)sy_end);
    for (oy = oy0; oy < oy1; ++oy) {
        uint32_t sy = acc->y_map[oy];
        if (sy == JS_NO_ROW) continue;
        for (ox = ox0; ox < ox1; ++ox) {
            uint32_t sx = acc->x_map[ox];
            JsAccSample samples[4];
            int denom = 1;
            int ns, si;
            size_t out_base;
            if (sx == JS_NO_ROW) continue;
            ns = js_upsample_samples(h, ci, sx, sy, samples, &denom);
            out_base = ((size_t)oy * (size_t)acc->rq->out_w + (size_t)ox) *
                       (size_t)acc->slot_total + (size_t)acc->slot_off[ci];
            for (si = 0; si < ns; ++si) {
                uint32_t lx, ly;
                int dup = 0;
                int sj;
                /* A vs==1 hs==2 pixel lists the current (or neighbour) sample
                 * twice so the odd/pair weights are explicit; the slot holds
                 * the sample value itself and must be accumulated once. */
                for (sj = 0; sj < si; ++sj) {
                    if (samples[sj].slot == samples[si].slot) {
                        dup = 1;
                        break;
                    }
                }
                if (dup) continue;
                if ((samples[si].cx >> 3) != bx ||
                    (samples[si].cy >> 3) != by)
                    continue;
                lx = samples[si].cx & 7u;
                ly = samples[si].cy & 7u;
                for (i = 0; i < 64; ++i) {
                    int32_t d = delta[i];
                    int u, v;
                    double f;
                    if (d == 0) continue;
                    u = i & 7;
                    v = i >> 3;
                    f = (double)d * (double)qt[i] *
                        js_idct_basis[lx][u] *
                        js_idct_basis[ly][v] * 0.25;
                    acc->accum[out_base + samples[si].slot] += (float)f;
                }
            }
            (void)denom;
        }
    }
}

static uint8_t js_accum_sample_value(const float *acc)
{
    double v = (double)*acc + 128.0;
    int value = (int)(v + 0.5);
    if ((double)value > v + 0.5) --value;
    if (value < 0) value = 0;
    if (value > 255) value = 255;
    return (uint8_t)value;
}

/* ------------------------------------------------------------------ */
/* Generic multi-scan traversal and plane sampling                     */
/* ------------------------------------------------------------------ */

typedef struct JsScanWork {
    int mode;                 /* JS_MODE_COEFF or JS_MODE_ACCUM */
    int16_t *coeff[4];
    uint64_t *nz[4];
    uint64_t *neg[4];
    JsAccumState *acc;
} JsScanWork;

static uint8_t js_plane_sample(const uint8_t *plane, uint32_t x0, uint32_t y0,
                               uint32_t stride, uint32_t pheight,
                               uint32_t cx, uint32_t cy)
{
    uint32_t lx, ly;
    if (cx < x0) cx = x0;
    if (cx >= x0 + stride) cx = x0 + stride - 1u;
    if (cy < y0) cy = y0;
    if (cy >= y0 + pheight) cy = y0 + pheight - 1u;
    lx = cx - x0;
    ly = cy - y0;
    return plane[(size_t)ly * stride + lx];
}

static int js_plane_component_value(const JsHeader *h, int ci,
                                    const uint8_t *plane, uint32_t x0,
                                    uint32_t y0, uint32_t stride,
                                    uint32_t pheight, uint32_t sx, uint32_t sy)
{
    const JsComponent *comp = &h->comp[ci];
    int vs = h->max_v / comp->v;
    uint32_t syc = sy / (uint32_t)vs;
    uint32_t sy2;
    if (syc >= comp->ch) syc = comp->ch - 1u;
    sy2 = syc;
    if (vs == 2) {
        if (sy & 1u) sy2 = syc + 1u;
        else sy2 = syc > 0u ? syc - 1u : 0u;
        if (sy2 >= comp->ch) sy2 = comp->ch - 1u;
    }
    if (comp->h * 2 == h->max_h) {
        uint32_t w = (h->width + 1u) / 2u;
        uint32_t x = sx / 2u;
        int n, f, cur, prev, next, val;
        if (x >= w) x = w - 1u;
        n = js_plane_sample(plane, x0, y0, stride, pheight, x, syc);
        f = js_plane_sample(plane, x0, y0, stride, pheight, x, sy2);
        cur = 3 * n + f;
        if (x == 0u) prev = cur;
        else {
            n = js_plane_sample(plane, x0, y0, stride, pheight, x - 1u, syc);
            f = js_plane_sample(plane, x0, y0, stride, pheight, x - 1u, sy2);
            prev = 3 * n + f;
        }
        if (x + 1u < w) {
            n = js_plane_sample(plane, x0, y0, stride, pheight, x + 1u, syc);
            f = js_plane_sample(plane, x0, y0, stride, pheight, x + 1u, sy2);
            next = 3 * n + f;
        } else {
            next = cur;
        }
        val = (sx & 1u) ? ((3 * cur + next + 8) >> 4)
                        : ((3 * cur + prev + 8) >> 4);
        return val & 0xff;
    }
    {
        uint32_t col = (uint32_t)((uint64_t)sx * (uint64_t)comp->h /
                                  (uint64_t)h->max_h);
        int n, f;
        if (col >= comp->cw) col = comp->cw - 1u;
        n = js_plane_sample(plane, x0, y0, stride, pheight, col, syc);
        f = js_plane_sample(plane, x0, y0, stride, pheight, col, sy2);
        if (vs == 2) return (3 * n + f + 2) >> 2;
        return n;
    }
}

static QwStatus js_scan_block(JsEntropy *e, JsHeader *h, const JsPlan *p,
                              JsRun *run, JsScanWork *w, const JsScan *scan,
                              int ci, uint32_t bx, uint32_t by, int *pred)
{
    const JsComponent *comp = &h->comp[ci];
    run->blocks_decoded++;
    if (w->mode == JS_MODE_ACCUM) {
        int32_t delta[64];
        uint32_t mi = by * comp->blocks_x + bx;
        memset(delta, 0, sizeof(delta));
        if (js_prog_block_accum(e, h, ci, &w->nz[ci][mi], &w->neg[ci][mi],
                                pred, scan->ss, scan->se, scan->ah, scan->al,
                                delta) != 0)
            return e->error_status != QW_STATUS_OK ? e->error_status
                                                   : QW_STATUS_ERR_FORMAT;
        if (js_cancelled(e->io)) return QW_STATUS_ERR_CANCELLED;
        js_accum_block(w->acc, ci, bx, by, delta);
        return QW_STATUS_OK;
    }
    {
        int16_t *target = NULL;
        int in_target = p->tbw[ci] != 0u && p->tbh[ci] != 0u &&
                        bx >= p->bx0[ci] && bx <= p->bx1[ci] &&
                        by >= p->by0[ci] && by <= p->by1[ci];
        if (in_target)
            target = w->coeff[ci] +
                     (((size_t)(by - p->by0[ci]) * p->tbw[ci] +
                       (size_t)(bx - p->bx0[ci])) * 64u);
        if (h->progressive) {
            uint32_t mi = by * comp->blocks_x + bx;
            if (js_prog_block_coeff(e, h, ci, target, &w->nz[ci][mi], pred,
                                    scan->ss, scan->se, scan->ah, scan->al) != 0)
                return e->error_status != QW_STATUS_OK ? e->error_status
                                                       : QW_STATUS_ERR_FORMAT;
        } else {
            int16_t scratch[64];
            int16_t *dst = target != NULL ? target : scratch;
            memset(dst, 0, 64u * sizeof(int16_t));
            js_decode_baseline_block(e, h, ci, dst, pred);
            if (e->error)
                return e->error_status != QW_STATUS_OK ? e->error_status
                                                       : QW_STATUS_ERR_FORMAT;
        }
    }
    return QW_STATUS_OK;
}

static QwStatus js_decode_one_scan(JsEntropy *e, JsHeader *h, const JsPlan *p,
                                   JsRun *run, JsScanWork *w,
                                   const JsScan *scan)
{
    int pred[4] = { 0, 0, 0, 0 };
    int i;
    int noninterleaved = scan->ncomp == 1;
    uint32_t total;
    uint32_t unit;
    QwStatus st;
    if (h->progressive) {
        for (i = 0; i < scan->ncomp; ++i) {
            const JsComponent *comp = &h->comp[scan->comp_index[i]];
            if (scan->ss == 0) {
                if (scan->ah == 0 && !h->dc[comp->td].valid)
                    return QW_STATUS_ERR_FORMAT;
            } else if (!h->ac[comp->ta].valid) {
                return QW_STATUS_ERR_FORMAT;
            }
        }
    }
    e->eobrun = 0;
    if (noninterleaved) {
        const JsComponent *comp = &h->comp[scan->comp_index[0]];
        total = comp->comp_blocks_x * comp->comp_blocks_y;
        for (unit = 0u; unit < total; ++unit) {
            uint32_t bx = unit % comp->comp_blocks_x;
            uint32_t by = unit / comp->comp_blocks_x;
            if (h->restart_interval != 0 && unit != 0u &&
                unit % (uint32_t)h->restart_interval == 0u) {
                st = js_entropy_restart(e, pred);
                if (st != QW_STATUS_OK) return st;
            }
            st = js_scan_block(e, h, p, run, w, scan, scan->comp_index[0],
                               bx, by, &pred[0]);
            if (st != QW_STATUS_OK) return st;
            run->mcus_scanned++;
            if ((unit & 63u) == 0u && js_cancelled(e->io))
                return QW_STATUS_ERR_CANCELLED;
        }
    } else {
        total = h->mcu_x * h->mcu_y;
        for (unit = 0u; unit < total; ++unit) {
            uint32_t mx = unit % h->mcu_x;
            uint32_t my = unit / h->mcu_x;
            if (h->restart_interval != 0 && unit != 0u &&
                unit % (uint32_t)h->restart_interval == 0u) {
                st = js_entropy_restart(e, pred);
                if (st != QW_STATUS_OK) return st;
            }
            for (i = 0; i < scan->ncomp; ++i) {
                int ci = scan->comp_index[i];
                const JsComponent *comp = &h->comp[ci];
                int v, hx;
                for (v = 0; v < comp->v; ++v) {
                    for (hx = 0; hx < comp->h; ++hx) {
                        uint32_t bx = mx * (uint32_t)comp->h + (uint32_t)hx;
                        uint32_t by = my * (uint32_t)comp->v + (uint32_t)v;
                        st = js_scan_block(e, h, p, run, w, scan, ci,
                                           bx, by, &pred[i]);
                        if (st != QW_STATUS_OK) return st;
                    }
                }
            }
            run->mcus_scanned++;
            if ((unit & 31u) == 0u && js_cancelled(e->io))
                return QW_STATUS_ERR_CANCELLED;
        }
    }
    return QW_STATUS_OK;
}

static QwStatus js_process_all_scans(JsIo *io, JsHeader *h, const JsPlan *p,
                                     JsRun *run, JsScanWork *w)
{
    JsScan scan = h->first_scan;
    JsEntropy e;
    int scans = 0;
    int have_scan = 1;
    int marker = 0;
    int marker_count = 0;
    QwStatus st;
    js_io_seek(io, h->entropy_start);
    while (have_scan) {
        js_entropy_init(&e, io);
        st = js_decode_one_scan(&e, h, p, run, w, &scan);
        if (st != QW_STATUS_OK) return st;
        scans++;
        st = js_entropy_next_marker(&e, &marker);
        if (st != QW_STATUS_OK) return st;
        for (;;) {
            if (marker == 0xd9) {
                have_scan = 0;
                break;
            }
            if (marker == 0xda) {
                st = js_read_sos_header(io, h, &scan);
                if (st != QW_STATUS_OK) return st;
                break;
            }
            if (marker == 0xd8 || marker == 0x01) {
                st = js_io_next_marker(io, &marker);
                if (st != QW_STATUS_OK) return st;
                continue;
            }
            if (marker == 0x00 || (marker >= 0xd0 && marker <= 0xd7))
                return QW_STATUS_ERR_FORMAT;
            st = js_process_marker_segment(io, marker, h);
            if (st != QW_STATUS_OK) return st;
            st = js_io_next_marker(io, &marker);
            if (st != QW_STATUS_OK) return st;
            if (++marker_count > 100000) return QW_STATUS_ERR_FORMAT;
        }
    }
    return scans > 0 ? QW_STATUS_OK : QW_STATUS_ERR_FORMAT;
}

static QwStatus js_decode_coeff_all(
    JsIo *io, JsHeader *h, const JsRequest *rq, JsPlan *p,
    uint32_t *x_map, uint32_t *y_map, uint8_t *out,
    QwJpegStreamSession *sess, JsRun *run, JsMem *mem)
{
    JsScanWork w;
    uint8_t *nz_mem = NULL;
    int16_t *coeff_mem = NULL;
    uint8_t *plane_mem = NULL;
    uint64_t nz_bytes = 0u, coeff_bytes = 0u, plane_bytes = 0u;
    uint8_t *plane_ptr[4] = { NULL, NULL, NULL, NULL };
    uint32_t stride[4] = { 0u, 0u, 0u, 0u };
    uint32_t pheight[4] = { 0u, 0u, 0u, 0u };
    size_t off;
    int c;
    QwStatus status = QW_STATUS_OK;
    (void)sess;
    memset(&w, 0, sizeof(w));
    w.mode = JS_MODE_COEFF;
    if (h->progressive) {
        nz_bytes = p->mask_nz_bytes;
        nz_mem = (uint8_t *)js_mem_alloc(mem, nz_bytes, 1);
        if (nz_mem == NULL) {
            status = (mem->limit != 0u) ? QW_STATUS_ERR_RESOURCE_LIMIT
                                       : QW_STATUS_ERR_OUT_OF_MEMORY;
            goto cleanup;
        }
        off = 0u;
        for (c = 0; c < h->ncomp; ++c) {
            uint64_t bytes = (uint64_t)h->comp[c].blocks_x *
                             (uint64_t)h->comp[c].blocks_y * 8u;
            w.nz[c] = (uint64_t *)(void *)(nz_mem + off);
            off += (size_t)bytes;
        }
    }
    coeff_bytes = p->coeff_bytes;
    coeff_mem = (int16_t *)js_mem_alloc(mem, coeff_bytes, 1);
    if (coeff_bytes != 0u && coeff_mem == NULL) {
        status = (mem->limit != 0u) ? QW_STATUS_ERR_RESOURCE_LIMIT
                                   : QW_STATUS_ERR_OUT_OF_MEMORY;
        goto cleanup;
    }
    plane_bytes = p->plane_bytes;
    plane_mem = (uint8_t *)js_mem_alloc(mem, plane_bytes, 0);
    if (plane_bytes != 0u && plane_mem == NULL) {
        status = (mem->limit != 0u) ? QW_STATUS_ERR_RESOURCE_LIMIT
                                   : QW_STATUS_ERR_OUT_OF_MEMORY;
        goto cleanup;
    }
    off = 0u;
    for (c = 0; c < h->ncomp; ++c) {
        uint64_t cb = (uint64_t)p->tbw[c] * (uint64_t)p->tbh[c] * 128u;
        w.coeff[c] = coeff_mem != NULL
            ? (int16_t *)(void *)((uint8_t *)coeff_mem + off) : NULL;
        off += (size_t)cb;
    }
    off = 0u;
    for (c = 0; c < h->ncomp; ++c) {
        uint64_t pb = (uint64_t)p->tbw[c] * (uint64_t)p->tbh[c] * 64u;
        stride[c] = p->tbw[c] * 8u;
        pheight[c] = p->tbh[c] * 8u;
        plane_ptr[c] = plane_mem != NULL ? plane_mem + off : NULL;
        off += (size_t)pb;
    }
    status = js_process_all_scans(io, h, p, run, &w);
    if (status != QW_STATUS_OK) goto cleanup;
    /* IDCT only the retained target blocks. */
    for (c = 0; c < h->ncomp; ++c) {
        uint32_t by, bx;
        const JsComponent *comp = &h->comp[c];
        if (w.coeff[c] == NULL || plane_ptr[c] == NULL) continue;
        for (by = p->by0[c]; by <= p->by1[c]; ++by) {
            for (bx = p->bx0[c]; bx <= p->bx1[c]; ++bx) {
                const int16_t *block = w.coeff[c] +
                    (((size_t)(by - p->by0[c]) * p->tbw[c] +
                      (size_t)(bx - p->bx0[c])) * 64u);
                uint8_t *dst = plane_ptr[c] +
                    (size_t)(by - p->by0[c]) * 8u * stride[c] +
                    (size_t)(bx - p->bx0[c]) * 8u;
                js_idct_block(block, h->qt[comp->tq], dst, stride[c]);
            }
            if ((by & 7u) == 0u && js_cancelled(io)) {
                status = QW_STATUS_ERR_CANCELLED;
                goto cleanup;
            }
        }
    }
    {
        uint32_t ox, oy;
        for (oy = 0u; oy < rq->out_h; ++oy) {
            uint32_t sy = y_map[oy];
            if (sy == JS_NO_ROW) continue;
            for (ox = 0u; ox < rq->out_w; ++ox) {
                uint32_t sx = x_map[ox];
                uint8_t *dst = out + ((size_t)oy * rq->out_w + ox) * 4u;
                int v0, v1 = 0, v2 = 0;
                if (sx == JS_NO_ROW) continue;
                v0 = js_plane_component_value(h, 0, plane_ptr[0],
                        p->bx0[0] * 8u, p->by0[0] * 8u, stride[0],
                        pheight[0], sx, sy);
                if (h->ncomp == 3) {
                    v1 = js_plane_component_value(h, 1, plane_ptr[1],
                            p->bx0[1] * 8u, p->by0[1] * 8u, stride[1],
                            pheight[1], sx, sy);
                    v2 = js_plane_component_value(h, 2, plane_ptr[2],
                            p->bx0[2] * 8u, p->by0[2] * 8u, stride[2],
                            pheight[2], sx, sy);
                }
                js_rgb_to_rgba(h, v0, v1, v2, dst);
            }
            if ((oy & 31u) == 0u && js_cancelled(io)) {
                status = QW_STATUS_ERR_CANCELLED;
                goto cleanup;
            }
        }
    }
    run->rows_scanned = h->height;
    status = QW_STATUS_OK;

cleanup:
    if (nz_mem != NULL) js_mem_free(mem, nz_mem, nz_bytes);
    if (coeff_mem != NULL) js_mem_free(mem, coeff_mem, coeff_bytes);
    if (plane_mem != NULL) js_mem_free(mem, plane_mem, plane_bytes);
    return status;
}

static QwStatus js_decode_accum_all(
    JsIo *io, JsHeader *h, const JsRequest *rq, JsPlan *p,
    uint32_t *x_map, uint32_t *y_map, uint8_t *out,
    QwJpegStreamSession *sess, JsRun *run, JsMem *mem)
{
    JsScanWork w;
    JsAccumState acc;
    uint8_t *nz_mem = NULL, *neg_mem = NULL;
    float *accum = NULL;
    uint64_t nz_bytes = 0u, neg_bytes = 0u, accum_bytes = 0u;
    size_t off;
    int c;
    QwStatus status = QW_STATUS_OK;
    (void)sess;
    memset(&w, 0, sizeof(w));
    memset(&acc, 0, sizeof(acc));
    w.mode = JS_MODE_ACCUM;
    nz_bytes = p->mask_nz_bytes;
    neg_bytes = p->mask_neg_bytes;
    nz_mem = (uint8_t *)js_mem_alloc(mem, nz_bytes, 1);
    neg_mem = (uint8_t *)js_mem_alloc(mem, neg_bytes, 1);
    accum_bytes = p->accum_bytes;
    accum = (float *)js_mem_alloc(mem, accum_bytes, 1);
    if ((nz_bytes != 0u && nz_mem == NULL) ||
        (neg_bytes != 0u && neg_mem == NULL) ||
        (accum_bytes != 0u && accum == NULL)) {
        status = (mem->limit != 0u) ? QW_STATUS_ERR_RESOURCE_LIMIT
                                   : QW_STATUS_ERR_OUT_OF_MEMORY;
        goto cleanup;
    }
    off = 0u;
    for (c = 0; c < h->ncomp; ++c) {
        uint64_t bytes = (uint64_t)h->comp[c].blocks_x *
                         (uint64_t)h->comp[c].blocks_y * 8u;
        w.nz[c] = (uint64_t *)(void *)(nz_mem + off);
        w.neg[c] = (uint64_t *)(void *)(neg_mem + off);
        off += (size_t)bytes;
    }
    acc.h = h;
    acc.rq = rq;
    acc.accum = accum;
    acc.x_map = x_map;
    acc.y_map = y_map;
    acc.out_comps = p->out_components;
    acc.slot_total = p->accum_slot_total;
    {
        uint32_t so = 0u;
        for (c = 0; c < h->ncomp; ++c) {
            acc.slot_off[c] = so;
            so += p->accum_slots[c];
        }
    }
    js_valid_output_interval(x_map, rq->out_w, &acc.x_lo, &acc.x_hi);
    js_valid_output_interval(y_map, rq->out_h, &acc.y_lo, &acc.y_hi);
    w.acc = &acc;
    status = js_process_all_scans(io, h, p, run, &w);
    if (status != QW_STATUS_OK) goto cleanup;
    {
        uint32_t ox, oy;
        for (oy = 0u; oy < rq->out_h; ++oy) {
            uint32_t sy;
            if (y_map[oy] == JS_NO_ROW) continue;
            sy = y_map[oy];
            for (ox = 0u; ox < rq->out_w; ++ox) {
                uint32_t sx;
                size_t base;
                int vals[3] = { 0, 0, 0 };
                int ci;
                uint8_t *dst = out + ((size_t)oy * rq->out_w + ox) * 4u;
                if (x_map[ox] == JS_NO_ROW) continue;
                sx = x_map[ox];
                base = (size_t)oy * (size_t)rq->out_w + (size_t)ox;
                base *= (size_t)acc.slot_total;
                for (ci = 0; ci < h->ncomp; ++ci) {
                    JsAccSample samples[4];
                    int denom = 1;
                    int ns = js_upsample_samples(h, ci, sx, sy, samples,
                                                 &denom);
                    unsigned sum = 0u;
                    int si;
                    int val;
                    for (si = 0; si < ns; ++si) {
                        int sv = js_accum_sample_value(
                            &accum[base + acc.slot_off[ci] +
                                   samples[si].slot]);
                        sum += (unsigned)(samples[si].weight * sv);
                    }
                    if (denom == 16) val = (int)((sum + 8u) >> 4);
                    else if (denom == 4) val = (int)((sum + 2u) >> 2);
                    else val = (int)sum;
                    vals[ci] = val;
                }
                js_rgb_to_rgba(h, vals[0], vals[1], vals[2], dst);
            }
            if ((oy & 31u) == 0u && js_cancelled(io)) {
                status = QW_STATUS_ERR_CANCELLED;
                goto cleanup;
            }
        }
    }
    run->rows_scanned = h->height;
    status = QW_STATUS_OK;

cleanup:
    if (nz_mem != NULL) js_mem_free(mem, nz_mem, nz_bytes);
    if (neg_mem != NULL) js_mem_free(mem, neg_mem, neg_bytes);
    if (accum != NULL) js_mem_free(mem, accum, accum_bytes);
    return status;
}
