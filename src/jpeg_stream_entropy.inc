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

