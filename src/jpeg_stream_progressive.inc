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
