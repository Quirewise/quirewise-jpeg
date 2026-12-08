#include "quirewise/jpeg/jpeg.h"

#include <stdlib.h>
#include <string.h>

#define JPEG_MAX_COMPONENTS 4
#define JPEG_MAX_MCUS 262144u

typedef struct JpegHuffman {
    int valid;
    uint8_t counts[17];
    int32_t first[17];
    int32_t offset[17];
    uint8_t *values;
    size_t value_count;
} JpegHuffman;

typedef struct JpegComponent {
    int id;
    int h;
    int v;
    int tq;
    int td;
    int ta;
    int blocks_x;
    int blocks_y;
    int32_t dc_pred;
    uint8_t *plane;
    size_t stride;
} JpegComponent;

typedef struct JpegState {
    const uint8_t *data;
    size_t size;
    size_t position;
    unsigned bit_buffer;
    int bit_count;
    uint8_t quant[4][64];
    JpegHuffman dc[4];
    JpegHuffman ac[4];
    int width;
    int height;
    int component_count;
    JpegComponent components[JPEG_MAX_COMPONENTS];
    int max_h;
    int max_v;
    int mcus_x;
    int mcus_y;
    int restart_interval;
    int adobe_transform;
} JpegState;

/* Zigzag index -> natural (row-major) index. */
static const uint8_t jpeg_zigzag[64] = {
    0,  1,  8,  16, 9,  2,  3,  10, 17, 24, 32, 25, 18, 11, 4,  5,
    12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6,  7,  14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63
};

/* cos((2x+1) * u * pi / 16) for u (row) and x (column). */
static const double jpeg_cos[8][8] = {
    {1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0},
    {0.980785280, 0.831469612, 0.555570233, 0.195090322, -0.195090322,
     -0.555570233, -0.831469612, -0.980785280},
    {0.923879533, 0.382683432, -0.382683432, -0.923879533, -0.923879533,
     -0.382683432, 0.382683432, 0.923879533},
    {0.831469612, -0.195090322, -0.980785280, -0.555570233, 0.555570233,
     0.980785280, 0.195090322, -0.831469612},
    {0.707106781, -0.707106781, -0.707106781, 0.707106781, 0.707106781,
     -0.707106781, -0.707106781, 0.707106781},
    {0.555570233, -0.980785280, 0.195090322, 0.831469612, -0.831469612,
     -0.195090322, 0.980785280, -0.555570233},
    {0.382683432, -0.923879533, 0.923879533, -0.382683432, -0.382683432,
     0.923879533, -0.923879533, 0.382683432},
    {0.195090322, -0.555570233, 0.831469612, -0.980785280, 0.980785280,
     -0.831469612, 0.555570233, -0.195090322}
};

static int jpeg_u16(const uint8_t *p) { return (p[0] << 8) | p[1]; }

static int jpeg_next_marker(JpegState *s)
{
    while (s->position + 1u < s->size) {
        if (s->data[s->position] == 0xffu) {
            uint8_t marker = s->data[s->position + 1u];
            if (marker != 0x00u && marker != 0xffu) {
                s->position += 2u;
                return marker;
            }
        }
        s->position++;
    }
    return -1;
}

static void jpeg_build_huffman(JpegHuffman *table, const uint8_t *counts,
                               const uint8_t *values)
{
    int32_t code = 0;
    int32_t index = 0;
    int length;
    size_t total = 0u;
    memcpy(table->counts, counts, 17u);
    for (length = 1; length <= 16; ++length) {
        total += table->counts[length];
    }
    table->value_count = total;
    table->values = (uint8_t *)malloc(total ? total : 1u);
    if (table->values != NULL && total != 0u) {
        memcpy(table->values, values, total);
    }
    table->valid = table->values != NULL;
    for (length = 1; length <= 16; ++length) {
        table->first[length] = code;
        table->offset[length] = index;
        index += table->counts[length];
        code += table->counts[length];
        code <<= 1;
    }
}

static void jpeg_free_huffman(JpegHuffman *table)
{
    free(table->values);
    table->values = NULL;
    table->valid = 0;
}

static int jpeg_get_bit(JpegState *s)
{
    if (s->bit_count == 0) {
        if (s->position >= s->size) {
            return 0;
        }
        s->bit_buffer = s->data[s->position++];
        if (s->bit_buffer == 0xffu && s->position < s->size &&
            s->data[s->position] == 0x00u) {
            s->position++;
        }
        s->bit_count = 8;
    }
    s->bit_count--;
    return (int)((s->bit_buffer >> s->bit_count) & 1u);
}

static int jpeg_decode_huffman(JpegState *s, const JpegHuffman *table)
{
    int32_t code = 0;
    int length;
    if (!table->valid) {
        return -1;
    }
    for (length = 1; length <= 16; ++length) {
        code = (code << 1) | jpeg_get_bit(s);
        if (table->counts[length] != 0u && code >= table->first[length] &&
            code - table->first[length] < table->counts[length]) {
            int32_t index = table->offset[length] +
                            (code - table->first[length]);
            if (index >= 0 && (size_t)index < table->value_count) {
                return table->values[index];
            }
            return -1;
        }
    }
    return -1;
}

static int jpeg_extend(int value, int bits)
{
    if (bits == 0) {
        return 0;
    }
    if (value < (1 << (bits - 1))) {
        value += 1 - (1 << bits);
    }
    return value;
}

static void jpeg_idct(const double *in, uint8_t *out)
{
    double temp[64];
    int y;
    int x;
    for (y = 0; y < 8; ++y) {
        for (x = 0; x < 8; ++x) {
            double sum = 0.0;
            int u;
            for (u = 0; u < 8; ++u) {
                sum += in[y * 8 + u] * (u == 0 ? 0.707106781 : 1.0) *
                       jpeg_cos[u][x];
            }
            temp[y * 8 + x] = sum * 0.5;
        }
    }
    for (x = 0; x < 8; ++x) {
        for (y = 0; y < 8; ++y) {
            double sum = 0.0;
            int v;
            for (v = 0; v < 8; ++v) {
                sum += temp[v * 8 + x] * (v == 0 ? 0.707106781 : 1.0) *
                       jpeg_cos[v][y];
            }
            sum = sum * 0.5 + 128.0;
            if (sum < 0.0) sum = 0.0;
            if (sum > 255.0) sum = 255.0;
            out[y * 8 + x] = (uint8_t)(sum + 0.5);
        }
    }
}

static int jpeg_decode_block(JpegState *s, JpegComponent *component,
                             uint8_t *out)
{
    double coefficients[64];
    const JpegHuffman *dc_table = &s->dc[component->td];
    const JpegHuffman *ac_table = &s->ac[component->ta];
    const uint8_t *quant = s->quant[component->tq];
    int size;
    int k;
    memset(coefficients, 0, sizeof(coefficients));
    size = jpeg_decode_huffman(s, dc_table);
    if (size < 0 || size > 11) {
        return 0;
    }
    if (size != 0) {
        int value = 0;
        int i;
        for (i = 0; i < size; ++i) {
            value = (value << 1) | jpeg_get_bit(s);
        }
        component->dc_pred += jpeg_extend(value, size);
    }
    coefficients[0] = (double)component->dc_pred * quant[0];
    for (k = 1; k < 64; ++k) {
        int rs = jpeg_decode_huffman(s, ac_table);
        int run;
        int value_size;
        int value = 0;
        int i;
        if (rs < 0) {
            return 0;
        }
        if (rs == 0) {
            break; /* EOB */
        }
        run = rs >> 4;
        value_size = rs & 15;
        if (value_size == 0) {
            if (run == 15) {
                k += 15;
                continue;
            }
            break;
        }
        k += run;
        if (k > 63) {
            break;
        }
        for (i = 0; i < value_size; ++i) {
            value = (value << 1) | jpeg_get_bit(s);
        }
        coefficients[jpeg_zigzag[k]] =
            (double)jpeg_extend(value, value_size) * quant[k];
    }
    jpeg_idct(coefficients, out);
    return 1;
}

static void jpeg_store_block(JpegComponent *component, const uint8_t *block,
                             int block_x, int block_y)
{
    int x;
    int y;
    int start_x = block_x * 8;
    int start_y = block_y * 8;
    for (y = 0; y < 8; ++y) {
        for (x = 0; x < 8; ++x) {
            component->plane[(size_t)(start_y + y) * component->stride +
                             (size_t)(start_x + x)] = block[y * 8 + x];
        }
    }
}

void qwjpeg_free(void *pixels) { free(pixels); }

uint32_t qwjpeg_abi_version(void) {
    return QUIREWISE_JPEG_ABI_VERSION;
}

QwStatus qwjpeg_decode_rgb8(const uint8_t *data, size_t size,
                            uint8_t **out_pixels, uint32_t *out_width,
                            uint32_t *out_height)
{
    JpegState s;
    uint8_t *pixels = NULL;
    int saw_frame = 0;
    int saw_scan = 0;
    int i;
    if (data == NULL || size < 4u || out_pixels == NULL ||
        out_width == NULL || out_height == NULL) {
        return QW_STATUS_ERR_FORMAT;
    }
    if (data[0] != 0xffu || data[1] != 0xd8u) {
        return QW_STATUS_ERR_FORMAT;
    }
    memset(&s, 0, sizeof(s));
    s.data = data;
    s.size = size;
    s.position = 2u;
    s.adobe_transform = -1;
    while (s.position + 3u < s.size) {
        int marker = jpeg_next_marker(&s);
        int length;
        size_t segment;
        size_t end;
        if (marker < 0) {
            break;
        }
        if (marker == 0xd9) {
            break;
        }
        if (marker == 0xda) {
            int ns;
            length = jpeg_u16(data + s.position);
            segment = s.position + 2u;
            end = s.position + (size_t)length;
            if (length < 3 || end > size) break;
            ns = data[segment];
            if (ns < 1 || ns > s.component_count) break;
            if (end - segment < 1u + (size_t)ns * 2u + 3u) break;
            for (i = 0; i < ns; ++i) {
                int cid = data[segment + 1u + (size_t)i * 2u];
                int selectors = data[segment + 2u + (size_t)i * 2u];
                int c;
                if ((selectors >> 4) > 3 || (selectors & 15) > 3) {
                    return QW_STATUS_ERR_FORMAT;
                }
                for (c = 0; c < s.component_count; ++c) {
                    if (s.components[c].id == cid) {
                        s.components[c].td = selectors >> 4;
                        s.components[c].ta = selectors & 15;
                    }
                }
            }
            s.position = end;
            saw_scan = 1;
            break;
        }
        length = jpeg_u16(data + s.position);
        segment = s.position + 2u;
        end = s.position + (size_t)length;
        if (length < 2 || end > size) break;
        if (marker == 0xdb) {
            size_t p = segment;
            while (p < end) {
                int precision = data[p] >> 4;
                int id = data[p] & 15;
                p++;
                if (id > 3) break;
                if (precision == 0) {
                    if (p + 64u > end) {
                        break;
                    }
                    for (i = 0; i < 64; ++i) {
                        s.quant[id][i] = data[p + (size_t)i];
                    }
                    p += 64u;
                } else if (precision == 1) {
                    if (p + 128u > end) {
                        break;
                    }
                    for (i = 0; i < 64; ++i) {
                        s.quant[id][i] = (uint8_t)(data[p + 1u +
                                                   (size_t)i * 2u]);
                    }
                    p += 128u;
                } else {
                    break;
                }
            }
        } else if (marker == 0xc0 || marker == 0xc1) {
            int precision;
            if (saw_frame) break;
            precision = data[segment];
            s.height = jpeg_u16(data + segment + 1u);
            s.width = jpeg_u16(data + segment + 3u);
            s.component_count = data[segment + 5u];
            if (precision != 8 || s.component_count < 1 ||
                s.component_count > JPEG_MAX_COMPONENTS || s.width <= 0 ||
                s.height <= 0) {
                return QW_STATUS_ERR_FORMAT;
            }
            if (end - segment < 6u + (size_t)s.component_count * 3u) {
                return QW_STATUS_ERR_FORMAT;
            }
            for (i = 0; i < s.component_count; ++i) {
                const uint8_t *entry = data + segment + 6u +
                                       (size_t)i * 3u;
                s.components[i].id = entry[0];
                s.components[i].h = entry[1] >> 4;
                s.components[i].v = entry[1] & 15;
                s.components[i].tq = entry[2];
                if (s.components[i].h < 1 || s.components[i].v < 1 ||
                    s.components[i].h > 4 || s.components[i].v > 4 ||
                    s.components[i].tq > 3) {
                    return QW_STATUS_ERR_FORMAT;
                }
            }
            saw_frame = 1;
        } else if (marker == 0xc4) {
            size_t p = segment;
            while (p + 17u <= end) {
                int class_id = data[p] >> 4;
                int id = data[p] & 15;
                uint8_t counts[17];
                int total = 0;
                p++;
                if (class_id > 1 || id > 3) {
                    break;
                }
                counts[0] = 0;
                memcpy(counts + 1, data + p, 16u);
                for (i = 1; i <= 16; ++i) {
                    total += counts[i];
                }
                {
                    uint8_t *values = (uint8_t *)malloc(
                        (size_t)(total > 0 ? total : 1));
                    JpegHuffman *target =
                        (class_id == 0) ? &s.dc[id] : &s.ac[id];
                    if (values == NULL) return 0;
                    if ((size_t)total > end - (p + 16u)) {
                        free(values);
                        break;
                    }
                    memcpy(values, data + p + 16u, (size_t)total);
                    jpeg_build_huffman(target, counts, values);
                    free(values);
                }
                p += 16u + (size_t)total;
            }
        } else if (marker == 0xdd) {
            if (length >= 4) {
                s.restart_interval = jpeg_u16(data + segment);
            }
        } else if (marker == 0xee) {
            if (length >= 14 && memcmp(data + segment, "Adobe", 5u) == 0) {
                s.adobe_transform = data[segment + 11u];
            }
        }
        s.position = end;
    }
    if (!saw_frame || !saw_scan) {
        return QW_STATUS_ERR_FORMAT;
    }
    s.max_h = 1;
    s.max_v = 1;
    for (i = 0; i < s.component_count; ++i) {
        if (s.components[i].h > s.max_h) s.max_h = s.components[i].h;
        if (s.components[i].v > s.max_v) s.max_v = s.components[i].v;
    }
    s.mcus_x = (s.width + 8 * s.max_h - 1) / (8 * s.max_h);
    s.mcus_y = (s.height + 8 * s.max_v - 1) / (8 * s.max_v);
    if (s.mcus_x <= 0 || s.mcus_y <= 0 ||
        (uint64_t)s.mcus_x * s.mcus_y > JPEG_MAX_MCUS) {
        return QW_STATUS_ERR_FORMAT;
    }
    for (i = 0; i < s.component_count; ++i) {
        JpegComponent *c = &s.components[i];
        c->blocks_x = s.mcus_x * c->h;
        c->blocks_y = s.mcus_y * c->v;
        c->stride = (size_t)c->blocks_x * 8u;
        c->plane = (uint8_t *)calloc(c->stride * (size_t)c->blocks_y * 8u, 1u);
        if (c->plane == NULL) {
            int j;
            for (j = 0; j < i; ++j) free(s.components[j].plane);
            return QW_STATUS_ERR_FORMAT;
        }
    }
    {
        int mcu;
        int total_mcus = s.mcus_x * s.mcus_y;
        for (mcu = 0; mcu < total_mcus; mcu++) {
            int mcu_x = mcu % s.mcus_x;
            int mcu_y = mcu / s.mcus_x;
            if (s.restart_interval > 0 && mcu > 0 &&
                mcu % s.restart_interval == 0) {
                while (s.position + 1u < s.size &&
                       !(s.data[s.position] == 0xffu &&
                         s.data[s.position + 1u] >= 0xd0u &&
                         s.data[s.position + 1u] <= 0xd7u)) {
                    s.position++;
                }
                s.position += 2u;
                s.bit_count = 0;
                for (i = 0; i < s.component_count; ++i) {
                    s.components[i].dc_pred = 0;
                }
            }
            for (i = 0; i < s.component_count; ++i) {
                JpegComponent *c = &s.components[i];
                int vb;
                int hb;
                for (vb = 0; vb < c->v; ++vb) {
                    for (hb = 0; hb < c->h; ++hb) {
                        uint8_t block[64];
                        if (!jpeg_decode_block(&s, c, block)) {
                            goto decode_failed;
                        }
                        jpeg_store_block(c, block, mcu_x * c->h + hb,
                                         mcu_y * c->v + vb);
                    }
                }
            }
        }
    }
    pixels = (uint8_t *)malloc((size_t)s.width * (size_t)s.height * 3u);
    if (pixels == NULL) {
        goto decode_failed;
    }
    for (int y = 0; y < s.height; ++y) {
        for (int x = 0; x < s.width; ++x) {
            double values[4] = {0.0, 0.0, 0.0, 0.0};
            uint8_t *out = pixels + ((size_t)y * (size_t)s.width + (size_t)x) *
                                       3u;
            for (i = 0; i < s.component_count; ++i) {
                JpegComponent *c = &s.components[i];
                if (c->h == s.max_h && c->v == s.max_v) {
                    int sx = x;
                    int sy = y;
                    if (sx >= (int)c->stride) sx = (int)c->stride - 1;
                    if (sy >= c->blocks_y * 8) sy = c->blocks_y * 8 - 1;
                    values[i] = (double)c->plane[(size_t)sy * c->stride +
                                                 (size_t)sx];
                } else if (s.max_h / c->h > 2 || s.max_v / c->v > 2) {
                    /* libjpeg replicates for 4x chroma factors. */
                    int sx = x * c->h / s.max_h;
                    int sy = y * c->v / s.max_v;
                    if (sx >= (int)c->stride) sx = (int)c->stride - 1;
                    if (sy >= c->blocks_y * 8) sy = c->blocks_y * 8 - 1;
                    values[i] = (double)c->plane[(size_t)sy * c->stride +
                                                 (size_t)sx];
                } else {
                    /* Pixel-centre bilinear resampling, equivalent to
                     * libjpeg's fancy upsampling for 2x factors. */
                    double fx = ((double)x + 0.5) * (double)c->h /
                                    (double)s.max_h - 0.5;
                    double fy = ((double)y + 0.5) * (double)c->v /
                                    (double)s.max_v - 0.5;
                    int x0;
                    int y0;
                    int x1;
                    int y1;
                    double wx;
                    double wy;
                    int max_x = (int)c->stride - 1;
                    int max_y = c->blocks_y * 8 - 1;
                    if (fx < 0.0) fx = 0.0;
                    if (fy < 0.0) fy = 0.0;
                    if (fx > (double)max_x) fx = (double)max_x;
                    if (fy > (double)max_y) fy = (double)max_y;
                    x0 = (int)fx;
                    y0 = (int)fy;
                    x1 = x0 < max_x ? x0 + 1 : x0;
                    y1 = y0 < max_y ? y0 + 1 : y0;
                    wx = fx - (double)x0;
                    wy = fy - (double)y0;
                    values[i] =
                        ((double)c->plane[(size_t)y0 * c->stride + x0] *
                             (1.0 - wx) +
                         (double)c->plane[(size_t)y0 * c->stride + x1] * wx) *
                            (1.0 - wy) +
                        ((double)c->plane[(size_t)y1 * c->stride + x0] *
                             (1.0 - wx) +
                         (double)c->plane[(size_t)y1 * c->stride + x1] * wx) *
                            wy;
                }
            }
            if (s.component_count == 1) {
                out[0] = out[1] = out[2] = (uint8_t)values[0];
            } else if (s.component_count == 3) {
                double yy = values[0];
                double cb = values[1] - 128.0;
                double cr = values[2] - 128.0;
                double r = yy + 1.402 * cr;
                double g = yy - 0.344136 * cb - 0.714136 * cr;
                double b = yy + 1.772 * cb;
                out[0] = (uint8_t)(r < 0 ? 0 : (r > 255 ? 255 : r + 0.5));
                out[1] = (uint8_t)(g < 0 ? 0 : (g > 255 ? 255 : g + 0.5));
                out[2] = (uint8_t)(b < 0 ? 0 : (b > 255 ? 255 : b + 0.5));
            } else if (s.component_count == 4) {
                double k = values[3];
                if (s.adobe_transform == 2) {
                    /* YCCK: YCC decodes to the ink amounts (CMY) and the K
                     * sample is stored inverted. */
                    double yy = values[0];
                    double cb = values[1] - 128.0;
                    double cr = values[2] - 128.0;
                    double c0 = yy + 1.402 * cr;
                    double m0 = yy - 0.344136 * cb - 0.714136 * cr;
                    double y0 = yy + 1.772 * cb;
                    double k0 = 255.0 - k;
                    if (c0 < 0) c0 = 0;
                    if (c0 > 255) c0 = 255;
                    if (m0 < 0) m0 = 0;
                    if (m0 > 255) m0 = 255;
                    if (y0 < 0) y0 = 0;
                    if (y0 > 255) y0 = 255;
                    if (k0 < 0) k0 = 0;
                    if (k0 > 255) k0 = 255;
                    out[0] = (uint8_t)(((255.0 - c0) * (255.0 - k0)) / 255.0);
                    out[1] = (uint8_t)(((255.0 - m0) * (255.0 - k0)) / 255.0);
                    out[2] = (uint8_t)(((255.0 - y0) * (255.0 - k0)) / 255.0);
                } else {
                    /* Adobe stores inverted ink: 255 means no ink. */
                    out[0] = (uint8_t)(values[0] * k / 255.0);
                    out[1] = (uint8_t)(values[1] * k / 255.0);
                    out[2] = (uint8_t)(values[2] * k / 255.0);
                }
            } else {
                out[0] = out[1] = out[2] = 0;
            }
        }
    }
    for (i = 0; i < s.component_count; ++i) {
        free(s.components[i].plane);
        s.components[i].plane = NULL;
    }
    for (i = 0; i < 4; ++i) {
        jpeg_free_huffman(&s.dc[i]);
        jpeg_free_huffman(&s.ac[i]);
    }
    *out_pixels = pixels;
    *out_width = (uint32_t)s.width;
    *out_height = (uint32_t)s.height;
    return QW_STATUS_OK;

decode_failed:
    for (i = 0; i < s.component_count; ++i) {
        free(s.components[i].plane);
    }
    for (i = 0; i < 4; ++i) {
        jpeg_free_huffman(&s.dc[i]);
        jpeg_free_huffman(&s.ac[i]);
    }
    free(pixels);
    return QW_STATUS_ERR_FORMAT;
}
