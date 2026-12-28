#ifndef QUIREWISE_JPEG_H
#define QUIREWISE_JPEG_H

/*
 * JPEG decoder/encoder, first-party implementation.
 *
 * Zero dependencies: the translation unit under src/ uses only the C standard
 * library. No libjpeg, jpeg-turbo or other third-party code is linked.
 *
 * Scope: baseline sequential (SOF0) and progressive (SOF2) 8-bit Huffman
 * frames, grayscale, YCbCr (4:4:4, 4:2:2, 4:2:0 and the uncommon
 * 4:4:0/4:1:1/4:1:0 sampling factors), CMYK/YCCK, decoded to tightly packed
 * RGB24 (optionally at a reduced scale). Arithmetic-coded, 12-bit and lossless
 * JPEG are not supported; such streams return QW_STATUS_ERR_FORMAT instead of a
 * partially decoded image.
 *
 * A baseline 4:4:4 YCbCr encoder is provided for test fixtures and re-encoding
 * decoded images; it is not a reference-quality encoder.
 */

#include "quirewise/types/status.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Bumped only for ABI-incompatible changes to the declarations below. Adding
 * entry points, macros or documentation is additive and does not bump it, so
 * the reduced-scale entry points below keep ABI version 2: old callers still
 * link and behave identically. */
#define QUIREWISE_JPEG_ABI_VERSION 2u

/* ABI version of the linked library. */
uint32_t qwjpeg_abi_version(void);

/*
 * Decoded image. `pixels` is malloc-owned (one or three channels), released
 * with qwjpeg_image_free().
 */
typedef struct QwJpegImage {
    uint8_t *pixels;
    size_t size;
    uint32_t width;
    uint32_t height;
    int channels; /* 1 (gray) or 3 (RGB24) */
} QwJpegImage;

/*
 * Decodes a baseline or progressive Huffman JPEG (8-bit, 1..4 components:
 * grayscale, YCbCr, CMYK/YCCK; 1x/2x chroma sampling; restart intervals).
 * On success *out_image owns its buffer. Returns QwStatus; progressive and
 * baseline frames share the same path.
 */
QwStatus qwjpeg_decode_image(const uint8_t *data, size_t size,
                             QwJpegImage *out_image);

/* Releases an image returned by qwjpeg_decode_image. NULL is accepted. */
void qwjpeg_image_free(QwJpegImage *image);

/* Returns 1 when the input starts with a JPEG stream marker. */
int qwjpeg_probe(const void *data, size_t size);

/* Parses the frame header for its dimensions without decoding pixels. */
QwStatus qwjpeg_parse_dimensions(const void *data, size_t size,
                                 uint32_t *out_width, uint32_t *out_height);

/*
 * Decodes `data` into a tightly packed RGB24 buffer (width * height * 3 bytes,
 * row-major, no padding); grayscale frames are expanded to RGB.
 *
 * On success, *out_pixels is a malloc-owned buffer released with
 * qwjpeg_free(), and the two dimension pointers receive the frame size (either
 * dimension pointer may be NULL). Returns QwStatus.
 */
QwStatus qwjpeg_decode_rgb8(const uint8_t *data, size_t size, uint8_t **out_pixels,
                       uint32_t *out_width, uint32_t *out_height);

/* Accepted `denominator` values for the reduced-scale entry points below. */
#define QUIREWISE_JPEG_SCALE_FULL 1u    /* full size, same as the old API */
#define QUIREWISE_JPEG_SCALE_HALF 2u    /* 1/2 in each dimension */
#define QUIREWISE_JPEG_SCALE_QUARTER 4u /* 1/4 in each dimension */
#define QUIREWISE_JPEG_SCALE_EIGHTH 8u  /* 1/8, i.e. one sample per 8x8 block */

/*
 * Reduced-scale decode. `denominator` is the caller's choice of 1, 2, 4 or 8;
 * the decoder has no notion of pages, previews or thumbnails. The reduction is
 * applied while decoding, not afterwards: the IDCT emits only the samples the
 * reduced image needs, the component planes and the output buffer are allocated
 * at the reduced size, and upsampling/colour conversion run per reduced sample.
 * Entropy decoding is unchanged, so progressive multi-scan and restart-marker
 * streams decode exactly the coefficients they would at full size. Because each
 * component is reduced by the factor that lines it up with the output grid,
 * subsampled chroma keeps more of its own resolution than luma (at denominator
 * 2 a 2x-subsampled component is not reduced at all), and the full-size 2x
 * triangle filter is reproduced in the reduced domain as a symmetric
 * [1/8, 3/4, 1/8] kernel instead of being dropped.
 *
 * Output size is ceil(width / denominator) x ceil(height / denominator) in
 * both dimensions, so the last partial block is kept and no row or column is
 * dropped. Each output sample is the box average of the matching denominator x
 * denominator window of the full-size image; the last partial cell averages
 * only samples that exist, never the padding of the encoded block. Luma is an
 * exact area average (the scaled IDCT integrates the basis over the cell, so
 * high frequencies cancel rather than alias); chroma follows the same rule over
 * its own sampling grid. Compared with a full-size decode that is rounded to 8
 * bits and box-averaged afterwards, differences are limited to code-point
 * rounding and clipping at hard colour edges.
 *
 * Channel layout, ownership and lifetime match qwjpeg_decode_image exactly:
 * one channel for a single-component (grayscale) frame, three channels
 * (RGB24) otherwise, tightly packed row-major with no padding, malloc-owned
 * and released with qwjpeg_image_free(). The frame size is written to
 * out_image->width/height; out_image->size is the byte count of the buffer.
 *
 * Errors:
 *   QW_STATUS_ERR_INVALID_ARGUMENT  denominator is not 1, 2, 4 or 8
 *   QW_STATUS_ERR_FORMAT            malformed or unsupported stream, exactly
 *                                   as qwjpeg_decode_image reports it
 *                                   (arithmetic coding, 12-bit, lossless,
 *                                   hierarchical frames, truncated entropy)
 * A denominator of 1 selects the full-size path and produces byte-identical
 * output to qwjpeg_decode_image. On any error the output is reset to empty and
 * nothing is allocated.
 */
QwStatus qwjpeg_decode_image_scaled(const uint8_t *data, size_t size,
                                    uint32_t denominator,
                                    QwJpegImage *out_image);

/*
 * Reduced-scale variant of qwjpeg_decode_rgb8: same RGB24 packing and the same
 * malloc/qwjpeg_free() ownership, expanded grayscale and output-size rounding
 * (ceil) as qwjpeg_decode_image_scaled. `denominator` must be 1, 2, 4 or 8.
 * Returns QW_STATUS_ERR_INVALID_ARGUMENT for any other denominator (before
 * touching *out_pixels, which is still nulled first) and the same statuses as
 * qwjpeg_decode_rgb8 for stream errors. Both dimension pointers may be NULL.
 */
QwStatus qwjpeg_decode_rgb8_scaled(const uint8_t *data, size_t size,
                                   uint32_t denominator, uint8_t **out_pixels,
                                   uint32_t *out_width, uint32_t *out_height);

/*
 * Encodes tightly packed 8-bit samples (channels 1 or 3, row-major, no
 * padding) as a baseline JFIF JPEG at quality 85. On success *out_pixels is a
 * malloc-owned buffer released with qwjpeg_free() and *out_size receives its
 * byte length. Returns QwStatus.
 */
QwStatus qwjpeg_encode_rgb8(const uint8_t *pixels, uint32_t width,
                            uint32_t height, uint32_t channels,
                            uint8_t **out_data, size_t *out_size);

/* Releases a buffer returned by qwjpeg_decode_rgb8 or qwjpeg_encode_rgb8.
 * NULL is accepted. */
void qwjpeg_free(void *pixels);

/* ------------------------------------------------------------------ */
/* M7 streaming / region decode (additive, positional reader)           */
/* ------------------------------------------------------------------ */

/*
 * The stream entry points below decode a source through a positional reader
 * instead of requiring the complete compressed stream in memory.  They are
 * additive: ABI version 2 and all existing whole-buffer entry points are
 * unchanged.  The source has one stored frame (frame 0); EXIF orientation is
 * NOT applied and no embedded preview is ever decoded.  The decoder reads the
 * main frame's baseline (SOF0) or progressive (SOF2) 8-bit Huffman data only.
 *
 * Read callback contract:
 *   - `offset + size <= total_size` is guaranteed by this package.
 *   - Return QW_STATUS_OK after writing exactly `size` bytes and setting
 *     *out_read = size.  A short read with offset + size <= total_size is an
 *     IO error.  Any non-OK status is propagated to the caller.
 *   - A JPEG that ends before its declared structures or EOI is FORMAT, not
 *     IO; this package distinguishes the two.  It never scans past the first
 *     SOS marker when answering a probe, and never asks for negative or
 *     overflowing ranges.
 *
 * Byte counters in QwJpegStreamStats count only the read callback calls made
 * by the current call (requested bytes and returned bytes), so read
 * amplification is directly observable.
 */
typedef QwStatus (*QwJpegStreamReadAtFn)(void *user, uint64_t offset,
                                         uint8_t *dst, size_t size,
                                         size_t *out_read);
typedef int (*QwJpegStreamCancelFn)(void *user);

/*
 * Request fields shared by probe, direct decode and session decode.
 * `struct_size` must be sizeof(QwJpegStreamOptions); `flags` and `reserved`
 * must be zero.  Unknown future tail fields are rejected for now by the exact
 * struct_size check.
 *
 * Sampling modes:
 *   0 or 1 : nearest-neighbour decode of the source window (x,y,width,height).
 *            out_w = out_width ? out_width : width; out_h likewise.
 *            source x = x + floor((2*ox+1)*width / (2*out_w)), clamped to
 *            x+width-1; source y uses the same formula.  The window must lie
 *            entirely inside the source.
 *   2      : full-image rational scale.  x and y must be zero; scale_num and
 *            scale_den must be nonzero.  scaled_w =
 *            round(source_width*scale_num/scale_den), scaled_h likewise
 *            (minimum 1).  For output coordinate (ox,oy), scaled coordinate
 *            (scale_origin_x+ox, scale_origin_y+oy) is used; if it is outside
 *            [0,scaled_w) x [0,scaled_h), that output pixel remains transparent
 *            black (0,0,0,0).  Otherwise source x =
 *            floor((2*scaled_x+1)*source_width / (2*scaled_w)), using the
 *            rounded scaled_w (not the unreduced scale ratio), clamped to
 *            width-1; source y = floor((2*scaled_y+1)*source_height /
 *            (2*scaled_h)), clamped to height-1.  This is the canonical
 *            integer formula (M7 canonical v2) and the Quirewise PNG stream
 *            contract; it matters when source*scale_num/scale_den is not an
 *            integer and a centre falls on a tie.
 *
 * Output is tight, top-down, straight RGBA8 in the caller's out_rgba buffer:
 * width*height*4 bytes (alpha 255 for every mapped pixel; 0,0,0,0 only for
 * unmapped sampling-2 pixels).  Grayscale is expanded to RGB; YCbCr uses the
 * same chroma upsampling and colour conversion as the whole-buffer decoder
 * (2x chroma triangle filter, nearest for other ratios); RGB-direct and Adobe
 * conventions follow that decoder.  Four-component CMYK/YCCK, 12-bit,
 * arithmetic, lossless and unknown SOF codings are rejected with
 * QW_STATUS_ERR_UNSUPPORTED and a QwJpegStreamFallback value.  The caller is
 * responsible for combining this stream contract with any orientation policy.
 *
 * Budgets:
 *   - out_size must equal out_w*out_h*4.  max_output_bytes == 0 means no cap;
 *     otherwise the output size is checked before any output write.
 *   - max_working_bytes == 0 means no cap; otherwise the per-call transient
 *     working set (allocation ledger, excluding the caller's output buffer and
 *     persistent session index) is checked before the first allocation.  A
 *     refusal is QW_STATUS_ERR_RESOURCE_LIMIT; nothing is partially
 *     published as a successful result.
 *
 * Cancellation: the optional cancel callback is polled during header reads,
 * every read, entropy/MCU/block loops, IDCT and sampling loops (at least once
 * per 4 KiB read and once per MCU row / block chunk).  A non-zero return
 * yields QW_STATUS_ERR_CANCELLED.  Output contents after cancellation or any
 * error are unspecified and must not be published.
 */
typedef struct QwJpegStreamOptions {
    uint32_t struct_size;
    uint32_t flags;              /* must be 0 */
    QwJpegStreamReadAtFn read_at;
    void *user;
    QwJpegStreamCancelFn cancel; /* optional */
    void *cancel_user;           /* passed to cancel */
    uint64_t total_size;         /* exact logical input length */
    uint32_t x, y;               /* source window origin */
    uint32_t width, height;      /* source window size */
    uint32_t out_width;          /* 0 selects width */
    uint32_t out_height;         /* 0 selects height */
    uint32_t sampling;           /* 0/1 nearest window, 2 rational full image */
    uint32_t reserved;           /* must be 0 */
    uint64_t max_output_bytes;   /* 0 = no extra cap; checked before writing */
    uint32_t scale_num;          /* sampling 2 numerator */
    uint32_t scale_den;          /* sampling 2 denominator */
    int64_t scale_origin_x;      /* sampling 2 scaled-space origin */
    int64_t scale_origin_y;
    uint64_t max_working_bytes;  /* 0 = no cap; checked before allocation */
} QwJpegStreamOptions;

/*
 * Path values reported by probe/stats.  They describe what the package
 * actually did for this call; no path silently falls back to a full-frame
 * pixel buffer.
 *   SEQUENTIAL_SCAN       baseline interleaved single scan; MCU rows are
 *                         entropy-decoded in order and only the current MCU
 *                         row of coefficients / target state is retained.
 *   PROGRESSIVE_COEFF     progressive target blocks: only target-block
 *                         coefficients are retained, plus one 64-bit
 *                         non-zero mask per frame block (needed to consume
 *                         refinement bits correctly).  All scans are read.
 *   PROGRESSIVE_ACCUMULATE progressive large window / overview: no frame
 *                         coefficients are retained; per-output component
 *                         float accumulators are bounded by output pixels,
 *                         plus one non-zero mask per frame block.  All scans
 *                         are read and every scan's linear contribution is
 *                         accumulated.
 *   BASELINE_COEFF        baseline non-interleaved/multi-scan source: target
 *                         block coefficients are retained; all scans read.
 */
typedef enum QwJpegStreamPath {
    QW_JPEG_STREAM_PATH_NONE = 0,
    QW_JPEG_STREAM_PATH_SEQUENTIAL_SCAN = 1,
    QW_JPEG_STREAM_PATH_PROGRESSIVE_COEFF = 2,
    QW_JPEG_STREAM_PATH_PROGRESSIVE_ACCUMULATE = 3,
    QW_JPEG_STREAM_PATH_BASELINE_COEFF = 4
} QwJpegStreamPath;

/* Stable fallback codes for valid-but-not-native-stream sources. */
typedef enum QwJpegStreamFallback {
    QW_JPEG_STREAM_FALLBACK_NONE = 0,
    QW_JPEG_STREAM_FALLBACK_UNSUPPORTED_PRECISION = 1,
    QW_JPEG_STREAM_FALLBACK_UNSUPPORTED_CODING = 2,
    QW_JPEG_STREAM_FALLBACK_UNSUPPORTED_COMPONENTS = 3,
    QW_JPEG_STREAM_FALLBACK_UNSUPPORTED_MARKER = 4,
    QW_JPEG_STREAM_FALLBACK_UNSUPPORTED_SAMPLING = 5
} QwJpegStreamFallback;

typedef enum QwJpegStreamColor {
    QW_JPEG_STREAM_COLOR_UNKNOWN = 0,
    QW_JPEG_STREAM_COLOR_GRAY = 1,
    QW_JPEG_STREAM_COLOR_YCBCR = 2,
    QW_JPEG_STREAM_COLOR_RGB = 3,
    QW_JPEG_STREAM_COLOR_CMYK = 4,
    QW_JPEG_STREAM_COLOR_YCCK = 5
} QwJpegStreamColor;

#define QW_JPEG_STREAM_FLAG_SEQUENTIAL_SCAN (1u << 0)
#define QW_JPEG_STREAM_FLAG_SCALED          (1u << 1)
#define QW_JPEG_STREAM_FLAG_CHECKPOINT_RESUMED (1u << 2)
#define QW_JPEG_STREAM_FLAG_EARLY_STOP      (1u << 3)

#define QW_JPEG_STREAM_SESSION_FIXED_BYTES (UINT64_C(64) * 1024u)
#define QW_JPEG_STREAM_INDEX_LIMIT_BYTES   (UINT64_C(1) * 1024u * 1024u)

/*
 * Non-allocating header probe.  Reads only marker segments up to and
 * including the first SOS header (no entropy data).  Malformed headers return
 * FORMAT.  Structurally valid JPEG headers whose coding is not handled by the
 * stream path return OK with supported==0 and fallback set, so callers can
 * choose their bounded whole-buffer fallback without guessing from FORMAT.
 * working_bytes is the predicted per-call transient peak for the supplied
 * request (0 on overflow/unavailable); rows_scanned_estimate is the cold-start
 * worst-case number of source rows from row 0 through the requested bottom
 * (sampling 0/1: y+height, sampling 2: full height when any row maps).
 */
typedef struct QwJpegStreamProbe {
    size_t struct_size;
    uint32_t width, height;
    uint32_t components;
    uint32_t color;              /* QwJpegStreamColor */
    uint32_t progressive;        /* 0 or 1 */
    uint32_t restart_interval;   /* DRI value, 0 when absent */
    uint32_t max_h_samp, max_v_samp;
    uint32_t supported;
    uint32_t fallback;           /* QwJpegStreamFallback */
    uint32_t path;               /* QwJpegStreamPath */
    uint32_t sampling;
    uint32_t out_width, out_height;
    uint32_t reserved;
    uint64_t output_bytes;
    uint64_t working_bytes;
    uint64_t rows_scanned_estimate;
    uint64_t mcus_scanned_estimate;
    uint64_t session_fixed_bytes;
    uint64_t index_limit_bytes;
    uint64_t reserved64[2];
} QwJpegStreamProbe;

/*
 * Per-call statistics (this call only, never cumulative session totals):
 *   bytes_requested / bytes_read : sum of read_at callback requests / returns.
 *   source_rows_scanned : source rows covered by MCU rows actually entropy-
 *                         scanned by this call, from the first scanned MCU row
 *                         through the last requested/needed row (resume is
 *                         incremental); baseline early stop does not count
 *                         rows after the requested bottom.
 *   source_mcus_scanned : interleaved MCUs, or blocks for non-interleaved
 *                         scans, whose entropy was decoded by this call.
 *   source_blocks_decoded : 8x8 blocks entropy-decoded (before IDCT).
 *   source_pixels_scanned : source_rows_scanned * source width.
 *   output_pixels / output_bytes : mapped output pixels written (out_w*out_h
 *                         and *4 on success; includes transparent sampling-2
 *                         slots in output_bytes).
 *   working_bytes / peak_work_bytes : actual per-call transient allocation
 *                         peak tracked by this package (excludes caller
 *                         out_rgba and persistent session storage).
 *   index_bytes : resident session index bytes after this call (0 direct).
 *   index_limit_bytes / session_fixed_bytes : hard reservation values.
 *   resume_first_row : first source row of the MCU row resumed from (0 if
 *                         cold); resumed : 1 when a checkpoint was used;
 *                         checkpoints : resident session row checkpoints.
 */
typedef struct QwJpegStreamStats {
    size_t struct_size;
    uint32_t flags;
    uint32_t sampling;
    uint32_t source_width, source_height;
    uint32_t out_width, out_height;
    uint32_t path;
    uint32_t fallback;
    uint32_t baseline;
    uint32_t progressive;
    uint32_t components;
    uint32_t color;
    uint32_t restart_interval;
    uint32_t resumed;
    uint32_t checkpoints;
    uint64_t bytes_requested, bytes_read;
    uint64_t source_rows_scanned;
    uint64_t source_pixels_scanned;
    uint64_t source_mcus_scanned;
    uint64_t source_blocks_decoded;
    uint64_t output_pixels, output_bytes;
    uint64_t working_bytes;
    uint64_t peak_work_bytes;
    uint64_t index_bytes;
    uint64_t index_limit_bytes;
    uint64_t session_fixed_bytes;
    uint64_t resume_first_row;
    uint64_t reserved64[2];
} QwJpegStreamStats;

/* Non-allocating probe / geometry helpers. */
QwStatus qwjpeg_stream_probe(const QwJpegStreamOptions *options,
                             QwJpegStreamProbe *out_probe);
uint64_t qwjpeg_stream_session_fixed_bytes(void);
uint64_t qwjpeg_stream_index_limit_bytes(void);
/* Conservative geometry-only transient estimate; probe is authoritative for
 * a specific request because it also knows progressive/table/row geometry.
 * Returns 0 for invalid or overflowing geometry. */
uint64_t qwjpeg_stream_working_bytes(uint32_t width, uint32_t height,
                                     uint32_t out_width, uint32_t out_height);

/* One-shot region decode (no persistent session). */
QwStatus qwjpeg_decode_region_stream(const QwJpegStreamOptions *options,
                                     uint8_t *out_rgba, size_t out_size,
                                     QwJpegStreamStats *out_stats);

/*
 * Persistent stream session.  It stores the parsed source geometry, the
 * validated header table snapshot (re-parsed per call when tables may change),
 * a fixed read window, and a bounded index of baseline single-scan MCU-row
 * entropy checkpoints.  Reusing it across calls lets a later 1:1 baseline
 * tile resume at the nearest recorded row checkpoint (independently of DRI /
 * restart markers) instead of rescanning from MCU 0.  It never stores the
 * compressed stream, a decoded frame, or full-frame pixel buffers.
 *
 * Progressive sources have no partial coefficient carry-over between calls:
 * each call reads the scans needed for the stored target state, so hot tile
 * reuse for progressive is the caller/cache's responsibility.  The session
 * API itself is not thread-safe; serialise calls on one session.  A session
 * does not own the reader context; it must stay valid until close.  read_at,
 * user, cancel/cancel_user and total_size may be supplied per call; read_at,
 * user and total_size must match the session's source.
 *
 * Reservation formula for callers:
 *   session_fixed_bytes + index_limit_bytes + working_bytes + output_bytes.
 * max_working_bytes is checked against the per-call working peak before the
 * first allocation; max_output_bytes against the output bytes before writing.
 */
typedef struct QwJpegStreamSession QwJpegStreamSession;

QwStatus qwjpeg_stream_session_create(const QwJpegStreamOptions *options,
                                      QwJpegStreamSession **out_session);
void qwjpeg_stream_session_close(QwJpegStreamSession *session);
QwStatus qwjpeg_stream_session_decode(QwJpegStreamSession *session,
                                      const QwJpegStreamOptions *options,
                                      uint8_t *out_rgba, size_t out_size,
                                      QwJpegStreamStats *out_stats);
uint64_t qwjpeg_stream_session_index_bytes(const QwJpegStreamSession *session);

/*
 * Request-specific plan from a session's cached header facts.  This performs
 * NO read_at calls and allocates nothing: it is the zero-read alternative to
 * qwjpeg_stream_probe() after qwjpeg_stream_session_create().  The output has
 * the same fields/semantics as QwJpegStreamProbe (supported, fallback, path,
 * output bytes, working bytes and scan estimates); request fields (window,
 * sampling, scale, caps, output dims) are read from `options`.  options must
 * have a valid struct_size/flags/reserved; its reader fields are ignored and
 * need not be supplied.  The session header snapshot is refreshed from the
 * parsed source on the next session decode (the session is not thread-safe).
 */
QwStatus qwjpeg_stream_session_plan(const QwJpegStreamSession *session,
                                    const QwJpegStreamOptions *options,
                                    QwJpegStreamProbe *out_probe);

#ifdef __cplusplus
}
#endif

#endif /* QUIREWISE_JPEG_H */
