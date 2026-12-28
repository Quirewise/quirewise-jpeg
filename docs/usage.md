# Using quirewise-jpeg

## Add it to a CMake project

```cmake
find_package(QuirewiseJpeg 0.9 CONFIG REQUIRED)
target_link_libraries(my_tool PRIVATE Quirewise::Jpeg)
```

Or as a subdirectory:

```cmake
add_subdirectory(third_party/quirewise-jpeg)
target_link_libraries(my_tool PRIVATE Quirewise::Jpeg)
```

## Decode a JPEG

```c
#include "quirewise/jpeg/jpeg.h"

int decode(const unsigned char *data, size_t size)
{
    uint8_t *pixels = NULL;
    uint32_t width = 0, height = 0;

    if (qwjpeg_decode_rgb8(data, size, &pixels, &width, &height) !=
        QW_STATUS_OK) {
        return 0;               /* unsupported or malformed */
    }
    /* pixels: width * height * 3 bytes, row-major, no padding */
    qwjpeg_free(pixels);
    return 1;
}
```

## Reduced-scale decode

When an image will be displayed smaller than its native resolution, decode it at
the size you need instead of decoding full size and shrinking afterwards:

```c
uint8_t *pixels = NULL;
uint32_t width = 0, height = 0;

/* denominator: 1, 2, 4 or 8. Output is ceil(w / d) x ceil(h / d). */
if (qwjpeg_decode_rgb8_scaled(data, size, 2, &pixels, &width, &height) !=
    QW_STATUS_OK) {
    return 0;
}
qwjpeg_free(pixels);
```

The reduction happens inside the decoder, not afterwards: the IDCT renders 8x8,
4x4, 2x2 or 1x1 samples per block, the component planes and the output buffer are
allocated at the reduced size, and chroma upsampling runs in the reduced domain.
Entropy decoding is unchanged, so progressive multi-scan and restart-marker
streams decode normally. Each component is reduced by the factor that lines it
up with the output grid, so subsampled chroma keeps more resolution than luma.

A denominator of 1 is byte-identical to `qwjpeg_decode_rgb8`. Any other value
returns `QW_STATUS_ERR_INVALID_ARGUMENT`; stream errors are reported exactly like
the full-size entry points (`QW_STATUS_ERR_FORMAT`). Ownership, channel layout
and the free function are the same for both APIs. `qwjpeg_decode_image_scaled`
is the same operation returning a `QwJpegImage` (one channel for grayscale).

## Streaming, ROI and large images (additive API)

`qwjpeg_decode_region_stream` and the session API read the source through
`read_at(user, offset, dst, size, &got)` and never require the complete
compressed stream in memory. The ABI stays 2: only new declarations and enum
values were appended.

```c
QwJpegStreamOptions o = {0};
o.struct_size = sizeof(o);
o.read_at = my_read_at; o.user = my_reader; o.total_size = file_size;
o.x = 1000; o.y = 800; o.width = 256; o.height = 256; /* stored pixels */
o.cancel = my_cancel; o.cancel_user = my_reader;      /* optional */

QwJpegStreamProbe p;
QwStatus s = qwjpeg_stream_probe(&o, &p);  /* header only, no entropy read */
uint8_t *rgba = malloc(256 * 256 * 4);
QwJpegStreamStats st;
s = qwjpeg_decode_region_stream(&o, rgba, 256 * 256 * 4, &st);
```

- **Output**: tight, top-down, straight RGBA8 (`width*height*4` bytes, no
  padding). JPEG alpha is always 255; transparent black (`0,0,0,0`) appears
  only where sampling 2 maps outside the scaled image. Grayscale is expanded
  to RGB. YCbCr uses the same chroma upsampling and libjpeg-compatible
  fixed-point colour conversion as the full decoder (2x chroma triangle
  filter, nearest for other ratios). EXIF orientation is not applied and an
  embedded preview is never selected; callers must apply orientation policy
  themselves.
- **Sampling**: `0`/`1` is nearest-neighbour on the source window. For output
  `(ox,oy)`: `sx = x + floor((2*ox+1)*width/(2*out_w))`, same for y, clamped.
  `out_width/out_height == 0` selects the window size. The window must be
  inside the source. Sampling `2` is the full-image rational scale used by the
  PNG stream API: `x=y=0`, `scale_num/scale_den` nonzero,
  `scaled_w=round(src_w*scale_num/scale_den)`, `scaled_h` likewise. For a
  valid scaled coordinate, `sx=floor((2*scaled_x+1)*src_w/(2*scaled_w))` and
  `sy=floor((2*scaled_y+1)*src_h/(2*scaled_h))`, clamped to the source;
  coordinates outside the scaled image remain transparent black. Using the
  rounded scaled content size (not the unreduced scale ratio) is the canonical
  M7 v2 integer formula and matches the PNG stream mapping; it is observable
  when `src*scale_num/scale_den` is non-integral.
- **Budget**: `max_output_bytes` is checked against `out_w*out_h*4` before any
  output write; `out_size` must equal that byte count. `max_working_bytes`
  is checked against the per-call transient peak before the first allocation
  (0 means no extra cap). Refusals are `QW_STATUS_ERR_RESOURCE_LIMIT`; on
  refusal `stats.working_bytes` reports the required peak and the caller's
  output buffer is not written. Budget accounting includes coefficients,
  masks, maps, bands and accumulators, but not the caller's output buffer or
  persistent session storage. The reservation formula is
  `session_fixed_bytes + index_limit_bytes + working_bytes + output_bytes`.
- **Cancellation**: the optional cancel callback is polled during header
  reads, every read chunk, entropy/MCU/block loops, IDCT and sampling loops.
  A nonzero return yields `QW_STATUS_ERR_CANCELLED`. Output after any error is
  unspecified and must not be published; the next request has no stale state.
- **Fault mapping**: a read callback returning OK with `got < size` while
  `offset+size <= total_size` is `QW_STATUS_ERR_IO`. A JPEG truncated before
  its declared structures/EOI is `QW_STATUS_ERR_FORMAT`. Bad/oversubscribed
  Huffman tables, bad lengths and malformed entropy are FORMAT. Invalid
  options, out-of-bounds windows and wrong `out_size` are INVALID_ARGUMENT.
- **Fallback**: the stream/ROI path supports 8-bit baseline (SOF0) and
  progressive (SOF2) Huffman sources with 1 or 3 components (grayscale,
  YCbCr, RGB-direct), all 1..4 sampling factors and restart intervals. Four
  components (CMYK/YCCK), 12-bit, arithmetic, lossless and unknown SOF codings
  return `QW_STATUS_ERR_UNSUPPORTED` with `probe.fallback`/`stats.fallback`:
  `UNSUPPORTED_PRECISION=1`, `UNSUPPORTED_CODING=2`,
  `UNSUPPORTED_COMPONENTS=3`, `UNSUPPORTED_MARKER=4`,
  `UNSUPPORTED_SAMPLING=5`. `probe`/`session_plan` still return OK with
  `supported=0` and dimensions populated for structurally valid unsupported
  headers. Continue to use the bounded whole-buffer API for those sources.

### Paths, memory and statistics

`QwJpegStreamStats.path` reports what ran: `SEQUENTIAL_SCAN=1` (baseline:
entropy decoded MCU row by MCU row; only that row's coefficients and target
column band planes are retained), `PROGRESSIVE_COEFF=2` (progressive small
target: only target-block coefficients, plus one non-zero mask set per frame
block because refinement bits must be consumed for every block),
`PROGRESSIVE_ACCUMULATE=3` (progressive large window/overview: no frame
coefficients; component-sample float accumulators sized by output pixels and
upsampling support), `BASELINE_COEFF=4` (baseline non-interleaved/multi-scan:
target-block coefficients). `stats.working_bytes` is the actual transient
allocation peak for the call.

Sequential baseline reads the compressed prefix needed for the requested
bottom row (plus at most the read-cache tail). Full-height scans therefore
have read amplification at most about 1 + cache/file-size (1.05x for large
streams), and a request that only needs the top reads less. Progressive scans
must read every scan needed for target coefficients/accumulation; a small ROI
still walks all scans in order, while a large overview retains only
output-sized state. `source_rows_scanned`, `source_mcus_scanned`,
`source_blocks_decoded`, `source_pixels_scanned`, `bytes_requested/read`,
`output_pixels/bytes`, `working_bytes/peak_work_bytes`, `index_bytes` and
`resume_first_row` describe each call only (never cumulative session totals).

Example measured on the M7 corpus (Windows x64, Release, MinGW GCC 15.2):
108MP baseline 12000x9000 overview to 1920x1080 via sampling 2 used
900,000 bytes working, read the 683,423-byte stream once and took ~0.14 s;
the 108MP progressive overview retained 115,197,600 bytes working (clamped
chroma sample slots included), read the 699,193-byte stream once and took
about 1.6 s. A 108MP progressive 1:1 256x256 crop used about 20.6 MB working.

### Persistent session and zero-read planning

```c
QwJpegStreamSession *sess = NULL;
qwjpeg_stream_session_create(&o, &sess);   /* parses header once */
QwJpegStreamProbe p2;
qwjpeg_stream_session_plan(sess, &roi_options, &p2); /* NO read_at calls */
qwjpeg_stream_session_decode(sess, &roi_options, dst, bytes, &st);
qwjpeg_stream_session_close(sess);
```

`qwjpeg_stream_session_plan` computes the request-specific supported/fallback,
path, output bytes and working estimate solely from header facts cached at
session creation; it performs no reads and no allocation. Use it for planning
after `session_create` (e.g. an image viewport estimator). A session is not
thread-safe. Its baseline single-scan MCU-row checkpoints let a later ROI call
resume at the nearest recorded row independently of DRI/restart markers and
report `CHECKPOINT_RESUMED`, `resumed`, `resume_first_row` and
`checkpoints`; the index is a fixed bounded array (`index_limit_bytes`).
Progressive calls do not carry coefficients between calls: each call reads its
needed scans and stores target/output state only for that call. Hot reuse for
progressive tiles is the caller/cache's responsibility. If the source
signature (geometry/scan offset) changes between calls, cached checkpoints are
discarded and the header snapshot is refreshed.

### Quality policy

The M7 T-JPEG threshold is max absolute channel difference <= 4 against the
frozen Pillow/libjpeg-turbo reference. The full and stream decoders share the
same double-precision IDCT, libjpeg-turbo fixed-point YCbCr conversion and
edge-clamped chroma upsampling; stream/ROI coefficient output is byte-exact
with the whole-buffer decoder and the output-accumulator path rounds each
component sample before upsampling. Known stream limitations: no EXIF
orientation/colour management, no embedded preview, no 4-component/12-bit/
arithmetic/lossless stream path. Progressive quantization tables are expected
to be defined before the first scan (as produced by common encoders); the
stream path does not support mid-scan DQT redefinition.

## Errors and threads

The decoder returns `QW_STATUS_OK` (0) on success and a negative `QwStatus` on
failure, with no error object and no global state, so independent buffers can be
decoded concurrently. Treat `QW_STATUS_ERR_FORMAT` as "reject this stream" and
`QW_STATUS_ERR_INVALID_ARGUMENT` as a caller bug.

The stream decoder has no global state either, but a `QwJpegStreamSession` is
caller-owned mutable state and must be serialised. Reader callbacks may be
invoked from the calling thread only.

On failure nothing is allocated for the caller; `*out_pixels` is set to NULL (and
a `QwJpegImage` output is reset to empty).

## Memory

- The caller receives exactly one allocation: the RGB24 frame (or the
  single-channel buffer for a grayscale `QwJpegImage`).
- `qwjpeg_free(NULL)` is a no-op, so the failure path can be a single cleanup.
- Coefficients are kept at full size because progressive scans refine them
  across scans; for large reductions the coefficient array dominates the decode
  peak while the output buffer shrinks quadratically.
- The decoder uses the stack for Huffman tables and a small block buffer; there
  is no hidden global scratch.
- For the stream API the per-call working set is bounded by the reported
  `working_bytes` and is checked before allocation. Baseline row streaming and
  progressive target/output paths never allocate a full-frame pixel plane; the
  progressive target path also avoids full-frame coefficients. Refinement
  correctness requires one 64-bit non-zero mask (and a sign mask on the
  accumulator path) per frame block; for a 108MP 4:2:0 progressive frame that
  is about 40 MB before output-sized accumulators, which is reported in
  `working_bytes`.

## Measuring decode cost

`jpegbench` (built with `QUIREWISE_JPEG_BUILD_TOOL`) reports median decode time
and the decoder's allocation sizes per denominator:

```sh
jpegbench --write large.jpg              # deterministic 3000x2000 fixture
jpegbench --input large.jpg --repeat 9   # timings and allocation sizes
jpegbench --input large.jpg --denom 8    # one process for a valid peak memory
```

Peak process memory is a high-water mark, so measure each denominator in its own
process. The fixture is generated deterministically and the tool accepts any
baseline or progressive JPEG with `--input`.

## Related codecs

- `quirewise-jbig2` — ITU-T T.88 bilevel
- `quirewise-ccitt` — ITU-T T.4/T.6 fax
- The Quirewise image provider still has its own internal JPEG path for
  historical reasons; this package is the one meant for embedding.
