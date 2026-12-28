# quirewise-jpeg capabilities (M7)

This page is the public capability and compatibility statement for the M7
stream/region additions. The ABI constant remains `QUIREWISE_JPEG_ABI_VERSION
== 2`: all M7 symbols, options, statistics and enums are append-only additions,
so existing V1/V2 callers and the whole-buffer entry points are unchanged.

## Decode coverage

| Source | Whole-buffer API | Positional stream/ROI API |
|---|---|---|
| Baseline sequential SOF0, 8-bit Huffman, 1/3/4 components | yes (to RGB/gray) | yes for 1 or 3 components (gray, YCbCr, RGB-direct) |
| Progressive SOF2, 8-bit Huffman, multi-scan, successive refinement | yes | yes for 1 or 3 components |
| Sampling 1..4, 4:4:4/4:2:2/4:2:0/4:4:0/4:1:1/4:1:0 | yes | yes |
| Restart intervals (DRI/RSTn) | yes | yes (baseline and progressive) |
| Grayscale | yes | yes (`QW_JPEG_STREAM_COLOR_GRAY`, expanded to RGB RGBA output) |
| YCbCr -> RGB, 2x triangle chroma upsampling, RGB-direct/Adobe rules | yes | same rules as whole-buffer decoder |
| 4-component CMYK/YCCK | yes | no: `ERR_UNSUPPORTED`, fallback `UNSUPPORTED_COMPONENTS=3` |
| 12-bit / other precision | no | no: `ERR_UNSUPPORTED`, fallback `UNSUPPORTED_PRECISION=1` |
| Arithmetic coding / lossless / other SOF | no | no: `ERR_UNSUPPORTED`, fallback `UNSUPPORTED_CODING=2` |
| EXIF orientation | not applied | not applied (caller/Image policy; orientation metadata is not parsed) |
| Embedded preview/thumbnail | never used | never used; only the main SOF frame is decoded |

Whole-buffer CMYK/YCCK, 8-bit progressive/baseline and reduced-scale APIs keep
their previous behavior. Stream/ROI fallback is never silent: `probe` (and the
zero-read `session_plan`) report `supported=0` and a `QwJpegStreamFallback`;
decode returns `QW_STATUS_ERR_UNSUPPORTED` with the same `stats.fallback`.

## Request and output contract

- Reader: `read_at(user, offset, dst, size, &got)` plus exact `total_size`; no
  full-file handoff. Short read inside the declared source is `ERR_IO`; a
  source ending before JPEG structures/EOI is `ERR_FORMAT`.
- Sampling 0/1: nearest-neighbour in the source window, formula
  `x + floor((2*ox+1)*width/(2*out_w))` (same for y), clamped.
- Sampling 2: full-image rational scale with canonical integer source mapping
  `floor((2*scaled+1)*src/(2*dst))` where `dst=round(src*scale_num/scale_den)`
  (using the rounded content size, not the unreduced ratio), clamped;
  `origin_x/y` place the scaled image in the output; unmapped pixels are
  transparent black.
- Output: tight top-down straight RGBA8; alpha 255 on every mapped JPEG pixel;
  no padding, no EXIF transform. YCbCr/RGB conversion and edge handling match
  the whole-buffer decoder (libjpeg-compatible fixed-point conversion).
- Invalid arguments, out-of-source windows, wrong `out_size`, nonmatching
  session reader identity and flags/reserved violations: `ERR_INVALID_ARGUMENT`.
- `max_output_bytes`: checked before any output write.
- `max_working_bytes`: checked before the first allocation; 0 means no extra
  cap. Refusal returns `ERR_RESOURCE_LIMIT`, reports the required
  `working_bytes`, and leaves the caller's output buffer unwritten.
- Reservation formula: `session_fixed_bytes (65536) + index_limit_bytes
  (1048576) + working_bytes + output_bytes`. Session metadata lives in the
  fixed bytes; the checkpoint array is the reported `index_bytes`.

## Memory paths and read costs

| Path (`stats.path`) | Used for | Retained state | Read cost |
|---|---|---|---|
| `SEQUENTIAL_SCAN=1` | baseline interleaved 1/3-comp; baseline grayscale | one MCU/block row of coefficients, target-x band planes, small maps | compressed prefix through requested bottom row (plus cache tail); full height <= about 1.05x stream for large files |
| `PROGRESSIVE_COEFF=2` | progressive small target ROI | target-block `int16` coefficients + target planes + one 64-bit non-zero mask per frame block | all scans read once |
| `PROGRESSIVE_ACCUMULATE=3` | progressive large window/overview | per-output component sample slots (1 for luma/444; 2 for one-axis chroma; 4 for 2x2 chroma) + non-zero and sign masks per frame block | all scans read once |
| `BASELINE_COEFF=4` | baseline non-interleaved / multi-scan | target-block coefficients + masks when progressive rules apply | all scans read once |

No path allocates the compressed stream, a full-frame pixel buffer, or (for
baseline row streaming and progressive accumulation) a full-frame coefficient
plane. The progressive target path keeps only target coefficients plus
per-block refinement masks. The per-frame masks are required for correctness:
AC refinement scans consume bits for every non-zero coefficient in every block,
including blocks outside the target.

Illustrative measurements on the frozen M7 corpus (Windows x64, MinGW GCC 15.2,
Release):

| Sample/request | Path | Working peak | Read bytes | Time |
|---|---|---:|---:|---:|
| 108MP baseline 12000x9000, sampling 2 to 1920x1080 | SEQUENTIAL_SCAN | 900,000 B | 683,423 B (whole 683,589 B stream) | ~0.14 s |
| 108MP progressive 12000x9000, sampling 2 to 1920x1080 | PROGRESSIVE_ACCUMULATE | 115,197,600 B | 699,193 B (whole 699,359 B stream) | ~1.6 s |
| 108MP progressive, 256x256 1:1 center crop | PROGRESSIVE_COEFF | ~20.6 MB | 699,193 B | ~0.17 s |
| 6000x4000 baseline, 256x256 1:1 corner crop | SEQUENTIAL_SCAN | ~0.3 MB | stream prefix | early-stop capable |
| 6000x4000 progressive, 1920x1080 rational fit | PROGRESSIVE_ACCUMULATE | ~53.5 MB | 10,420,753 B | ~3 s |

The progressive overview uses 115.2 MB working at 128 MiB-class budgets; its
output is 8.29 MB and session fixed/index reservation is about 1.1 MB, so the
caller-visible total stays under 128 MiB for the 1920x1080 corpus viewport.
Baseline overviews use under 1 MB working for the same viewport.

## Cancellation, statistics and reuse

- Cancel callback is polled in header reads, every read chunk (<=4 KiB), each
  entropy/restart/scan loop, per MCU/block chunk, IDCT loops and output sampling
  loops. Returned status is `ERR_CANCELLED`; no partial output is published as
  successful. Next request is independent.
- Stats are per call: `bytes_requested`, `bytes_read`, `source_rows_scanned`,
  `source_mcus_scanned`, `source_blocks_decoded`, `source_pixels_scanned`,
  `output_pixels`, `output_bytes`, `working_bytes`, `peak_work_bytes`,
  `index_bytes`, `resume_first_row`, `checkpoints`, `path`, `fallback`,
  `flags`. `source_rows_scanned` is the rows covered by MCUs actually decoded
  by this call (incremental after resume).
- Session: stores header facts (for zero-read `session_plan`), a fixed
  read cache and a bounded baseline row-checkpoint array. Baseline single-scan
  calls resume from the nearest checkpoint row (`resumed=1`,
  `CHECKPOINT_RESUMED`, `resume_first_row`); restart markers are not required.
  Progressive calls are not partially resumable in the session; their scan
  stream is reread each call and hot tile reuse belongs to the caller/Image
  SDK cache. Sessions are not thread-safe; reader context must outlive them.
- `session_plan` performs zero `read_at` calls and no allocation; it returns the
  same supported/fallback/path/output/working estimates as `stream_probe`.
  If the source header signature changes, the next decode discards checkpoints
  and refreshes the cached header.

## Quality (T-JPEG)

Frozen acceptance is max absolute RGB channel difference <= 4 vs Pillow
(libjpeg-turbo) for 8-bit JPEG. The decoder uses the same double-precision
IDCT as the old API and now matches libjpeg's fixed-point YCbCr constants and
symmetric rounding, and clamps full-size vertical chroma edge reads to real
component rows rather than block-padding rows. Measured on the M7 JPEG corpus
(6000x4000 baseline/progressive, 420/422/444, orientation 1..8, independent
photos, 108MP baseline/progressive references): every measured sample is <= 3
via 1:1 crops and the frozen integer-formula rational fit references. The old
max=6 reviewer counterexample (`orient6.jpg`, 320x200 Q90 4:2:0) is max=3
after the fix. See the M7 evidence bundle for per-sample `max`, `mean`,
commands and hashes.

## Not provided by this package

- EXIF/XMP/ICC parsing, orientation transform or colour management.
- Embedded preview/thumbnail decoding.
- Stream/ROI support for 4-component CMYK/YCCK, 12-bit, arithmetic, lossless
  or hierarchical JPEG.
- Persistent cache or cross-call progressive coefficient state; use the
  Image SDK cache and a fresh call/session per tile.
- Mid-progressive-scan DQT redefinition (quantization tables are expected
  before the first SOS, as emitted by standard encoders).
