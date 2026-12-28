# Quirewise JPEG

A standalone **baseline JPEG decoder** in ISO C11, with **zero dependencies**
and a small C ABI.

Third codec extracted from the [Quirewise](https://github.com/Quirewise)
workspace, after `quirewise-jbig2` and `quirewise-ccitt`. It carries its own
build, test corpus, robustness suite, command line tool and release pipeline.

## Why it exists

JPEG is the one format every document pipeline needs and almost no pipeline
wants to link a full imaging stack for. This is ~20 KB of C11 that decodes to
RGB24 with no libjpeg, no libjpeg-turbo and nothing else to audit or upgrade.

## Scope

| Feature | Status |
|---|---|
| Baseline sequential, 8-bit (SOF0/SOF1), Huffman | yes |
| Grayscale | yes |
| YCbCr 4:4:4, 4:2:2, 4:2:0 | yes |
| 4:4:0, 4:1:1, 4:1:0 sampling factors | yes |
| CMYK / YCCK (Adobe APP14) | yes |
| Output | tightly packed RGB24, row-major, no padding |
| Progressive (SOF2), multi-scan | yes |
| Arithmetic coding | no — returns 0 |
| 12-bit samples, lossless JPEG | no — returns 0 |
| Reduced-scale decode (1/2, 1/4, 1/8) | yes |
| Encoder | baseline 4:4:4 YCbCr, quality 85 |
| Positional-reader stream/region decode (`read_at`, ROI, scaling) | yes, additive ABI 2 |
| Stream/ROI native formats | baseline/progressive 8-bit Huffman, gray or YCbCr/RGB-direct (1 or 3 components) |
| Stream/ROI fallback | 4-component CMYK/YCCK, 12-bit, arithmetic, lossless return `ERR_UNSUPPORTED` + `QwJpegStreamFallback` |

Unsupported or malformed streams return `QW_STATUS_ERR_FORMAT` instead of a
partially decoded image; the caller never receives a buffer on failure.

## API

```c
#include "quirewise/jpeg/jpeg.h"

uint8_t *pixels = NULL;
uint32_t width = 0, height = 0;
if (qwjpeg_decode_rgb8(data, size, &pixels, &width, &height) != QW_STATUS_OK) {
    /* unsupported or malformed */
}
/* pixels is width * height * 3 bytes, row-major */
qwjpeg_free(pixels);

/* Or decode at 1/2, 1/4 or 1/8 size while decoding, not afterwards: */
qwjpeg_decode_rgb8_scaled(data, size, 4, &pixels, &width, &height);
```

The ABI is versioned through `QUIREWISE_JPEG_ABI_VERSION` /
`qwjpeg_abi_version()`.

## Streaming, region and large-image API

The M7 additive API decodes a stored JPEG through a positional reader without
loading the compressed file or allocating a full-frame pixel plane:

```c
QwJpegStreamOptions o = { .struct_size = sizeof(o) };
o.read_at = my_read_at;          /* callback, no full-file handoff */
o.user = my_reader; o.total_size = file_size;
o.width = 6000; o.height = 4000; /* source window */
/* optional: o.cancel, max_working_bytes, max_output_bytes, sampling=2 ... */

QwJpegStreamProbe probe;
qwjpeg_stream_probe(&o, &probe); /* header only, no entropy scan */
QwJpegStreamStats st;
uint8_t rgba[256 * 256 * 4];
o.x = 1000; o.y = 800; o.width = 256; o.height = 256;
qwjpeg_decode_region_stream(&o, rgba, sizeof(rgba), &st);
```

Output is tight top-down straight RGBA8 (`alpha=255`; sampling 2 leaves
out-of-viewport pixels `0,0,0,0`). Sampling 0/1 is nearest-neighbour on a source
window; sampling 2 is the full-image rational scale shared with the Quirewise
PNG stream API. Baseline decodes one MCU/block row at a time; progressive keeps
only target-block coefficients (small ROI) or output-sized component
accumulators (large window/overview), plus per-block refinement masks. A
session caches header facts for a zero-read `qwjpeg_stream_session_plan()` and
baseline MCU-row checkpoints for resumable ROI calls. The stream API does not
apply EXIF orientation and never selects an embedded preview. CMYK/YCCK,
12-bit, arithmetic and lossless sources return `QW_STATUS_ERR_UNSUPPORTED`
with a fallback code; use the whole-buffer decoder for those bounded cases.

See [docs/usage.md](docs/usage.md) for the contract and
[docs/capabilities.md](docs/capabilities.md) for the per-format/memory matrix.

## Build

```sh
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

No dependency needs to be fetched, installed or linked.

## Command line tool

```sh
jpegdecode photo.jpg photo.ppm    # binary PPM (P6)
jpegstream in.jpg out.rgba --x 0 --y 0 --w 256 --h 256 --sampling 1
jpegdecode --version
```

Exit codes: `0` ok, `2` usage, `4` format, `5` io, `6` resource.

## Tests

| Suite | What it proves |
|---|---|
| `quirewise_jpeg_test` | the four embedded reference frames (YCbCr 4:2:0 colour, grayscale, 4:1:1, baseline) decode to their expected RGB bytes; malformed input is rejected |
| `quirewise_jpeg_fuzz_smoke` | every truncation point and random byte mutations never crash, never return a buffer on failure and never leak |
| `quirewise_jpeg_tool` | the CLI decodes the reference fixtures to byte-identical PPM and rejects garbage with exit 4 |
| `quirewise_jpeg_scaled_test` | reduced-scale decode on runtime-generated fixtures (1x1, odd sizes, grayscale, 4:2:0/4:2:2/4:4:0/4:1:1, CMYK/YCCK, progressive multi-scan, restart markers, fine text): denominator 1 is byte-identical to the full path and each scale is compared against a box-averaged full decode by PSNR, border, edge and colour-cast metrics |
| `quirewise_jpeg_stream_test` | positional stream/ROI: full/crop/nearest/rational mappings, gray and 4:4:4/4:2:2/4:2:0, baseline restart, progressive coefficient and forced accumulator paths, zero-read `session_plan`, checkpoint resume without DRI, budget refusal before decode, short-read/truncation/bad-Huffman/cancel/overflow faults and the CMYK fallback |

## Related

The PDF provider uses this decoder for `DCTDecode` images; the image provider
has its own internal JPEG path for historical reasons.

## Licence

Apache-2.0. See [LICENSE](LICENSE) and [SECURITY.md](SECURITY.md).

Part of the Quirewise codec family.
