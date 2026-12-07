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
| Progressive (SOF2) | no — returns 0 |
| Arithmetic coding | no — returns 0 |
| 12-bit samples, lossless JPEG | no — returns 0 |
| Encoder | not provided |

Unsupported or malformed streams return `0` instead of a partially decoded
image; the caller never receives a buffer on failure.

## API

```c
#include "quirewise/jpeg/jpeg.h"

uint8_t *pixels = NULL;
uint32_t width = 0, height = 0;
if (!qwjpeg_decode_rgb8(data, size, &pixels, &width, &height)) {
    /* unsupported or malformed */
}
/* pixels is width * height * 3 bytes, row-major */
qwjpeg_free(pixels);
```

The ABI is versioned through `QUIREWISE_JPEG_ABI_VERSION` /
`qwjpeg_abi_version()`.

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
jpegdecode --version
```

Exit codes: `0` ok, `2` usage, `4` format, `5` io, `6` resource.

## Tests

| Suite | What it proves |
|---|---|
| `quirewise_jpeg_test` | the four embedded reference frames (YCbCr 4:2:0 colour, grayscale, 4:1:1, baseline) decode to their expected RGB bytes; malformed input is rejected |
| `quirewise_jpeg_fuzz_smoke` | every truncation point and random byte mutations never crash, never return a buffer on failure and never leak |
| `quirewise_jpeg_tool` | the CLI decodes the reference fixtures to byte-identical PPM and rejects garbage with exit 4 |

## Related

The PDF provider uses this decoder for `DCTDecode` images; the image provider
has its own internal JPEG path for historical reasons.

## Licence

MIT. See [LICENSE](LICENSE) and [SECURITY.md](SECURITY.md).

Part of the Quirewise codec family.
