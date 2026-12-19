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

## Errors and threads

The decoder returns `QW_STATUS_OK` (0) on success and a negative `QwStatus` on
failure, with no error object and no global state, so independent buffers can be
decoded concurrently. Treat `QW_STATUS_ERR_FORMAT` as "reject this stream" and
`QW_STATUS_ERR_INVALID_ARGUMENT` as a caller bug.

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
