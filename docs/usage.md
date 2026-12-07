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

    if (!qwjpeg_decode_rgb8(data, size, &pixels, &width, &height)) {
        return 0;               /* unsupported or malformed */
    }
    /* pixels: width * height * 3 bytes, row-major, no padding */
    qwjpeg_free(pixels);
    return 1;
}
```

## Errors and threads

The decoder returns `1` on success and `0` on failure, with no error object and
no global state, so independent buffers can be decoded concurrently. Treat `0`
as "reject this stream".

On failure `*out_pixels` is not set and nothing is allocated for the caller.

## Memory

- The caller receives exactly one allocation: the RGB24 frame.
- `qwjpeg_free(NULL)` is a no-op, so the failure path can be a single cleanup.
- The decoder uses the stack for Huffman tables and a small coefficient block
  buffer; there is no hidden global scratch.

## Related codecs

- `quirewise-jbig2` — ITU-T T.88 bilevel
- `quirewise-ccitt` — ITU-T T.4/T.6 fax
- The Quirewise image provider still has its own internal JPEG path for
  historical reasons; this package is the one meant for embedding.
