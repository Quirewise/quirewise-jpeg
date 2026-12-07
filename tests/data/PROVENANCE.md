# Test data provenance

Fixtures for `quirewise_jpeg_test`, `quirewise_jpeg_fuzz_smoke` and
`quirewise_jpeg_tool`. Test inputs only; nothing here is installed, exported or
shipped in the release packages.

## `jpeg/red.jpg`, `jpeg/red.ppm`

`red.jpg` is a minimal baseline JPEG of 8x8 red pixels. It was generated during
Quirewise development by encoding a flat red block with a standard baseline
encoder; the bytes are embedded verbatim in `tests/jpeg_test.c` (as
`red_jpeg[]`) and dumped here so the command line test has a file to read.
`red.ppm` is the expected decode (`P6`, 8x8, RGB24), generated from the same
8x8 reference pixels the unit test asserts (`red_rgb[]` in `tests/jpeg_test.c`).

## `jpeg/gray.jpg`

A minimal baseline grayscale JPEG (8x8). Its expected pixels are embedded in
`tests/jpeg_test.c` (`gray_rgb[]`); no separate `.ppm` is needed because the
unit test covers it directly.

No third-party imagery is used. The only third-party component involved is the
encoder that produced the two synthetic frames; no encoder code is vendored or
linked (this package is decode-only).
