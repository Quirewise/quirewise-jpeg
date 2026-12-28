# Changelog

All notable changes to this project are documented here. The format follows
Keep a Changelog and the project adheres to Semantic Versioning.

## [Unreleased]

### Added

- Positional-reader streaming / ROI JPEG API (M7, additive ABI 2):
  `QwJpegStreamOptions`, `QwJpegStreamProbe`, `QwJpegStreamStats`,
  `qwjpeg_stream_probe`, `qwjpeg_stream_working_bytes`,
  `qwjpeg_decode_region_stream`, `QwJpegStreamSession`,
  `qwjpeg_stream_session_create/close/decode/index_bytes` and the zero-read
  `qwjpeg_stream_session_plan`. Baseline is decoded one MCU/block row at a
  time; progressive small ROIs keep only target coefficients plus frame-block
  refinement masks; progressive large windows/overviews accumulate
  output-sized clamped component samples without a full-frame coefficient or
  pixel plane. Includes nearest-window and rational full-image sampling,
  tight straight RGBA8, budgets checked before allocation/write, cancellation
  through scan/IDCT/sampling loops, detailed read/scan/working statistics,
  baseline MCU-row checkpoint resume and session-only planning.
- `jpegstream` positional-reader probe tool, `quirewise_jpeg_stream_test`
  unit/fault suite and `docs/capabilities.md`.
- T-JPEG quality fixes: libjpeg-compatible fixed-point YCbCr->RGB conversion
  with symmetric rounding for negative chroma terms, and clamping full-size
  vertical chroma upsampling to real component rows instead of block padding.
- Reduced-scale decode: `qwjpeg_decode_image_scaled` and
  `qwjpeg_decode_rgb8_scaled` take a caller-chosen denominator of 1, 2, 4 or 8
  and render only the samples the reduced image needs (8x8/4x4/2x2/1x1 IDCT per
  block, reduced component planes and output buffer, upsampling in the reduced
  domain). Output is `ceil(width / d) x ceil(height / d)` and odd edges keep the
  clipped box average. Denominator 1 is byte-identical to the full-size path;
  the ABI version stays 2 because the change is additive.
- `jpegbench` tool: median decode time and decoder allocation sizes per
  denominator, with one process per denominator for peak memory.
- `quirewise_jpeg_scaled_test`: reduced-scale suite with runtime-generated
  fixtures (1x1, odd sizes, grayscale, 4:2:0/4:2:2/4:4:0/4:1:1, CMYK/YCCK,
  progressive multi-scan, restart markers, fine text), comparing every scale
  against a box-averaged full-size decode with PSNR, border, edge and
  colour-cast thresholds.

### Fixed

- Sampling 2 source mapping now uses the rounded scaled content size
  (`floor((2*scaled+1)*src/(2*dst))` with `dst=round(src*num/den)`), matching
  the canonical M7 v2 fit references when `src*num/den` is non-integral
  (previously an off-by-one source row/column could occur at centre ties).
- JPEG quality on saturated colour edges / bottom edge: reviewer
  320x200 Q90 4:2:0 counterexample max difference reduced from 6 to 3;
  baseline/progressive corpus samples measured <= 3 (T-JPEG limit 4).
- Documentation: the header, README and usage guide no longer describe
  progressive JPEG as unsupported, describe the encoder that is present, and
  show the real `QwStatus` return convention instead of a 1/0 boolean.

## [0.9.0] - 2026-12-07

First release as a standalone repository; extracted from `quirewise-base`.

### Added

- Public C API in the `qwjpeg_` namespace: `qwjpeg_abi_version`,
  `qwjpeg_decode_rgb8`, `qwjpeg_free`.
- `jpegdecode` command line tool (JPEG to binary PPM).
- CMake package config (`find_package(QuirewiseJpeg)`) and install rules.
- Robustness suite that truncates every fixture at every byte offset and
  mutates it randomly, asserting no crash and no buffer on failure.
- Command line end-to-end test that compares against a reference PPM.
- Fixture provenance notes.

### Changed

- The public header now documents the actual coverage (grayscale, 4:4:4/4:2:2/
  4:2:0 and the uncommon sampling factors, CMYK/YCCK) and the explicit list of
  unsupported modes, instead of describing the decoder only as a PDF helper.
- The code compiles warning-free under `-Wall -Wextra -Wpedantic -Wshadow
  -Wstrict-prototypes -Wmissing-prototypes`.
