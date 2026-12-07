# Changelog

All notable changes to this project are documented here. The format follows
Keep a Changelog and the project adheres to Semantic Versioning.

## [Unreleased]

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
