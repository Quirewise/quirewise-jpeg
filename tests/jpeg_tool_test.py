#!/usr/bin/env python3
"""End-to-end checks for the jpegdecode command line tool."""

from __future__ import annotations

import subprocess
import sys
import tempfile
from pathlib import Path

failures = 0


def check(condition: bool, message: str) -> None:
    global failures
    if not condition:
        print(f"FAIL: {message}", file=sys.stderr)
        failures += 1


def run(tool: Path, *args: str) -> subprocess.CompletedProcess[bytes]:
    return subprocess.run([str(tool), *args], capture_output=True, check=False)


def parse_p6(payload: bytes) -> tuple[int, int, bytes]:
    """Returns (width, height, raster) from a binary PPM."""
    tokens: list[bytes] = []
    index = 0
    while len(tokens) < 4 and index < len(payload):
        while index < len(payload) and payload[index : index + 1].isspace():
            index += 1
        if payload[index : index + 1] == b"#":
            while index < len(payload) and payload[index : index + 1] != b"\n":
                index += 1
            continue
        start = index
        while index < len(payload) and not payload[index : index + 1].isspace():
            index += 1
        tokens.append(payload[start:index])
    index += 1  # single whitespace byte before the raster
    if tokens[:1] != [b"P6"]:
        raise SystemExit("not a P6 PPM")
    return int(tokens[1]), int(tokens[2]), payload[index:]


def main() -> int:
    if len(sys.argv) != 3:
        print("usage: jpeg_tool_test.py <jpegdecode> <data-dir>", file=sys.stderr)
        return 2
    tool = Path(sys.argv[1])
    data_dir = Path(sys.argv[2])

    version = run(tool, "--version")
    check(version.returncode == 0, "version exits 0")
    check(b"jpegdecode" in version.stdout, "version mentions the tool name")
    check(run(tool).returncode == 2, "no arguments exit 2")

    with tempfile.TemporaryDirectory(prefix="jpeg-tool-") as temp:
        work = Path(temp)
        for name in ("red", "gray"):
            source = data_dir / f"{name}.jpg"
            if not source.is_file():
                check(False, f"fixture present: {name}")
                continue
            decoded = work / f"{name}.ppm"
            result = run(tool, str(source), str(decoded))
            check(result.returncode == 0, f"decode exits 0: {name}")
            if result.returncode != 0:
                continue
            width, height, raster = parse_p6(decoded.read_bytes())
            check(width > 0 and height > 0, f"decoded dimensions: {name}")
            check(
                len(raster) == width * height * 3,
                f"raster length matches the header: {name}",
            )

        expected = data_dir / "red.ppm"
        got = work / "red.ppm"
        if expected.is_file() and got.is_file():
            got_w, got_h, got_raster = parse_p6(got.read_bytes())
            exp_w, exp_h, exp_raster = parse_p6(expected.read_bytes())
            if got_w == exp_w and got_h == exp_h and len(got_raster) == len(exp_raster):
                max_diff = max(
                    (abs(a - b) for a, b in zip(got_raster, exp_raster)),
                    default=0,
                )
            else:
                max_diff = 256
            # JPEG is not bit-exact across decoders; the golden comes from
            # ImageMagick, so a one-code-point rounding difference is expected.
            check(
                max_diff <= 1,
                "decoded pixels match the reference PPM",
            )

        bogus = work / "bogus.jpg"
        bogus.write_bytes(b"not a jpeg stream")
        check(
            run(tool, str(bogus), str(work / "x.ppm")).returncode == 4,
            "malformed input exits 4",
        )

    if failures:
        print(f"{failures} jpeg tool check(s) failed", file=sys.stderr)
        return 1
    print("jpeg tool checks passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
