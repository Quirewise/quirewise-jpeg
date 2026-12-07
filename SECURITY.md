# Security policy

## Supported versions

| Version | Supported |
|---|---|
| 0.9.x | yes |

## Reporting a vulnerability

Report suspected memory-safety or denial-of-service issues privately to the
maintainers (open a GitHub security advisory on this repository, or email the
address listed in the organisation profile). Please do not open a public issue
before a fix is available.

Include the smallest input that reproduces the problem, the build flags and the
platform. JPEG streams that trigger a crash, an out-of-bounds write or an
unbounded allocation are all in scope.

## Design notes

- The decoder works from a single input buffer and never reads past its end;
  every segment and table index is checked against the remaining length before
  it is used.
- The only allocation handed back to the caller is the RGB24 frame, sized from
  the frame header. Every failure path frees the planes, Huffman tables and the
  frame buffer it allocated.
- Anything the implementation cannot decode returns `0`; it never emits a
  partially decoded image as success.
- The fuzz smoke suite truncates the fixtures at every byte offset and mutates
  them randomly, asserting that no failure returns a buffer.
- The build links only the C standard library.
