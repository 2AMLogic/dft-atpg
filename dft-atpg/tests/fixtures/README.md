# Fixtures of the integration tests

Each file is the compared output of the crate, byte for byte, so none of
them carries a provenance line of its own. The record is here instead.

## `stuck_at_and_launch_on_capture.stil`

Provenance: original construction. The STIL that `Stil::new` writes for the
four tests `weave_tests` in `tests/stil.rs` builds for `weave` stitched with
two chains: two single captures and two launches on capture, and no launch on
shift. Captured on the build base of #118, at commit
`249f2d407ea76dd48bbc21344229af9f41367561`, by writing the `stil()` of that
batch to a file from a throwaway copy of `tests/stil.rs`, which was then
removed. Its SHA-256 is
`f440d36c74826873cd8e154e865783d3684084eaed963821ccc6e0c8ffbb9804`.

The test `stuck_at_and_launch_on_capture_patterns_keep_their_bytes` holds
the writer to it. To recapture the baseline at a commit, write
`Stil::new(&stitched, weave_tests(&design, &stitched))?.stil()` for that
commit's `weave_tests` to this file, and update the commit, the hash and
this record.
