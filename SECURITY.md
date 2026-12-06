# Security policy

## Reporting a vulnerability

Report it privately, through GitHub's
[private vulnerability reporting](https://github.com/hewers/drifters/security/advisories/new),
rather than in a public issue. Say which crate and version, and include the
input that shows it if there is one: a byte string, a sequence of samples, or a
file.

The report stays private while a fix is prepared. The fix is published as a new
version, with a GitHub security advisory and, where it applies, a
[RustSec](https://rustsec.org) advisory, crediting the reporter unless they
would rather not be named.

## Supported versions

Fixes go into the latest release. Before 1.0 that means the newest `0.x` line;
an older line gets a fix only if moving to the newest one would break its users.

## What counts

drifters runs inside navigation systems, and much of what it reads comes from
outside: protobuf messages, receiver output, RINEX files, sensor samples. These
are vulnerabilities:

- a panic, a hang, or work without bound on any input, valid or not;
- an engine that returns a position, velocity, attitude or covariance that is
  not finite, or that accepts invalid input without reporting it, or lets
  invalid input change its state;
- memory unsafety. Every published crate is `#![forbid(unsafe_code)]`, so this
  would come from a dependency or the compiler, and is still worth reporting
  here;
- a vulnerability in a dependency that reaches drifters' users.

The first two are the properties the fuzz targets in [`fuzz/`](fuzz/) check on
every engine, in every configuration. The first is also checked on the
aligner, the smoother, and every file reader, `drifters-gnss`'s RINEX reader
among them.

A filter that is less accurate than it should be on valid data is a bug, not a
vulnerability: open an issue.
