# Releasing to crates.io

## Publish order

Dependency order, and it matters: `cargo publish` resolves dependencies from the
registry, so a crate cannot be published before the crates it depends on.

```text
1. drifters-core        no internal dependencies
2. drifters-eskf        depends on core
3. drifters-gnss        depends on core
4. drifters-eqf         depends on core
5. drifters-proto       depends on core, and eskf and eqf behind features
6. drifters-interop     depends on core
```

`drifters-cli`, `xtask`, and the consumer example are `publish = false`:

- **drifters-cli** — a replay and validation tool, not a library. Its binary is
  called `drifters`, which is unrelated to the (taken) crate name.
- **xtask** — repository automation.
- **drifters-consumer-example** — the runnable quick start for both engines.

## Names

Confirm each crate's name is free on crates.io before its first publish.

The bare name **`drifters` is taken** by an unrelated config-synchronisation
tool, so there is no umbrella facade crate. Nothing depends on having one.

## Before tagging

```bash
cargo fmt --all --check
cargo clippy --workspace --all-targets
cargo test --workspace --release
cargo test -p drifters-proto --features eskf,eqf
cargo test -p drifters-eskf -p drifters-proto --features reduced-state
cargo test -p drifters-eskf -p drifters-cli --features f32-covariance
cargo deny check
cargo package --list -p <crate>          # confirm nothing unexpected ships
CARGO_TARGET_DIR="$(mktemp -d)" cargo publish --locked --dry-run --workspace
cargo xtask measure                      # refresh the README's measured tables
```

CI's `publish` job runs the same dry-run on every push and pull request, so it
should already be passing. `cargo xtask measure` needs `qemu-system-arm` on `PATH`
(`scripts/install-qemu.sh`) and the KF-GINS dataset (`scripts/fetch-kf-gins.sh`),
and takes a few minutes; see [testing.md](testing.md#instructions-retired).

The workspace dry-run verifies each dependent crate against a temporary local
registry holding the ones before it, so nothing has to be published first.
Use a fresh target directory for each rehearsal: Cargo 1.100 can otherwise
reuse a cached `0.1.0` from an earlier dry-run of that same staging registry,
even after its source has changed. The temporary target can be removed afterwards. A dry-run of one dependent crate alone, with
`-p`, still fails with *"no matching package named drifters-core found"* until
its dependency is on the registry: the workspace dependency declarations carry
both `version` and `path`, and cargo strips the path at publish time.

## Publishing

Bump `version` in the root `Cargo.toml`, move the changelog's `[Unreleased]`
entries under the new version, and merge that into `main` through a pull
request. Once CI has passed on the commit that lands on `main`, tag it and push
the tag:

```bash
git tag -a v0.2.0 -m "drifters 0.2.0"
git push origin v0.2.0
```

The tag starts [`release.yml`](../.github/workflows/release.yml), which:

1. checks that the tag is `v` followed by the workspace version;
2. checks that CI passed on the tagged commit, since it runs no tests of its
   own; if the tag went up before CI finished, re-run the job once CI is green;
3. leaves out any crate already on crates.io at that version, so a re-run
   after a publish that stopped partway finishes the job instead of failing;
4. gets a crates.io publish token through trusted publishing;
5. runs `cargo publish --workspace --locked`, which publishes in dependency
   order, and
6. in a second job, makes the tag a GitHub release whose notes are the
   changelog's section for the version, with its relative links pointed at the
   files at that tag.

The first check also stops a tag whose version has no section in
[`CHANGELOG.md`](../CHANGELOG.md), so nothing is published without its notes.

No crates.io token is stored in the repository or its secrets. GitHub signs a
token naming the repository, workflow and environment of the run; crates.io
checks it against each crate's trusted publisher and returns a publish token
that lasts 30 minutes, which the auth action revokes when the job ends. The job
that can mint that token has no write access to the repository; the release job
has write access and no token. Both pin their actions to commits rather than
tags, and [Dependabot](../.github/dependabot.yml) moves the pins weekly.

The tag is also what `cargo semver-checks` compares against. CI runs it on
every push and pull request against the most recent tag.

### The `main` branch

A ruleset on `main` makes every change arrive through a pull request, and
holds each one until:

- a code owner has approved it, and [`CODEOWNERS`](../.github/CODEOWNERS)
  names only the maintainer;
- the `CI passed` check has succeeded. That job waits on every other job in
  `ci.yml` except the optional nightly one, and fails if any of them did not
  succeed or if a job has been added without being added to its `needs`.

Nobody can push to `main` directly, force-push it or delete it. GitHub does not
let anyone approve their own pull request, so the repository admin role may
bypass the approval and the check, but only when merging a pull request: the
maintainer's own changes still go through one, and the bypass is recorded on
it. Release tags are not covered by the ruleset; the `release` environment's
`v*` rule and the CI check in `release.yml` guard those.

### Trusted publishers

Each of the six crates has one trusted publisher, under Settings → Trusted
Publishing on its crates.io page:

| field | value |
|---|---|
| repository owner | `hewers` |
| repository name | `drifters` |
| workflow filename | `release.yml` |
| environment | `release` |

The `release` environment, in the GitHub repository's settings, accepts
deployments from `v*` tags only. Adding required reviewers there makes every
publish wait for an approval. Renaming the workflow or the environment stops
publishing until all six trusted publishers are changed to match.

Once `release.yml` has published a release, turn on **trusted publishing only**
for each crate, in the same settings page. crates.io then refuses API tokens for
that crate, so a leaked token cannot publish it. It stays off until a release
has gone through the workflow, because until then the workflow is the only way
to publish and has not been seen to work. A crate's first version still needs a
token, so turn it on for a new crate after that version is up.

### A crate's first version

crates.io accepts a trusted publisher only for a crate that already exists, so
a new crate's first version is published by hand, with an API token, as all six
were at 0.1.0:

```bash
CARGO_REGISTRY_TOKEN=… cargo publish -p <crate> --locked
```

Then add its trusted publisher with the values above, and add the crate to the
publish order here and to the `semver` job's list in `ci.yml`. If its first
version is the one a release is about to carry, `release.yml` finds it already
published and leaves it out.

crates.io limits how fast an account creates new crates: five at once, then one
every ten minutes. Past that it answers `429 Too Many Requests` with the time to
retry. New versions of existing crates are not held to that limit.

## Minimum supported Rust

Two floors, deliberately.

- **1.85** for `drifters-core`, `drifters-eskf` and `drifters-eqf`. These
  depend on nothing but `libm`, and a firmware project on a pinned older
  toolchain is exactly the user this library is for. CI builds them at 1.85 on
  every push, including under the features that change the filter.
  `drifters-gnss` and `drifters-interop` hold the same floor and CI builds
  them at it too, though their users are on the host.
- **1.88** for `drifters-proto`, forced by `micropb` (1.88) and `heapless`
  (1.87). The unpublished `drifters-cli` sits here as well; it needs 1.87 for
  `is_multiple_of`.

Raising the first is a breaking change for the users who care most about it and
should be treated as one. Raising the second follows whatever those two
dependencies do.

## What ships

Each crate ships its sources, README, manifests, and its copy of `LICENSE`;
`drifters-proto` also ships the `.proto` schemas, under `proto/drifters/v1/`.
`cargo xtask licences --check` and `cargo xtask proto --check` keep those copies
equal to the root's. The 67 MB dataset, the papers in [`papers/`](papers/) and
`target/` are all outside the crate directories and never enter a package.

## Versioning

All crates share `version.workspace`. They are released together, so a bump is
workspace-wide. Pre-1.0, a breaking change bumps the minor.

`drifters-proto`'s wire format is a separate compatibility surface from the Rust
API: the protobuf schema is versioned by its package path (`drifters.v1`), and a
breaking wire change becomes `v2` rather than a crate version bump.
