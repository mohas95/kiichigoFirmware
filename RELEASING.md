# Releasing and maintaining

For maintainers of kiichigoMotion. To install it, see the
[README](https://github.com/mohas95/kiichigoMotion#quick-start) or the
[quick start](https://mohas95.github.io/kiichigoMotion/latest/getting-started/).

**Contents:** [Versions](#versions) · [Releasing a new version](#releasing-a-new-version) ·
[When a release fails](#when-a-release-fails) · [Publishing an existing tag](#publishing-an-existing-tag) ·
[Test builds](#test-builds) · [Updating the Pico SDK](#updating-the-pico-sdk) ·
[Adding a board](#adding-a-board) · [Documentation site](#documentation-site) ·
[How the workflow works](#how-the-workflow-works)

## Versions

The project has one version, shared by the firmware, the library and the Python package. It is
set in two places that must agree (the release workflow checks):

| Where | What reads it |
|---|---|
| `project(kiichigoMotion VERSION x.y.z ...)` in the top [`CMakeLists.txt`](https://github.com/mohas95/kiichigoMotion/blob/main/CMakeLists.txt) | the firmware: the `.uf2` carries it (`picotool info <file>.uf2`) |
| `__version__ = "x.y.z"` in [`host/python/kiichigo/__init__.py`](https://github.com/mohas95/kiichigoMotion/blob/main/host/python/kiichigo/__init__.py) | the Python package (`pyproject.toml` reads it), `kiichigo.__version__` |

Use [semantic versioning](https://semver.org/):

| Change | Example | Bump |
|---|---|---|
| Something that talks to or builds on kiichigo has to change: the wire protocol (`kProtocolVersion`), the Python `Controller` API, or the C++ library API (`MotionCore`, `JointConfig`, the `hal/` interfaces) | the setpoint-streaming rewrite (2.0.0) | major: 2.3.1 → 3.0.0 |
| A new feature that existing hosts and firmware can ignore | a new optional event, a new `Controller` method, a new driver class | minor: 2.3.1 → 2.4.0 |
| A fix with no change to what the controller sends or accepts | a homing timing fix, corrected drive-train constants | patch: 2.3.1 → 2.3.2 |

A protocol change also bumps `kProtocolVersion` (in `Protocol.h` and `protocol.py`), which makes
the host refuse a controller with the other version. A major release needs a note in
`CHANGES.md` on what to update (the Python package, HORTIS' motion plugin, other hosts).

Version history: the original text-command firmware is tagged `v1.0.0`. The setpoint-streaming
rewrite was developed as 0.2.0 but first released as **2.0.0**, because it is incompatible with
1.0.0 and a lower number would sort below it.

## Releasing a new version

Releases are built by GitHub Actions
([`.github/workflows/release.yml`](https://github.com/mohas95/kiichigoMotion/blob/main/.github/workflows/release.yml)):
pushing a version tag tests the code, builds the firmware for the Raspberry Pi Pico, Pico W,
Pico 2 and Pico 2 W, and publishes a release with the files and the Python package.

1. Set the version in `CMakeLists.txt` and `host/python/kiichigo/__init__.py`.
2. At the top of `CHANGES.md`, head the section `## x.y.z (YYYY-MM-DD)` (an `## x.y.z (unreleased)`
   section only needs its date). It becomes the release notes, so start it with a few lines
   for the people who flash the board and run the host.
3. Commit, tag and push:
   ```bash
   git commit -am "Release vX.Y.Z"
   git tag -a vX.Y.Z -m "vX.Y.Z"
   git push && git push --tags
   ```
4. Follow the run in the repository's **Actions** tab. A few minutes later the release appears
   under **Releases** with `kiichigoMotion-X.Y.Z-<board>.uf2` / `.elf` for the four boards, the
   Python wheel and source package, `SHA256SUMS`, the `CHANGES.md` section and installing
   instructions. The documentation site gains version `X.Y`, and `latest` moves to it.
5. Flash the kiichigo board from the release, install the wheel, and run the
   [first power-up checks](https://mohas95.github.io/kiichigoMotion/latest/getting-started/first-power-up/)
   that apply (home, a measured 100 mm move).

A tag with a suffix (`v2.1.0-rc1`) makes a **pre-release** of that version: it isn't shown as the
latest release, and the docs site is left as it is. The versions in the code stay `2.1.0`.

The release notes are read from `CHANGES.md` on `main` (or from the tag, if `main` has no section
for the version), so a typo fixed on `main` after tagging still reaches the release when it is
published. Once published, edit the text on GitHub directly.

## When a release fails

The workflow stops and publishes nothing when:

- the tag doesn't match the version in `CMakeLists.txt` (tag `v2.0.1`, CMake `2.0.0`), or the
  Python `__version__` differs from CMake;
- a native or Python test fails;
- a firmware build fails, or a `.uf2` doesn't carry the expected version;
- `CHANGES.md` has no `## x.y.z` section for the version.

The run in the Actions tab shows which. Fix the cause on `main`, then move the tag to the fixed
commit, which starts the workflow again:

```bash
git tag -fa vX.Y.Z -m "vX.Y.Z"
git push --force origin vX.Y.Z
```

Only move a tag that has no published release yet. Once people may have downloaded a version,
release a new patch version instead.

If everything builds but publishing fails with a permission error, check **Settings → Actions →
General → Workflow permissions**: the release job asks for `contents: write`, which an
organisation policy can forbid.

## Publishing an existing tag

A tag pushed before the workflow existed, or one whose release was deleted, can be published by
hand: **Actions → Build and release → Run workflow**, enter the tag and run. It builds the code
at that tag, not `main`. Running it for a tag that already has a release replaces the release's
files and keeps its text.

This only works for tags whose code has the version setup above, so not for `v1.0.0`.

## Test builds

Every push to `main` and every pull request runs the tests and builds all four boards, without a
release. Each run in the Actions tab has the files as downloadable artifacts
(`firmware-pico2_w`, `firmware-pico`, ..., `python-package`), for trying a change on the board
before releasing it. **Run workflow** with the tag left empty does the same for any branch.

The documentation site is built by a separate workflow, `docs.yml`: see [Documentation site](#documentation-site).

## Updating the Pico SDK

Release builds use a fixed Pico SDK release, `PICO_SDK_VERSION` near the top of the workflow
(`2.1.1`), so the same tag always builds the same firmware. Local builds match it: the VS Code
extension uses `sdkVersion` in `CMakeLists.txt`, and a build that downloads the SDK uses
`PICO_SDK_FETCH_FROM_GIT_TAG` in `CMakeLists.txt`.

To move to a newer SDK, change all three together (`PICO_SDK_VERSION` in the workflow,
`sdkVersion` and `PICO_SDK_FETCH_FROM_GIT_TAG` in `CMakeLists.txt`), check that the test build
passes, and mention it in `CHANGES.md`.

## Adding a board

The workflow builds each board in `matrix.board` with `-DPICO_BOARD=<board>`. To add one (any
board the Pico SDK knows, with the kiichigo pinout available), add it to the matrix and to the
table the release notes print in the *Write the checksums and release notes* step, and list it
in the README and the quick start. Check its pins against `firmware/board_pins.h` first: the
Pico W boards reserve GPIO 23, 24, 25 and 29 for the Wi-Fi chip, which the kiichigo pinout
doesn't use.

## Documentation site

The documentation at <https://mohas95.github.io/kiichigoMotion/> is built from `docs/` and
`mkdocs.yml` with [Material for MkDocs](https://squidfunk.github.io/mkdocs-material/), and
versioned with [mike](https://github.com/jimporter/mike). Nobody edits the `gh-pages` branch:
the workflows write it, one folder per version.

| Version in the site's menu | What it is | Updated by |
|---|---|---|
| `2.0`, `2.1`, … | the docs as they were at that release (patch releases update their `X.Y`) | release.yml, **docs** job |
| `latest` | an alias for the newest release; the site's address opens it | release.yml, **docs** job |
| `dev (unreleased)` | `main` as it is now, including changes not released yet | docs.yml, every push to `main` that touches the docs or the code they document |

Until the first release is published, the site's address opens `dev`.

**docs.yml** runs on pull requests and pushes to `main` that touch `docs/`, `mkdocs.yml`,
`CHANGES.md`, `RELEASING.md`, the library headers or the Python package. It installs
`docs/requirements.txt` and Doxygen, and builds the site with `mkdocs build --strict`, so a
broken link fails the check. On `main` it then publishes `dev`.

The first time it publishes, it clears the single unversioned copy of the site that the older
`mkdocs gh-deploy` workflow left at the top of `gh-pages`, so those pages don't stay online next
to the version folders. It only does this while `gh-pages` has no `versions.json` (the file mike
keeps the version list in).

**Links into the site** from outside it (the README, release notes, other projects) should go
through `latest/` (`…/kiichigoMotion/latest/guides/tuning/`) or a version (`…/2.0/…`). Only the
site's root address redirects by itself.

### Publishing a tag's docs by hand

**Actions → Docs → Run workflow**: enter the tag in **ref** (`v2.0.0`) and the short version in
**version** (`2.0`, never `2.0.0` or `v2.0`), and leave **latest** ticked if it is the newest
release. This rebuilds that version's docs, for example after fixing a mistake in them: commit
the fix, move or re-make the tag, or enter `main` as ref when `main` still describes that
version.

### Removing a version

The version menu reads `versions.json` at the top of `gh-pages`, which mike keeps up to date, so
remove versions with mike rather than by deleting folders on GitHub. From the repository folder,
on `main`:

```bash
pip install -r docs/requirements.txt
git fetch origin +gh-pages:gh-pages      # your local copy of the published site
mike list                                # e.g. dev, 2.1 [latest], 2.0
mike delete --push 2.0                   # removes its folder and its menu entry
```

If `latest` is on the version you remove, move it first:
`mike alias --push --update-aliases 2.1 latest`.

### Previewing locally

```bash
pip install -r docs/requirements.txt     # and Doxygen, for the C++ API pages
mkdocs serve                             # http://127.0.0.1:8000, without the version menu
mkdocs build --strict                    # what the check runs
mike serve                               # the versions as published on your local gh-pages
```

Files outside `docs/` (`CHANGES.md`, `RELEASING.md`) are included in the site with `--8<--`, so
they are written once. Their links must work on GitHub and on the site: link to other files
outside `docs/` with a full GitHub URL, and to site pages through `latest/`.

## How the workflow works

`.github/workflows/release.yml` has five jobs:

**version** reads the version from `CMakeLists.txt`, checks that the Python `__version__`
matches and, when releasing, that the tag matches (keeping a suffix like `-rc1` for the file
names).

**test** builds the native tests (no Pico SDK needed) and runs them, then runs the Python tests,
including the end-to-end test against the simulator and a check that Python decodes frames
written by the C++ `HostLink`. It then builds the Python wheel and source package.

**build** runs once per board (`pico`, `pico_w`, `pico2`, `pico2_w`), side by side:
1. installs the ARM compiler from Ubuntu and downloads the pinned Pico SDK;
2. builds `build/firmware/kiichigoFirmware.uf2`;
3. names the files `kiichigoMotion-<version>-<board>.uf2` / `.elf` and checks with picotool
   (built during the build) that the `.uf2` carries the version;
4. keeps the files as the run's artifacts.

**release** runs only for a tag (pushed, or entered in Run workflow), after the other jobs
succeed: it collects the files, writes `SHA256SUMS`, writes the notes (the `CHANGES.md` section
plus installing instructions and a link to this version's docs) and creates the GitHub release,
or replaces the files of an existing one.

**docs** runs after **release**, except for pre-releases: it calls `docs.yml` to publish the
tag's documentation as version `X.Y` and point `latest` to it.

It needs no secrets: the release is created with the token GitHub gives every run.
