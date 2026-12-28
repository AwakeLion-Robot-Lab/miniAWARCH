# Contribute to miniAWARCH

All contributions to `miniAWARCH` are licensed under the [Apache License 2.0](LICENSE).

## Report issues and propose changes

Use the structured forms in [.github/ISSUE_TEMPLATE/](.github/ISSUE_TEMPLATE/) to file bug reports and feature proposals:

- **Bug reports** ([bug_report.yml](.github/ISSUE_TEMPLATE/bug_report.yml)): Include the affected module layer, target architecture (`x86_64` or `aarch64`), Linux kernel and compiler versions, `xmake` configuration command, minimal reproduction steps, and observed error or sanitizer output.
- **Feature proposals** ([feature_request.yml](.github/ISSUE_TEMPLATE/feature_request.yml)): Describe the concrete robotics constraint (loop rate, payload size, latency budget, process topology, or fault boundary), target module layer (`osal`, `hal`, `utils`, `comm-ipc`, `comm-web`, `comm-msgs`, or `core`), and any impact on real-time guarantees or external dependencies.

## Pull request workflow

1. Fork the repository and create a focused topic branch from `main`.
2. Keep each pull request scoped to one logical change and fill out [.github/PULL_REQUEST_TEMPLATE.md](.github/PULL_REQUEST_TEMPLATE.md).
3. Write the pull request title in [Conventional Commits](https://www.conventionalcommits.org/) format (`<type>(<scope>): <subject>`, or `<type>(<scope>)!: <subject>` for breaking changes). [pr-lint.yml](.github/workflows/pr-lint.yml) validates pull request titles automatically.
   - **Allowed types**: `feat`, `fix`, `perf`, `refactor`, `docs`, `test`, `build`, `ci`, `chore`, `style`, `revert`.
   - **Allowed scopes** (optional, comma-separated for multi-module changes): `osal`, `hal`, `utils`, `comm`, `comm-ipc`, `comm-web`, `comm-msgs`, `core`, `tools`, `build`, `ci`, `docs`, `test`, `benchmark`, `skills`, `deps`, `readme`, `architecture`, `changelog`, `release`, `github`.
4. For a new core module or breaking wire-protocol change, add or update a design document under `docs/design/` using [docs/design/template.md](docs/design/template.md) in the same pull request.
5. Format modified C and C++ files with `clang-format` and run `pre-commit` hooks locally.
6. Build affected targets and run the verification suite locally before opening the pull request.
7. Update the `[Unreleased]` section of [CHANGELOG.md](CHANGELOG.md) and [docs/CHANGELOG.zh_CN.md](docs/CHANGELOG.zh_CN.md) for user-visible additions, behavioral changes, or fixes.
8. Describe the behavioral change and verification commands in the pull request description.

## Label taxonomy and automation

Repository labels are declared as code in [.github/labels.yml](.github/labels.yml) and synchronized automatically by [labels-sync.yml](.github/workflows/labels-sync.yml). Propose label additions or renames through pull requests to `.github/labels.yml`.

| Namespace | Purpose | Assignment |
| --- | --- | --- |
| `kind/*` | Primary change or issue category (`feature`, `bug`, `perf`, `refactor`, `docs`, `test`, `build`, `ci`, `chore`, `question`, `breaking`) | Auto-synced from PR title / `BREAKING CHANGE:` by [pr-labeler.yml](.github/workflows/pr-labeler.yml) and issue forms |
| `area/*` | Touched architectural layers (`osal`, `utils`, `comm-ipc`, `comm-web`, `comm-msgs`, `core`, `tools`, `build`, `ci`, `docs`, `test`, `benchmark`, `skills`) | Auto-synced from changed file paths via [.github/labeler.yml](.github/labeler.yml) |
| `rt-safety`, `wire-format` | High-risk review gates for real-time hot paths, atomics, `/dev/shm` binary layouts, and FlatBuffers schemas | Auto-synced via [.github/labeler.yml](.github/labeler.yml) |
| `size/*` | PR diff size (`XS` <= 30, `S` <= 100, `M` <= 400, `L` <= 1000, `XL` > 1000 lines, excluding SVG diagrams and benchmark outputs) | Auto-synced by [pr-labeler.yml](.github/workflows/pr-labeler.yml) |
| `priority/*` | Issue and fix urgency (`critical`, `high`, `medium`, `low`) | Maintainers |
| `triage/*`, `do-not-merge/*` | Review state (`needs-triage`, `needs-info`, `duplicate`, `invalid`, `wontfix`, `wip`, `hold`) | Issue forms, draft state auto-sync (`do-not-merge/wip`), and maintainers |
| `dependencies`, `good first issue`, `help wanted` | Dependency updates and community-discoverable tasks | Auto-synced (`deps` scope) and maintainers |

GitHub release notes are categorized directly from these labels via [.github/release.yml](.github/release.yml).

> [!NOTE]
> [pr-labeler.yml](.github/workflows/pr-labeler.yml) uses `pull_request_target` without checking out untrusted pull request code so forked pull requests can receive labels safely. Under GitHub's default Actions policy for public repositories, allowlist `.github/workflows/pr-labeler.yml` for `pull_request_target` under **Settings > Actions > Policies**.

## Coding and documentation standards

### Directory organization

- Place public declarations in `include/miniawarch/<layer>/` and paired template or inline implementations in `include/miniawarch/impl/<layer>/`.
- Place built-in standard message schemas in `include/miniawarch/comm/msg/`.
- Place host-side build-time generators (such as [fbs_traits_gen.cpp](tools/fbs_traits_gen.cpp)) in `tools/`.
- Keep board-specific vendor SDK integrations and robot business logic outside the core `include/miniawarch/` tree.

### Code and comment style

Follow [.clang-format](.clang-format) (C++20, 4-space indentation, 100-column limit, Allman braces on functions and control statements, left pointer alignment) and use [mpmc_queue.hpp](include/miniawarch/utils/mpmc_queue.hpp) and [mpmc_queue_impl.hpp](include/miniawarch/impl/utils/mpmc_queue_impl.hpp) as the canonical style reference:

- Include the Apache-2.0 license header at the top of every source and header file.
- Use `<LAYER>__<FILE>_HPP` and `IMPL__<LAYER>__<FILE>_IMPL_HPP` include guards with `//! <GUARD>` closing comments.
- Group `#include` directives by origin (`// C++ standard library`, `// POSIX headers`, one `// <Library> library` group per external library such as `// Eigen library`, `// manif library`, `// FlatBuffers library`, `// RapidYAML library`, `// Zenoh-Pico library`, or `// GoogleTest library`, and `// miniAWARCH library`).
- Document namespaces, classes, structs, type aliases, member functions, and private members with concise `/*** ... */` English Doxygen blocks (`@brief`, `@tparam`, `@param`, `@return`/`@retval`, `@throw`, `@details`).
- Use `/* ... */` for invariants a reader needs to verify, such as which release store a load observes or when a slot can be reused. Omit comments that repeat an assignment, loop, or function name.
- Enforce compile-time type requirements (`is_always_lock_free`, `is_trivially_copyable_v`, `is_nothrow_assignable_v`) with `static_assert`.
- Place public declarations in the canonical layer namespace under root `mar::` (`mar::osal`, `mar::utils`, `mar::comm`, `mar::comm::ipc`, `mar::comm::web`, `mar::core`, `mar::tf`, or `mar::utils::urdf` aliased as `mar::urdf`), re-export public leaf symbols into `mar::` (and into `mar::tf` for `comm/tf.hpp`), and keep the unified umbrella facade header (`miniawarch/miniawarch.hpp`) synchronized. Built-in FlatBuffers schemas declare `namespace mar.msg;`.
- Follow the existing naming conventions: `PascalCase` public classes and structs, `PascalCaseCpt` C++20 concepts, `camelCase` methods and functions (explicit `get*`/`set*` prefixes on public accessors and mutators, with `osal/time.hpp` preserving `std::chrono`-style time APIs), `kPascalCase` constants, `snake_case_` private members, and `snake_case_t` internal types (private or `details` structs). Keep uppercase acronyms intact without extra underscores in types, concepts, enumerators, constants, and method suffixes (for example, `SHM`, `CPUSet`, `CRC`, `MPMCQueue`, `SPSCQueue`, `YAMLConfig`, `TCPAppender`, `TCPLogFormat::JSONLine`, `LCAT`, `RawPODMessageCpt`, `SchedPolicy::FIFO`, `kMaxCPUs`, `getID()`, `getFD()`, `getTID()`, `getZID()`).

### Real-time and build constraints

- Keep real-time operations lock-free, free of heap allocation, and `noexcept`. Isolate independently updated counters on 64-byte cache lines. Document any allocation or exception behavior introduced by message construction, unpacking, or user callbacks.
- Fail fast on invalid configuration, system call errors, or protocol mismatches during initialization.
- Keep project options in [xmake.lua](xmake.lua) scoped to `--target_cpu`, `--sysroot`, and `--static_link`. Use targets to select standard messages, tests, and any examples you add. Compile debug builds with `-g` and `-O0`.
- Write documentation in clear, direct prose following Microsoft Learn / Azure Markdown conventions, and accurately distinguish implemented capabilities from planned roadmap items.

## Testing requirements

- Write GoogleTest cases in `test/*.cpp`. [xmake.lua](xmake.lua) registers each source as `miniawarch-test-<name>` in the `tests` group and links `gtest 1.17.0` with `gtest_main`. Place integration schemas in `test/fbs/*.fbs` so `rule("miniawarch.flatbuffers")` generates the message types and traits for the tests.
- Reuse shared timing, redirection, and temporary directory helpers in [test/utils.hpp](test/utils.hpp).
- Exercise single-threaded boundary conditions and concurrent updates from multiple threads or processes through the public interface. Check the sequence numbers each subscriber actually receives and the counters it reports. For synchronization, stop one input and verify that the other publishers can still acquire slots.
- In tests for process recovery, distinguish a newly attached subscriber from an existing subscriber. Test subscriber termination while a handle is outstanding and keep a live subscriber on the same frame to check its lifetime.
- Verify that every modified header compiles cleanly under `-Wall -Wextra` before submitting.

Reproduce the CI matrix and sanitizer checks in a native Linux build:

```bash
# Release build and tests
xmake f -m release -y
xmake build -g tests
xmake test -g tests -v

# Debug build and tests (-g -O0)
xmake f -m debug -y
xmake build -g tests
xmake test -g tests -v

# AddressSanitizer + UndefinedBehaviorSanitizer
xmake f -m debug --policies=build.sanitizer.address,build.sanitizer.undefined -y
xmake build -g tests
ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=1 xmake test -g tests -v

# ThreadSanitizer (run separately for concurrent changes)
xmake f -m debug --policies=build.sanitizer.thread -y
xmake build -g tests
xmake test -g tests -v
```

## Next steps

- [miniAWARCH overview](README.md)
- [Product requirements](docs/PRD.md)
- [Design and architecture guide](docs/design/README.md)
- [Design document template](docs/design/template.md)
- [Agent skills for reading and contributing](skills/README.md)
- [Set up the development environment](docs/DEV_SETUP.md)
- [View changelog](CHANGELOG.md)
- [Apache License 2.0](LICENSE)
