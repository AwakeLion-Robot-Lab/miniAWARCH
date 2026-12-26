# Contribute to miniAWARCH

All contributions to `miniAWARCH` are licensed under the [Apache License 2.0](LICENSE).

## Report issues and propose changes

Use GitHub Issues to report bugs or propose changes:

- **Bug reports**: Include the target architecture (`x86_64` or `aarch64`), Linux kernel version, compiler version, `xmake` configuration command, minimal reproduction steps, and observed error output.
- **Feature proposals**: Describe the concrete use case, which module layer it belongs to (`osal`, `hal`, `utils`, `comm`, or `core`), and any impact on real-time constraints or external dependencies.

## Pull request workflow

1. Fork the repository and create a focused topic branch from `main`.
2. Keep each pull request scoped to one logical change.
3. For a new core module or breaking wire-protocol change, add or update a design document under `docs/design/` using [docs/design/template.md](docs/design/template.md) in the same pull request.
4. Format modified C and C++ files with `clang-format` and run `pre-commit` hooks locally.
5. Build affected targets and run the verification suite locally before opening the pull request.
6. Update the `[Unreleased]` section of [CHANGELOG.md](CHANGELOG.md) for user-visible additions, behavioral changes, or fixes.
7. Describe the behavioral change and verification commands in the pull request description.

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
- Group `#include` directives by origin (`// C++ standard library`, `// POSIX headers`, one `// <Library> library` group per external library such as `// Eigen library`, `// manif library`, `// FlatBuffers library`, `// RapidYAML library`, or `// GoogleTest library`, and `// miniAWARCH library`).
- Document namespaces, classes, structs, type aliases, member functions, and private members with concise `/*** ... */` English Doxygen blocks (`@brief`, `@tparam`, `@param`, `@return`/`@retval`, `@throw`, `@details`).
- Use `/* ... */` for invariants a reader needs to verify, such as which release store a load observes or when a slot can be reused. Omit comments that repeat an assignment, loop, or function name.
- Enforce compile-time type requirements (`is_always_lock_free`, `is_trivially_copyable_v`, `is_nothrow_assignable_v`) with `static_assert`.
- Follow the existing naming conventions: `PascalCase` public classes and structs, `PascalCaseCpt` C++20 concepts, `camelCase` methods and functions (explicit `get*`/`set*` prefixes on public accessors and mutators, with `osal/time.hpp` preserving `std::chrono`-style time APIs), `kPascalCase` constants, `snake_case_` private members, and `snake_case_t` internal types (private or `details` structs).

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
