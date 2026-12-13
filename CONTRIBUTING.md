# Contribute to miniAWARCH

All contributions to `miniAWARCH` are licensed under the [Apache License 2.0](LICENSE).

## Report issues and propose changes

Use GitHub Issues to report bugs or propose changes:

- **Bug reports**: Include the target architecture (`x86_64` or `aarch64`), Linux kernel version, compiler version, `xmake` configuration command, minimal reproduction steps, and observed error output.
- **Feature proposals**: Describe the concrete use case, which module layer it belongs to (`osal`, `hal`, `utils`, `comm`, or `core`), and any impact on real-time constraints or external dependencies.

## Pull request workflow

1. Fork the repository and create a focused topic branch from `main`.
2. Keep each pull request scoped to one logical change.
3. Format modified C and C++ files with `clang-format` and run `pre-commit` hooks locally.
4. Build affected targets and run relevant tests before opening the pull request.
5. Describe the behavioral change and verification commands in the pull request description.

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
- Group `#include` directives by origin (`// C++ standard library`, `// POSIX headers`, `// Third-party libraries`, `// miniAWARCH library`).
- Document namespaces, classes, structs, type aliases, member functions, and private members with concise `/*** ... */` English Doxygen blocks (`@brief`, `@tparam`, `@param`, `@return`/`@retval`, `@throw`, `@details`).
- Explain memory-ordering pairings and boundary conditions directly above implementation lines with `/* ... */` comments.
- Enforce compile-time type requirements (`is_always_lock_free`, `is_trivially_copyable_v`, `is_nothrow_assignable_v`) with `static_assert`.
- Follow the existing naming conventions: `PascalCase` classes, `camelCase` methods, `snake_case_` private members, and `snake_case_t` internal types.

### Real-time and build constraints

- Keep publish, subscribe, and periodic control hot paths lock-free, free of heap allocation, `noexcept`, and isolated on 64-byte cache lines where atomic counters are shared.
- Fail fast on invalid configuration, system call errors, or protocol mismatches during initialization.
- Keep [xmake.lua](xmake.lua) command-line options scoped to `--target_cpu`, `--sysroot`, and `--static_link`, select standard messages, examples, and tests through `xmake` targets, and compile debug mode with `-g` and `-O0`.
- Write documentation in clear, direct prose following Microsoft Learn / Azure Markdown conventions, and accurately distinguish implemented capabilities from planned roadmap items.

## Testing requirements

- Add GoogleTest suites under `test/*.cpp` (and test FlatBuffers schemas under `test/fbs/*.fbs` compiled via `rule("miniawarch.flatbuffers")`) for new or modified modules (`xmake.lua` links `gtest 1.17.0` with `gtest_main`, registers each file as `miniawarch-test-<name>` in group `tests`, builds them via `xmake build -g tests`, and executes all suites via `xmake test -g tests -v`).
- Reuse shared timing, redirection, and temporary directory helpers in [test/utils.hpp](test/utils.hpp).
- Cover both single-threaded edge cases and multi-threaded or multi-process concurrency for lock-free data structures and IPC components.
- Verify that every modified header compiles cleanly under `-Wall -Wextra` before submitting.

## Next steps

- [miniAWARCH overview](README.md)
- [Product requirements](docs/PRD.md)
- [Layered architecture and design](docs/ARCHITECTURE.md)
- [Set up the development environment](docs/DEV_SETUP.md)
- [View changelog](CHANGELOG.md)
- [Apache License 2.0](LICENSE)
