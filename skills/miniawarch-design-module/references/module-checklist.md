# Module Implementation & Wiring Checklist

Consult this checklist during Step 4 of `miniawarch-design-module`. Authoritative conventions live in `CONTRIBUTING.md` and `.clang-format`.

## 1. Header & Implementation Structure

- [ ] Apache-2.0 license header at line 1 of every new `.hpp`, `.cpp`, and `.fbs` file.
- [ ] Include guards match path: `<LAYER>__<FILE>_HPP` and `IMPL__<LAYER>__<FILE>_IMPL_HPP` with `#endif //! <GUARD>`.
- [ ] `#include` groups ordered and sorted alphabetically within each group:
  1. `// C++ standard library`
  2. `// POSIX headers`
  3. `// Third-party libraries`
  4. `// miniAWARCH library`
- [ ] Both public `.hpp` and `impl/*_impl.hpp` compile standalone (`-std=c++20 -pedantic-errors -Wall -Wextra -Werror`).
- [ ] Public declarations carry concise English `/*** ... */` Doxygen blocks (`@brief`, `@tparam`, `@param`, `@return`, `@throw`, `@details`).
- [ ] `static_assert` locks every wire-protocol struct's `sizeof`, `alignof`, critical `offsetof`, and `std::atomic<T>::is_always_lock_free`.
- [ ] Private nested types (`header_t`, `entry_t`, `storage_t`, `scope_t`) keep helpers inside nested class scope when accessing private `class` members (no unnecessary `friend` declarations).
- [ ] Explicit `get*` / `set*` prefixes on public accessors and mutators (`osal/time.hpp` preserves `std::chrono`-style names); `try*` prefixes reserved for non-blocking, non-throwing probes returning `bool`, `std::optional<T>`, pointer, or status enum.

## 2. Build System (`xmake.lua`)

- [ ] Check the owning `target("miniawarch-*")` `add_headerfiles(...)` list in `xmake.lua` — add `"include/(miniawarch/impl/<layer>/*.hpp)"` or new subdirectory globs so `xmake install -o <prefix>` exports every header.
- [ ] Keep global `option(...)` declarations scoped to `--target_cpu`, `--sysroot`, and `--static_link`.
- [ ] For new built-in FlatBuffers schemas under `include/miniawarch/comm/msg/`, verify `miniawarch-comm-msgs` picks up `*.fbs` cleanly and generates `*_generated.h` and `*_traits.hpp` via `tools/fbs_traits_gen.cpp`.
- [ ] For new test schemas under `test/fbs/`, register `add_rules("miniawarch.flatbuffers")` on that test target in `xmake.lua`.

## 3. GoogleTest Coverage (`test/test_<name>.cpp`)

`xmake.lua` auto-registers every `test/*.cpp` as `miniawarch-test-<basename>` in group `tests`. Verify coverage across real seams with zero mocks:

- [ ] **Compile-time seams**: `static_assert` on concepts (`RawPodMessageCpt`, `PublisherLikeCpt`, `SubscriberLikeCpt`, etc.), non-copyable/move-only or noexcept traits, rejection of invalid types (over-aligned, non-standard-layout, heap-owning types).
- [ ] **Boundary & error seams**: invalid names, zero/minimum budgets, capacity exhaustion, type mismatch, moved-from handle safety.
- [ ] **Concurrency seams**: multi-threaded stress using checksummed payloads to verify zero torn reads and race freedom.
- [ ] **Multi-process seams (`fork()`)**: construct endpoints inside each process after `fork()`; destroy RAII handles in an inner block before `::_exit()` when testing normal teardown; test `SIGKILL` owner/subscriber crash detection, stale recovery, and mid-write recovery where applicable.
- [ ] Reuse `miniawarch::test::uniqueTestName()`, `ScopedTempDir`, `AlignedBuffer`, and `TicToc`/`Latency` from `test/utils.hpp`.

## 4. Verification Commands (Linux)

```bash
# Format & whitespace
clang-format -i include/miniawarch/<path>.hpp include/miniawarch/impl/<path>_impl.hpp test/test_<name>.cpp
git diff --check

# Release & Debug (-g -O0)
xmake f -m release -y && xmake build -g tests && xmake test -g tests -v
xmake f -m debug -y && xmake build -g tests && xmake test -g tests -v

# ASan + UBSan
xmake f -m debug --policies=build.sanitizer.address,build.sanitizer.undefined -y
xmake build -g tests
ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=1 xmake test -g tests -v

# TSan (mandatory for concurrent/atomic/lock-free changes)
xmake f -m debug --policies=build.sanitizer.thread -y
xmake build -g tests
xmake test -g tests -v

# Standalone header compilation check
g++ -std=c++20 -pedantic-errors -Wall -Wextra -Werror -Iinclude -fsyntax-only include/miniawarch/<path>.hpp
```
