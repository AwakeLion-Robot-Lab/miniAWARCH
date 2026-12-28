# Module Implementation and Wiring Checklist

Consult during Step 4 of `miniawarch-design-module`. Style, license headers, include grouping, Doxygen, and naming rules live in `CONTRIBUTING.md` and `.clang-format`.

## 1. C++20 and header traps

- [ ] Both `include/miniawarch/<layer>/<name>.hpp` and `include/miniawarch/impl/<layer>/<name>_impl.hpp` compile standalone under `-std=c++20 -pedantic-errors -Wall -Wextra -Werror`.
- [ ] Every wire-protocol struct locks `sizeof`, `alignof`, critical `offsetof`, and `std::atomic<T>::is_always_lock_free` via `static_assert`.
- [ ] Helpers touching private nested types (`header_t`, `entry_t`, `storage_t`, `scope_t`) live inside nested member scope so no extra `friend` declarations are needed.
- [ ] Public declarations live under root `mar::` (`mar::osal`, `mar::utils`, `mar::comm`, `mar::comm::ipc`, `mar::comm::web`, `mar::core`, `mar::tf`, or `mar::utils::urdf` aliased as `mar::urdf`), re-export public leaf symbols one hop into `mar::` (and into `mar::tf` for `comm/tf`), and are added to the unified umbrella header `miniawarch/miniawarch.hpp`.
- [ ] Public accessors and mutators follow `CONTRIBUTING.md` (`get*`/`set*`, `osal/time.hpp` `std::chrono`-style exceptions); `try*` is reserved for non-blocking, non-throwing probes returning `bool`, `std::optional<T>`, pointer, or status enum.

## 2. Build wiring (`xmake.lua`)

- [ ] Verify the owning target (`miniawarch-al`, `miniawarch-utils`, `miniawarch-comm-ipc`, `miniawarch-comm-web`, `miniawarch-comm-msgs`, `miniawarch-core`) exports every new header glob in `add_headerfiles(...)` for `xmake install -o <prefix>`.
- [ ] Keep global `option(...)` flags scoped to `--target_cpu`, `--sysroot`, and `--static_link`.
- [ ] Built-in `.fbs` schemas go under `include/miniawarch/comm/msg/` using `namespace mar.msg;` (`miniawarch-comm-msgs` compiles `*_generated.h` and `*_traits.hpp` via `tools/fbs_traits_gen.cpp`).
- [ ] Test `.fbs` schemas go under `test/fbs/` and require `add_rules("miniawarch.flatbuffers")` on that test target; `test_ipc_service.cpp` links `miniawarch-comm-msgs`, and `test_zenoh*.cpp` automatically links `miniawarch-comm-web` and `miniawarch-comm-msgs`.

## 3. GoogleTest coverage (`test/test_<name>.cpp`)

`xmake.lua` registers every `test/*.cpp` as `miniawarch-test-<basename>` in group `tests`. Test observable contracts with zero mocks, reusing helpers from `test/utils.hpp`:

- [ ] **Compile-time**: `static_assert` on concepts, move/copy and `noexcept` traits, and rejection of invalid payload types (over-aligned, non-standard-layout, heap-owning).
- [ ] **Boundaries**: invalid names, minimum/exhausted budgets, type mismatch, moved-from handle safety.
- [ ] **Concurrency**: multi-threaded stress with checksummed payloads confirming zero torn reads and race freedom.
- [ ] **Multi-process (`fork()`)**: construct IPC/SHM endpoints inside each process after `fork()`; destroy RAII handles in an inner block before `::_exit()` when testing normal teardown; exercise `SIGKILL` detection, recovery, and `/dev/shm` cleanup.

## 4. Verification commands (Linux)

```bash
clang-format --style=file --dry-run --Werror include/miniawarch/<path>.hpp include/miniawarch/impl/<path>_impl.hpp test/test_<name>.cpp
git diff --check

xmake f -m release -y && xmake build -g tests && xmake test -g tests -v
xmake f -m debug -y && xmake build -g tests && xmake test -g tests -v

xmake f -m debug --policies=build.sanitizer.address,build.sanitizer.undefined -y
xmake build -g tests
ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=1 xmake test -g tests -v

# Mandatory for concurrent, atomic, or lock-free changes
xmake f -m debug --policies=build.sanitizer.thread -y
xmake build -g tests
xmake test -g tests -v

g++ -std=c++20 -pedantic-errors -Wall -Wextra -Werror -Iinclude -fsyntax-only include/miniawarch/<path>.hpp
```
