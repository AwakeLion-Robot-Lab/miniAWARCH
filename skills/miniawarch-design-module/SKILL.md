---
name: miniawarch-design-module
description: Design and implement a new core module, change a public header under include/miniawarch/, or add a FlatBuffers schema in miniAWARCH. Use when introducing an OSAL, HAL, utils, comm, or core abstraction, changing a wire layout, or translating an application scenario into generic framework mechanisms.
license: Apache-2.0
---

# Design and implement a miniAWARCH module

Read `AGENTS.md` and `CONTRIBUTING.md` first. Treat them as the authoritative rules for boundaries, language, and code style.

## 1. Anchor placement and data shape first

1. Check `docs/PRD.md`, `.todo`, and `xmake.lua` to confirm the owning target along the acyclic chain:
   `miniawarch-al` -> `miniawarch-utils` -> `miniawarch-comm-ipc` -> `miniawarch-comm-web` / `miniawarch-comm-msgs` -> `miniawarch-core`.
2. Inspect the closest existing module (public `.hpp`, `impl/*_impl.hpp`, and `test/test_<name>.cpp`) and reuse existing components directly (`SHM`, `Seqlock`, `MemPool`, `PacketBuffer`, `Event`, `WaitSet`, `BasePublisher`, `BaseSubscriber`, `BaseSynchronizer`, `layout::encodeTopicShmName`, `layout::getTypeID`).
3. Name the data shape before writing signatures:
   - What bytes live in `/dev/shm` vs process-local memory?
   - Who writes each field, and what happens if another thread or process writes concurrently?
   - Eliminate shared mutation first. Default to single-writer ownership or cold-path handle-bound per-key OFD locks held across hot-path writes; serialize per call only when multi-writer access on one key is a real invariant.

## 2. Sketch two shapes and pass the four generality gates

Before editing or creating any header under `include/miniawarch/`:

1. Sketch two candidate public shapes (types, ownership, lock placement) internally and select the single complete solution where each piece of state has one owner, callers learn the fewest concepts, and one-caller wrappers are collapsed. For a large or contested design, run `arena` when available.
2. Complete all four gates from `AGENTS.md` (`## Framework Generality and Scenario Isolation`):
   - **Two-column decomposition**: generic framework mechanisms under `include/miniawarch/` vs application or board-adapter logic.
   - **Interface check**: verify minimal public surface, cross-scenario reuse, and ergonomics; keep internal layouts and helpers inside `impl/` or nested `*_t` types.
   - **Three-scenario stress test**: verify the public header expresses the motivating scenario plus two structurally contrasting embedded scenarios.
   - **Core boundary check**: keep domain nouns, hardware pinouts, sensor part numbers, vendor SDK symbols, and fixed topologies out of `include/miniawarch/` and `xmake.lua`.
3. Present the two-column decomposition, chosen public interface, and memory/concurrency invariants to the user and wait for confirmation before writing code.

## 3. Encode invariants in structure

Pin every concrete contract in code before writing body logic:

- **Hot path vs cold path**: hot-path reads, writes, and polls are lock-free, heap-free, and `noexcept`; cold-path initialization, attach, and protocol errors fail immediately with typed exceptions (`std::invalid_argument`, `std::logic_error`, `std::length_error`, `std::runtime_error`, `std::system_error`).
- **Cache-line and wire layout**: align independently updated atomics and shared headers to `mar::utils::kCacheLineSize` (64 B, also exported as `mar::kCacheLineSize`), store relative byte offsets in `/dev/shm`, and lock `sizeof`, `alignof`, critical `offsetof`, and `std::atomic<T>::is_always_lock_free` with `static_assert`.
- **Cross-process crash recovery**: publish header magic last with `memory_order_release`, bounds-check every offset read from `/dev/shm` on attach, use Linux OFD byte locks (`F_OFD_SETLK` / `F_OFD_SETLKW`) for liveness and ownership, and specify behavior after `SIGKILL`.
- **Standalone headers**: keep both `.hpp` and `impl/*_impl.hpp` self-contained under `-std=c++20 -pedantic-errors -Wall -Wextra -Werror`.

## 4. Implement, wire, and prove it works

Load [references/module-checklist.md](references/module-checklist.md) and finish all applicable steps:

1. Write the public header and paired `impl/` header per `CONTRIBUTING.md` and `.clang-format`.
2. Update `xmake.lua` target exports and schema rules.
3. Write real GoogleTest coverage in `test/test_<name>.cpp` testing observable behavior across compile-time, boundary, concurrency, and `fork()` / `SIGKILL` paths with zero mocks.
4. Run the verification commands in [references/module-checklist.md](references/module-checklist.md) on Linux (Release, Debug, ASan+UBSan, and TSan for concurrent code) and vet any reported benchmark numbers (limiter, error/retry counts, repeat runs; pair with `benchmark-checklist` when available).
5. Run `miniawarch-rt-review` on the diff and `miniawarch-docs-sync` for tiered docs and `CHANGELOG.md`.
