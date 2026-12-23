---
name: miniawarch-design-module
description: Design and implement a new core module, modify a public interface under include/miniawarch/, or add a FlatBuffers message schema in miniAWARCH. Use when introducing a new OSAL, HAL, utils, comm, or core abstraction, extending an existing header API, or translating an application scenario into generic framework mechanisms.
license: Apache-2.0
---

# Design and Implement a miniAWARCH Module

Guide core-header design from requirements through implementation, tests, and wiring while preserving real-time guarantees and framework generality. Read `AGENTS.md` and `CONTRIBUTING.md` before starting; treat them as the authoritative style and boundary rules.

## Step 1: Audit existing abstractions and layer placement

1. Check `docs/PRD.md`, `.todo`, and `docs/design/README.md` to confirm the module's target layer (`osal`, `hal`, `utils`, `comm`, `comm-msgs`, or `core`) and planned scope.
2. Inspect the closest existing module in that layer (including its `impl/` header and test file) to reuse existing primitives (`SHM`, `Seqlock`, `MemPool`, `PacketBuffer`, `Event`, `WaitSet`, `BasePublisher`, `BaseSubscriber`, `BaseSynchronizer`, `layout::encodeTopicShmName`, `layout::getTypeID`).
3. Verify the dependency direction stays strictly acyclic: `miniawarch-al` -> `miniawarch-utils` -> `miniawarch-comm` -> `miniawarch-comm-msgs` -> `miniawarch-core`.

Done when target layer, reused primitives, and dependency direction are explicitly confirmed.

## Step 2: Pass the Four Generality Gates

Before editing or creating any header under `include/miniawarch/`, complete all four gates from `AGENTS.md` using deep-module discipline (maximize caller leverage behind the smallest coherent interface at a clean seam):

1. **Two-column decomposition**: separate generic framework mechanisms (`include/miniawarch/`) from application or board-adapter responsibilities (domain structs, sensor models, hardware pinouts, scheduling or recovery policies).
2. **Interface depth check**: evaluate every proposed public type and method against three questions:
   - What is the smallest interface covering all current requirements?
   - In how many distinct scenarios does this interface reuse cleanly?
   - Is it ergonomic in the motivating scenario?
   Challenge every extra method, enum, flag, or template parameter: hide internal mechanics behind private types (`impl/`, nested `*_t` structs, private views).
3. **Three-scenario stress test**: verify the proposed public interface cleanly expresses the motivating scenario plus two structurally contrasting embedded scenarios (for example, high-rate 1 kHz control loops, large-payload zero-copy vision pipelines, and low-frequency multi-bus actuator safety interlocks).
4. **Core boundary check**: verify zero robot morphologies, sensor part numbers, vendor SDK symbols, or fixed application topologies enter core headers, namespaces, or `xmake.lua` targets.

Present the two-column decomposition and proposed public header interface to the user and obtain confirmation before writing code.

Done when all four gates pass and the user confirms the public interface.

## Step 3: Pin memory, concurrency, and failure contracts

Specify these concrete invariants before implementing:

- **Hot path vs. cold path**: mark hot-path reads/writes/polls `noexcept`, lock-free, and zero-heap; fail immediately with typed exceptions (`std::invalid_argument`, `std::logic_error`, `std::length_error`, `std::runtime_error`, `std::system_error`) on cold-path configuration, attach, or protocol errors.
- **Cache-line & wire layout**: align independently updated atomics and shared-memory headers to `utils::kCacheLineSize` (64 B); use relative byte offsets inside shared memory (zero virtual addresses); lock `sizeof`, `alignof`, critical `offsetof`, and `std::atomic<T>::is_always_lock_free` with `static_assert`.
- **Cross-process crash safety**: if the module spans `/dev/shm`, publish the header magic last with `memory_order_release`, validate all geometry and offsets on attach, use Linux OFD byte locks (`F_OFD_SETLK` / `F_OFD_SETLKW`) for owner liveness and serialization, and specify recovery after `SIGKILL`.
- **Standalone headers**: keep both `include/miniawarch/<layer>/<name>.hpp` and `include/miniawarch/impl/<layer>/<name>_impl.hpp` self-contained under `-std=c++20 -pedantic-errors -Wall -Wextra -Werror`.

Done when every invariant above is concrete enough to assert in code and tests.

## Step 4: Implement, wire, and verify

Load [references/module-checklist.md](references/module-checklist.md) and execute every applicable item:

1. Write the public header and paired `impl/` header following `CONTRIBUTING.md` style, guards, include grouping, Doxygen comments, and naming (`PascalCase`, `PascalCaseCpt`, `camelCase`, explicit `get*`/`set*`, `kPascalCase`, `snake_case_`, `snake_case_t`).
2. Update `xmake.lua` so `add_headerfiles(...)` exports any newly populated header directory (and add `.fbs` files to `miniawarch-comm-msgs` or `test/fbs/` when adding schemas).
3. Write real GoogleTest coverage in `test/test_<name>.cpp` exercising public seams (compile-time concepts, boundary inputs, concurrency stress, and `fork()` + `SIGKILL` recovery where applicable), reusing `test/utils.hpp`.
4. Run `miniawarch-rt-review` on the diff and `miniawarch-docs-sync` to update tiered documentation and `CHANGELOG.md`.
5. Run the build, sanitizer, and formatting verification commands from [references/module-checklist.md](references/module-checklist.md).

Done when all applicable checklist items, tests, and doc updates pass verification.
