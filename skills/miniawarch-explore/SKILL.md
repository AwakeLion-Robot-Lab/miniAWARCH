---
name: miniawarch-explore
description: Explore miniAWARCH architecture, trace cross-process data and crash-recovery paths, inspect wire layouts, or onboard to an OSAL, utils, comm, or build-generator subsystem. Use when reading the codebase, explaining how a module works, locating ownership boundaries, or checking implemented versus planned capabilities.
license: Apache-2.0
---

# Explore miniAWARCH

Trace `miniAWARCH` from verified source files and design documents so every architectural explanation reflects the live implementation.

## Step 1: Classify the reading branch

Pick the branch that matches the user's question and load [references/reading-map.md](references/reading-map.md) to locate the exact files:

- **Layer orientation**: module boundaries, dependencies, and implemented versus planned targets.
- **Data-path trace**: producer to `/dev/shm` to consumer across `Inline`, fixed/variable `RawPool`, `SerializedPool`, `Blackboard`, or multi-channel synchronizers.
- **Crash and lifecycle trace**: `SHMOpenMode`, Linux OFD byte locks, `SIGKILL` detection, `tryReconnect()`, `cleanupDeadSubscribers()`, `isSessionOk()`, and odd-`seq` recovery.
- **Build and schema pipeline**: `xmake.lua`, `rule("miniawarch.flatbuffers")`, `tools/fbs_traits_gen.cpp`, `miniawarch-comm-msgs`, and `xmake install` export.

Done when the branch is named and its target files are selected from [references/reading-map.md](references/reading-map.md).

## Step 2: Anchor in design docs before source

Read `docs/design/README.md` (or `docs/design/README.zh_CN.md` when answering in Chinese) and the matching subsystem design doc (`osal.md`, `utils.md`, `comm-ipc.md`, or `comm-synchronizer.md`) to capture the wire contract, design rationale, and cross-layer invariants first.

Check implementation status directly against files on disk and `docs/PRD.md`: sixteen planned Phase 1–3 headers under `include/miniawarch/` (`comm/ipc/bridge.hpp`, `rt_publisher.hpp`, `rt_subscriber.hpp`, `comm/web/zenoh_*.hpp`, `core/*.hpp`, `hal/*.hpp`, `utils/eigen.hpp`, `utils/tf.hpp`) exist as 0-byte placeholders. Verify non-zero file content before claiming a module is implemented.

Done when the relevant design doc and live implementation status are verified.

## Step 3: Trace declaration, implementation, and test together

For every module in the traced path, read all three files together:

1. **Public declaration**: `include/miniawarch/<layer>/<name>.hpp` — types, concepts, `noexcept` and exception contracts, and `static_assert` guarantees.
2. **Paired implementation**: `include/miniawarch/impl/<layer>/<name>_impl.hpp` (plus `include/miniawarch/impl/comm/ipc/subscriber_registry_impl.hpp` when tracing pool subscriber registration or cleanup) — actual atomic memory ordering, syscalls, allocation behavior, and lock scopes.
3. **Executable specification**: the matching `test/test_<name>.cpp` — concrete usage, edge cases, and multi-process `fork()`/`SIGKILL` scenarios.

Verify every claim against inspected code; quote concrete file paths, symbol names, and line ranges.

Done when every hop in the requested execution path is verified in both declaration and `impl/` code.

## Step 4: Present the walkthrough

Structure the explanation so the reader can immediately open and reason about the source:

- **Ownership split**: separate bytes shared in `/dev/shm` from process-local views and move-only RAII handles (`WriteHandle`, `ReadHandle`, `session_t`, `scope_t`).
- **Execution trace**: ordered call chain with exact file links, atomic synchronization pairs (`release` store paired with `acquire` load), and failure branches.
- **Real-time boundary**: distinguish lock-free, heap-free `noexcept` hot paths from fail-fast cold paths and explicit maintenance calls.
- **Next files to read**: concrete starting points if the user plans to modify the traced area (point to `miniawarch-design-module` for interface changes or `miniawarch-rt-review` for diff audits).

Done when every stated invariant cites a verified file and symbol in the repository.
