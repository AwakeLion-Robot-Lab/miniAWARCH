---
name: miniawarch-explore
description: Trace miniAWARCH architecture, cross-process data and crash paths, wire layouts, or commit-backed design rationale across OSAL, utils, comm, benchmarks, and build generators. Use when explaining how a subsystem works, checking why a mechanism was chosen, or locating ownership boundaries.
license: Apache-2.0
---

# Explore miniAWARCH

Ground every explanation in live source files, tests, and commit history.

## 1. Classify the question

Load [references/reading-map.md](references/reading-map.md) and pick the active branch:

- **How it works (runtime and ownership)**: trace layer boundaries, `/dev/shm` data paths, crash recovery, or build generation from live files.
- **Why it works this way (rationale and thresholds)**: read `git log` for the commits that introduced and changed the target, plus the matching `docs/design/*.md`. Quote commit messages or design records, label your own inferences explicitly, and state what the record leaves unanswered.

## 2. Check live status before claiming support

Verify non-zero file size on disk before calling a module implemented. Sixteen planned headers under `include/miniawarch/` are 0-byte placeholders listed in [references/reading-map.md](references/reading-map.md). Confirm target wiring against `xmake.lua` and `docs/PRD.md`.

## 3. Trace declaration, implementation, and tests together

For every module on the path, read all three files in parallel:

1. Public header: `include/miniawarch/<layer>/<name>.hpp` (types, concepts, `noexcept` and exception contracts, `static_assert` invariants).
2. Paired implementation: `include/miniawarch/impl/<layer>/<name>_impl.hpp` (atomic ordering, syscalls, lock scopes, allocation paths). Include `include/miniawarch/impl/comm/ipc/subscriber_registry_impl.hpp` for pool subscriber registration and cleanup.
3. Executable spec: `test/test_<name>.cpp` (edge inputs, concurrency stress, `fork()` and `SIGKILL` recovery).

## 4. Present a concrete walkthrough

State facts with exact file paths, symbol names, and line ranges:

- **Ownership split**: separate `/dev/shm` bytes from process-local views and RAII handles (`WriteHandle`, `ReadHandle`, `session_t`, `scope_t`).
- **Execution chain**: list each hop in order, pairing every `memory_order_release` store with its `memory_order_acquire` load and naming lock scopes and failure exits.
- **Real-time boundary**: list lock-free, heap-free `noexcept` hot paths separately from blocking or throwing cold paths and explicit maintenance calls.
- **Next step**: point to `miniawarch-design-module` for interface changes or `miniawarch-rt-review` for diff audits.
