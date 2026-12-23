---
name: miniawarch-rt-review
description: Adversarial read-only systems, concurrency, real-time, and wire-protocol audit for miniAWARCH diffs, branches, pull requests, or files. Use when reviewing C++20 changes in osal, utils, comm, tools, xmake.lua, or tests before committing or merging.
license: Apache-2.0
---

# Audit miniAWARCH Changes

Perform a strict, read-only engineering review focused on correctness, atomic memory models, shared-memory crash boundaries, real-time hot-path invariants, wire layout compatibility, and test integrity. Leave source files untouched during review unless the user explicitly asks to apply fixes.

## Step 1: Scope the diff and load full context

1. Identify the review target:
   - Uncommitted working tree changes: `git diff` and `git diff --cached` (plus untracked files via `git status --short`).
   - Branch or commit range: `git diff <base>...HEAD` and `git log <base>..HEAD --oneline`.
   - Named files or subsystem: read the specified files directly.
2. Bucket every touched path to determine which checklists in [references/audit-pillars.md](references/audit-pillars.md) apply:
   - `include/miniawarch/osal/`, `impl/osal/` -> **OSAL, OFD locks & thread safety**
   - `include/miniawarch/utils/`, `impl/utils/` -> **Lock-free primitives, pools, logger & YAML**
   - `include/miniawarch/comm/`, `impl/comm/`, `tools/` -> **IPC wire protocol, blackboard, synchronizers & FlatBuffers traits**
   - `test/` -> **Test integrity & multi-process seams**
   - `xmake.lua` -> **Install export & target wiring**
   - `docs/`, `README.md`, `CHANGELOG.md` -> **Documentation tier & parity**
3. Read the complete modified files alongside their paired `.hpp` / `impl/*_impl.hpp` files, callers, and the matching `docs/design/*.md`. Trace state machines across caller and callee boundaries; verify every interaction in full context.

Done when the diff scope, applicable area checklists, and complete surrounding files are loaded.

## Step 2: Audit through the Six Systems Pillars

Load [references/audit-pillars.md](references/audit-pillars.md) and systematically evaluate the change across all six pillars (plus `AGENTS.md` and `CONTRIBUTING.md`):

1. **Concurrency, atomics & memory ordering**: barrier direction (`release` / `acquire` / `acq_rel`), seqlock tear-freedom (`seqlockAtomicLoadBytes` / `seqlockAtomicStoreBytes`), ABA/generation validation, lock acquisition order.
2. **Shared-memory lifecycle, OFD locks & crash boundaries**: `SHMOpenMode`, `SIGKILL` vs. `SIGSTOP`, `fork()` fd inheritance, `session_t` lifetime for surviving `ReadHandle`s, mid-write odd-`seq` healing, `isBackingReplaced()`.
3. **Real-time hot-path & `mlockall` safety**: zero heap allocation, zero mutexes or blocking syscalls, `noexcept`, 64-byte false-sharing isolation, bounded worker memory.
4. **Wire layout, arithmetic & narrowing**: `static_assert` on `sizeof`/`alignof`/`offsetof`/`is_always_lock_free`, `alignUp`/`roundUpPow2` overflow, `uint64_t` to `size_t`/`off_t` narrowing (including 32-bit ARM), attach-time validation.
5. **Public interface, concepts & build wiring**: `AGENTS.md` core boundary isolation, `CONTRIBUTING.md` naming/guards/self-contained includes, `RawPodMessageCpt` / `FlatBuffersNativeTableCpt` constraints, `xmake.lua` `add_headerfiles` export.
6. **Test integrity & documentation sync**: real tests with zero mocks or tautologies, destructor execution before `::_exit()` in `fork()` teardown tests, and synced `docs/design/` + `PRD` + `CHANGELOG` when protocols or interfaces change.

Done when every applicable pillar has been checked against the live files.

## Step 3: Eliminate false positives

Before keeping any candidate finding, try to disprove it:

- Search callers, constructors, and adjacent helpers for compensating synchronization, locks, `static_assert`s, or validated preconditions.
- Skip pure formatting nitpicks already enforced by `.clang-format` unless they hide a correctness or standard-compliance issue.
- Confirm every reported bug has a concrete input, thread interleaving, or process crash sequence that triggers it.

Done when every surviving finding has a verified failure mechanism grounded in inspected lines.

## Step 4: Deliver the structured review report

Present findings in the conversation using this format:

```markdown
### Findings

- **[Blocker|High|Medium|Low]** `path/to/file.hpp:LINE` `[category]` — Concrete failure mechanism, exact interleaving or edge input, and minimal fix.

### Checked and cleared

- Complex invariants inspected and verified safe (for example, seqlock barrier pairing, DAG lock ordering, or attach-time bounds checks).

### Missing verification

- Sanitizer, multi-process, or standalone-header checks that still need to run on Linux.
```

Category tags: `[concurrency]`, `[crash-safety]`, `[realtime]`, `[wire-layout]`, `[api-contract]`, `[build-wiring]`, `[test-integrity]`, `[docs-sync]`.

Done when findings, cleared invariants, and remaining verification gaps are reported clearly with clickable file links.
