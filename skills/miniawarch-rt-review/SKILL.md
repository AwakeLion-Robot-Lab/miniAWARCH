---
name: miniawarch-rt-review
description: Adversarial read-only systems, concurrency, real-time, wire-layout, and benchmark audit for miniAWARCH diffs, branches, pull requests, or files. Use before committing or merging changes in osal, utils, comm, tools, benchmark, xmake.lua, or tests.
license: Apache-2.0
---

# Audit miniAWARCH changes

Perform a strict read-only engineering audit. Leave source files untouched unless the user explicitly asks to apply fixes. Pair with `interrogate` when multi-model adversarial verification is needed.

## 1. Scope the diff and read full context

1. Collect the target scope (`git diff`, `git diff --cached`, `git status --short`, commit range, or named files).
2. Read every modified file in full alongside its paired `.hpp` / `impl/*_impl.hpp`, callers, tests, and matching `docs/design/*.md`.
3. Load [references/audit-pillars.md](references/audit-pillars.md) and select every pillar matching the touched paths.

## 2. Audit and try to break the change

Check every applicable pillar in [references/audit-pillars.md](references/audit-pillars.md) plus `AGENTS.md` and `CONTRIBUTING.md`:

1. **Concurrency, atomics, and memory ordering**: release/acquire pairing, seqlock tear-freedom, generation/ABA validation, lock ordering.
2. **Shared-memory lifecycle, OFD locks, and crash boundaries**: magic publication order, `SIGKILL` vs `SIGSTOP`, `fork()` fd inheritance, surviving handle lifetime, odd-`seq` recovery, teardown races.
3. **Real-time hot path and shared-state discipline**: zero heap allocation, zero blocking mutexes or per-call `fcntl` syscalls on hot paths, 64-byte false-sharing isolation, `mlockall` stack/memory bounds.
4. **Wire layout, arithmetic, and narrowing**: `static_assert` coverage, overflow-checked sizing, 32-bit ARM narrowing, attach-time bounds checks, non-default-constructible POD reads.
5. **Public interface, concepts, and build wiring**: `AGENTS.md` core boundary isolation, `xmake.lua` target exports (`miniawarch-comm-ipc` vs `miniawarch-comm-web`), FlatBuffers traits constraints.
6. **Test, benchmark, and documentation integrity**: real tests with zero mocks, `fork()` teardown ordering, benchmark validity (pre-touch, error/retry counts, tuning parity, limiter), and EN/ZH doc parity.

## 3. Prove findings and drop false positives

Before keeping any candidate finding:

1. Search callers, constructors, and adjacent helpers for compensating synchronization, locks, `static_assert`s, or preconditions.
2. Skip pure formatting nitpicks already enforced by `.clang-format` unless they hide a semantic defect.
3. Whenever a Linux toolchain is available, run a targeted test, sanitizer, or compiler check to prove the failure directly. When runtime execution is unavailable, state the exact interleaving, input, or crash sequence and mark the finding as `static-only`.

## 4. Report findings

Output three sections with clickable file and line links:

```markdown
### Findings

- **[Blocker|High|Medium|Low]** `[proven|static-only]` `path/to/file.hpp:LINE` `[category]` : Concrete failure mechanism, exact input/interleaving/command, and minimal fix.

### Checked and cleared

- Complex invariants inspected and confirmed safe.

### Missing verification

- Sanitizer, multi-process, standalone-header, or benchmark checks not yet executed in this environment.
```

Category tags: `[concurrency]`, `[crash-safety]`, `[realtime]`, `[wire-layout]`, `[api-contract]`, `[build-wiring]`, `[test-integrity]`, `[benchmark]`, `[docs-sync]`.
