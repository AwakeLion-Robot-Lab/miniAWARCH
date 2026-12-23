# Design Document Template

[English](template.md) | [简体中文](template.zh_CN.md)

A design document is a **living document** while a feature is designed and implemented. Details evolve as you prototype and measure on real hardware, so keep the document updated in the same pull request as the code. Reviewers can then read both the rationale and the implementation in one place.

Use this template as a practical guide and include the sections that fit your module. Let the layout do the explaining across tables and diagrams, and avoid unnecessary secondary labels or descriptions:

- Embed existing or draw.io-exported SVGs from `docs/assets/diagrams/` using `![Title](../assets/diagrams/<name>.svg)`.
- Use inline Mermaid diagrams (`flowchart`, `sequenceDiagram`, `stateDiagram-v2`) for call flows and state transitions, keeping node labels concise.

## Terminology

Define key terms used in this document in one concise sentence each.

- **Term A**: Short, concrete definition.
- **Term B**: Short, concrete definition.

## Overview

Give a clear pitch of the module:

- What capability does it provide?
- What concrete problem on a resource-constrained Linux robotics board does it solve?
- Where does the module boundary sit (what belongs in `include/miniawarch/` and what stays in board adapters or downstream applications)?

## Design Thinking

Walk the reader through how the design took shape so they can follow the engineering logic behind every trade-off. Organize this section around concrete questions you actually ran into:

1. **Start from a real field problem**: describe the exact scenario (for example, a `SIGKILL`-terminated subscriber holding a shared-memory slot, or a 1 kHz loop hitting page faults).
2. **Trace the first instinct and the wall it hits**: show what happens when you follow the obvious approach one step further (memory lifetime hazard, cache-line false sharing, syscall limit, or measured latency).
3. **Settle on the mechanism with evidence**: state the resulting abstraction, invariant, or wire format, backed by measurements or before/after tables when available.

## Requirements and Real-Time Boundaries

State concrete behavioral requirements and link them to numbered entries in [PRD.md](../PRD.md) (for example, `R-RT-01`, `R-COMM-02`).

- **R1 (Behavior)**: Describe the observable guarantee.
- **R2 (Real-time boundary)**: State explicitly which methods are lock-free, heap-free, and `noexcept`, and which cold-path methods throw typed exceptions on invalid input or syscall errors.
- **R3 (Failure isolation)**: Describe behavior under process termination, restart, saturation, or `EINTR`.

## Use Cases

| Scenario | Setup | Trigger | Expected behavior |
| --- | --- | --- | --- |
| `<Short scenario title>` | `<Initial state and configuration>` | `<Input event or action>` | `<Observable outcome>` |

## Usage and Public API

Show the header path, key types and signatures, and a minimal, self-contained C++20 snippet using the current `get*` / `set*` conventions. Document error and exception contracts concisely.

```cpp
// Minimal usage example showing the happy path and error handling
```

## Implementation and Memory / Wire Layout

Outline the internal architecture, memory or wire layout tables (including byte offsets, alignment, and magic constants), atomic memory ordering, and crash-recovery flow. Include SVG or Mermaid diagrams where they clarify ownership or timing.

## Verification

List how the design is proven in `test/test_<module>.cpp`:

- Compile-time `static_assert` and concept negative checks.
- Single-threaded boundary and error-path tests.
- Multi-thread and multi-process (`fork()`, `SIGKILL`, `SIGSTOP`) stress and recovery tests.
- Sanitizer coverage (Debug, Release, ASan + UBSan, and TSan).
