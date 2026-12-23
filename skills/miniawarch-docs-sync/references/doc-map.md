# miniAWARCH Documentation Map & Terminology

Consult during `miniawarch-docs-sync`. Authoritative rules live in `AGENTS.md`.

## Tier 1: Entry & User-Facing Documents

Write at the capability, workflow, and practical-boundary level. Link to `docs/design/` for internals.

| English | Simplified Chinese | Scope & update trigger |
| --- | --- | --- |
| `README.md` | `docs/README.zh_CN.md` | Project overview, highlights & limits, quickstart, target architecture table, roadmap |
| `docs/DEV_SETUP.md` | `docs/DEV_SETUP.zh_CN.md` | Toolchain setup, native/cross builds, install export, `PREEMPT_RT` permissions |
| `docs/PRD.md` | `docs/PRD.zh_CN.md` | Scope boundaries, numbered `R-*` requirements & statuses, acceptance criteria, release phases |
| `CHANGELOG.md` | — | `[Unreleased]` (`Added`, `Changed`, `Removed`, `Fixed`) in Keep a Changelog format |
| `CONTRIBUTING.md` | — | Contribution workflow, coding conventions, CI commands |

## Tier 2: Design & Architecture Documents

Write at full technical depth (concrete symbols, memory layouts, atomic ordering, OS primitives, tests).

| English | Simplified Chinese | Owning code areas |
| --- | --- | --- |
| `docs/design/README.md` | `docs/design/README.zh_CN.md` | Layer graph, full source map table, cross-layer invariants, GoogleTest verification table |
| `docs/design/osal.md` | `docs/design/osal.zh_CN.md` | `include/miniawarch/osal/*`, `impl/osal/*`, planned `hal/*` |
| `docs/design/utils.md` | `docs/design/utils.zh_CN.md` | `include/miniawarch/utils/*`, `impl/utils/*` |
| `docs/design/comm-ipc.md` | `docs/design/comm-ipc.zh_CN.md` | `comm/layout.hpp`, `serializer.hpp`, `blackboard.hpp`, `base_publisher/subscriber.hpp`, `comm/ipc/publisher/subscriber.hpp`, `comm/msg/*.fbs`, `tools/fbs_traits_gen.cpp` |
| `docs/design/comm-synchronizer.md` | `docs/design/comm-synchronizer.zh_CN.md` | `comm/base_synchronizer.hpp`, `comm/ipc/seam_synchronizer.hpp`, `latest_time_synchronizer.hpp` |
| `docs/design/template.md` | `docs/design/template.zh_CN.md` | Canonical structure for proposing new modules or wire-protocol changes |

## Locked English–Chinese Terminology

Use these exact Chinese translations consistently across every `.zh_CN.md` document:

| English term | Locked Chinese term |
| --- | --- |
| Topic | 话题 |
| Publisher | 发布者 |
| Subscriber | 订阅者 |
| WaitSet | 等待集 |
| Pivot channel | 枢轴通道 |
| Schema | Schema |
| Magic number | 魔数 |
| CPU affinity | CPU 亲和性 |
| Prefault | 预触页 |
| Central broker daemon | 中心代理进程 |
| Force terminate (`SIGKILL`) | 强制终止 |
| Thread memory | 线程内存 |

## Audit Checklist

- [ ] EN and `.zh_CN.md` files updated in the same change with matching headings, tables, requirement IDs, and status labels.
- [ ] Tier 1 documents stay free of internal struct fields, private nested types, and low-level syscall inventories.
- [ ] Tier 2 documents cite exact `include/miniawarch/` paths, `static_assert` invariants, and `test/*.cpp` suites.
- [ ] All Chinese and English prose conforms to `AGENTS.md` (`## Documentation` and `## Language`), `humanizer` / `humanizer-zh`, and `no-negative-echo`.
- [ ] Mermaid node labels containing parentheses or brackets are quoted and contain zero HTML tags.
- [ ] LF line endings, single trailing newline, balanced code fences, valid relative paths and `#anchor` fragments, and clean `git diff --check`.
