# miniAWARCH Documentation Map and Terminology

Consult during `miniawarch-docs-sync`. Authoritative prose and layering rules live in `AGENTS.md`.

## Tier 1: Entry and user-facing documents

State capabilities, workflows, and real limits. Link to `docs/design/` for internals.

| English | Simplified Chinese | Scope and update trigger |
| --- | --- | --- |
| `README.md` | `docs/README.zh_CN.md` | Overview, what it can and cannot do, quickstart, target table, Jetson benchmark summary, roadmap |
| `docs/DEV_SETUP.md` | `docs/DEV_SETUP.zh_CN.md` | Toolchain setup, native/cross builds, install export, `PREEMPT_RT` permissions |
| `docs/PRD.md` | `docs/PRD.zh_CN.md` | Scope boundaries, numbered `R-*` requirements and statuses, acceptance criteria, release phases |
| `benchmark/README.md` | — | S1-S5 multi-framework benchmark reproduction commands and harness scope |
| `skills/README.md` | — | Repository Agent Skills index and install instructions |
| `CHANGELOG.md` | `docs/CHANGELOG.zh_CN.md` | `[Unreleased]` (`Added`, `Changed`, `Removed`, `Fixed`) in Keep a Changelog format |
| `.todo` | `docs/zh_CN.todo` | Active engineering backlog and phase milestones in Todo+ syntax |
| `CONTRIBUTING.md` | — | Contribution workflow, coding conventions, CI commands |

## Tier 2: Design and architecture documents

Document concrete symbols, memory layouts, atomic ordering, OS primitives, and tests at full technical depth.

| English | Simplified Chinese | Owning code areas |
| --- | --- | --- |
| `docs/design/README.md` | `docs/design/README.zh_CN.md` | Layer graph, full source map table, cross-layer invariants, GoogleTest verification table |
| `docs/design/osal.md` | `docs/design/osal.zh_CN.md` | `include/miniawarch/osal/*`, `impl/osal/*`, `include/miniawarch/hal/*`, `impl/hal/*` |
| `docs/design/utils.md` | `docs/design/utils.zh_CN.md` | `include/miniawarch/utils/*`, `impl/utils/*` |
| `docs/design/comm-ipc.md` | `docs/design/comm-ipc.zh_CN.md` | `miniawarch-comm-ipc`, `miniawarch-comm-web`, `miniawarch-comm-msgs`, `tools/fbs_traits_gen.cpp` |
| `docs/design/comm-synchronizer.md` | `docs/design/comm-synchronizer.zh_CN.md` | `comm/base_synchronizer.hpp`, `comm/ipc/seam_synchronizer.hpp`, `latest_time_synchronizer.hpp` |
| `docs/design/core.md` | `docs/design/core.zh_CN.md` | `include/miniawarch/core/*`, `impl/core/*` |
| `docs/design/template.md` | `docs/design/template.zh_CN.md` | Canonical structure for proposing new modules or wire-protocol changes |

## Locked English-Chinese terminology

Use these exact Chinese terms across every `.zh_CN.md` file:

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

## Audit checklist

- [ ] EN and `.zh_CN.md` files updated in the same pass with matching headings, tables, requirement IDs, numbers, and status labels.
- [ ] Tier 1 files stay free of internal struct fields, private nested types, and low-level syscall inventories.
- [ ] Tier 2 files cite exact `include/miniawarch/` paths, `static_assert` invariants, and `test/*.cpp` suites, and ground design rationale in real constraints, failures, or git history.
- [ ] Prose conforms to `AGENTS.md` (`## Documentation` and `## Language`), `unslop`, `technical-writing`, `humanizer-zh`, and `no-negative-echo`.
- [ ] Mermaid node labels containing parentheses or brackets are quoted and contain zero HTML tags.
- [ ] LF line endings, single trailing newline, balanced code fences, valid relative links and `#anchor` fragments, and clean `git diff --check`.
