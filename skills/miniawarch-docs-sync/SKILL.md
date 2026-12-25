---
name: miniawarch-docs-sync
description: Update, author, or audit miniAWARCH bilingual English and Simplified Chinese documentation across README, PRD, CHANGELOG, benchmark docs, and docs/design/. Use after code, wire-protocol, benchmark, or roadmap changes, or when checking bilingual parity, audience layering, terminology, and prose quality.
license: Apache-2.0
---

# Sync and audit miniAWARCH documentation

Read `AGENTS.md` (`## Documentation` and `## Language`) before editing any prose. Pair with `unslop` and `technical-writing` (for English) and `humanizer-zh` + `no-negative-echo` (for Chinese).

## 1. Map code changes to affected documents

Inspect the diff and load [references/doc-map.md](references/doc-map.md) to select only the files whose tier changed:

- **Internal refactor with unchanged interface, wire layout, and measured behavior**: skip doc edits unless an existing doc stated wrong behavior.
- **New or changed user-visible capability, build target, benchmark result, or requirement status**: update Tier 1 (`CHANGELOG.md`, `docs/PRD.md` + `PRD.zh_CN.md`, and `README.md` + `docs/README.zh_CN.md` when overview, benchmarks, or roadmap changed) plus Tier 2 (`docs/design/`).
- **New module, wire-protocol change, or new test suite**: update `docs/design/README.md` + `README.zh_CN.md`, the owning `docs/design/<area>.md` + `<area>.zh_CN.md` (or scaffold from `docs/design/template.md` + `template.zh_CN.md`), and `.todo`.

## 2. Enforce tier and Diataxis boundaries

- **Tier 1 (entry and user-facing)**: state observable capabilities, platform limits, benchmark conditions, and runnable commands in direct prose. Link to `docs/design/` for internal types, byte offsets, and OS syscalls.
- **Tier 2 (`docs/design/` and Doxygen)**: document concrete symbols, byte layouts, atomic ordering, OS primitives, fault sequences, and test suites at full technical depth.
- **Grounded design rationale**: every design rationale section in `docs/design/` must trace concrete failure modes, measured data, or git history (`why`), naming real constraints and numbers. Cut post-hoc boilerplate that lists finished conclusions without a concrete trigger.

## 3. Enforce bilingual parity, terminology, and unslopped prose

Edit English and `.zh_CN.md` pairs in the same pass:

1. Match headings, tables, requirement IDs, numbers, code snippets, and status flags across each EN/ZH pair.
2. Apply the locked Chinese terminology table in [references/doc-map.md](references/doc-map.md).
3. Cut AI tells across both languages: no em dashes, no filler transitions, no vague attributions, no generic intros or recaps, no unsolicited "not X, but Y" framing, and no residual commentary about earlier drafts (`no-negative-echo`).
4. Follow Azure Markdown formatting: never nest or stack `> [!NOTE]` / `> [!WARNING]` alerts consecutively; keep Mermaid diagrams to supported types with quoted labels for parentheses/brackets and zero HTML tags.

## 4. Verify formatting, links, and anchors

Run static checks on every modified Markdown file before finishing:

- Confirm LF line endings, single trailing newline, zero tabs, and zero trailing whitespace (`git diff --check`).
- Confirm every fenced code block is balanced, every relative path exists on disk, and every `#anchor` matches an actual heading in the target file.
- Confirm zero forbidden wording or untranslated drift in `.zh_CN.md` files.
