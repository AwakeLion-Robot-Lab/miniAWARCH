---
name: miniawarch-docs-sync
description: Update, author, or audit miniAWARCH bilingual English and Simplified Chinese documentation across README, PRD, CHANGELOG, and docs/design/. Use after code, wire-protocol, or roadmap changes, when adding a design document from template, or when checking bilingual parity, audience layering, terminology, and Markdown links.
license: Apache-2.0
---

# Sync and Audit miniAWARCH Documentation

Keep `miniAWARCH` documentation accurate, audience-layered, bilingual, and free of stale references. Read `AGENTS.md` (`## Documentation` and `## Language`) before editing any prose.

## Step 1: Map code changes to affected documents

Inspect the diff or target area and load [references/doc-map.md](references/doc-map.md) to select only the documents whose layer changed:

- **Internal bug fix or refactor with unchanged interface and layout**: zero doc updates required (unless an existing doc stated incorrect behavior).
- **New or changed user-visible capability, build/install behavior, or requirement status**: update Tier 1 (`CHANGELOG.md`, `docs/PRD.md` + `PRD.zh_CN.md`, and `README.md` + `docs/README.zh_CN.md` when architecture/roadmap changed) plus Tier 2 (`docs/design/`).
- **New module, wire-protocol change, or new test suite**: update `docs/design/README.md` + `README.zh_CN.md` (source map & verification table), the owning `docs/design/<area>.md` + `<area>.zh_CN.md` (or scaffold a new pair from `docs/design/template.md` + `template.zh_CN.md`), and `.todo`.

Done when the exact list of affected EN/ZH file pairs is pinned.

## Step 2: Apply audience-layered abstraction

Write each file strictly at its reader's layer (`AGENTS.md` `## Documentation`):

- **Tier 1 — Entry and user-facing docs** (`README.md`, `docs/README.zh_CN.md`, `docs/DEV_SETUP*.md`, `docs/PRD*.md`, `CHANGELOG.md`): state observable behavior, platform requirements, and practical limits in direct engineering prose. Reserve concrete code identifiers for runnable snippets, build/install commands, and public entry points; link to `docs/design/` for internal types, struct layouts, and OS syscalls.
- **Tier 2 — Design and review docs** (`docs/design/*.md`, header Doxygen comments): document internal architecture, concrete classes and nested types, byte offsets, atomic ordering, OS primitives, fault sequences, and test coverage at full technical depth.
- **Layout clarity**: let tables, headings, and concise Mermaid diagrams carry structure; omit redundant secondary labels and introductory/concluding recaps.

Done when every edit matches its document tier with zero duplicated implementation inventories across tiers.

## Step 3: Enforce bilingual parity, terminology, and clean prose

Edit English and `.zh_CN.md` pairs in the same pass:

1. Verify section counts, tables, requirement IDs, code examples, and status flags match across each EN/ZH pair.
2. Apply the locked Chinese terminology table in [references/doc-map.md](references/doc-map.md) (`话题`, `发布者`, `订阅者`, `等待集`, `枢轴通道`, `Schema`, `魔数`, `CPU 亲和性`, `预触页`, `强制终止`, `线程内存`).
3. Apply `AGENTS.md` (`## Language`), `humanizer` / `humanizer-zh`, and `no-negative-echo`: state accepted facts directly, preserve complete Chinese vocabulary, and describe only the final design with zero residual commentary about prior drafts.
4. Follow Azure Markdown formatting (GitHub-style alerts `> [!NOTE]` / `> [!WARNING]` never nested or consecutive; Mermaid diagrams limited to supported types with quoted labels containing parentheses/brackets and zero HTML tags).

Done when every updated EN/ZH pair is aligned in facts, terminology, and prose discipline.

## Step 4: Verify formatting, links, and anchors

Run static checks across all modified Markdown files before finishing:

- Verify LF line endings, single trailing newline, zero tabs, and zero trailing whitespace (`git diff --check`).
- Verify every fenced code block is balanced and every relative link resolves to an existing file on disk.
- Verify every `#heading-anchor` link matches an actual heading in the target EN or ZH file.
- Verify zero forbidden Chinese wording or untranslated drift in `.zh_CN.md` files.

Done when all link, anchor, encoding, and prose checks pass with zero errors.
