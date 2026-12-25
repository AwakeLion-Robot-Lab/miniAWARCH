# miniAWARCH Agent Skills

Repository-scoped [Agent Skills](https://agentskills.io/specification) for exploring, designing, auditing, and documenting `miniAWARCH`.

## Available skills

| Skill | Use when | Entry point |
| --- | --- | --- |
| `miniawarch-explore` | Tracing live architecture, cross-process data or crash paths, or commit-backed design rationale | [miniawarch-explore/SKILL.md](miniawarch-explore/SKILL.md) |
| `miniawarch-design-module` | Designing or changing a core module, public header, or FlatBuffers schema under `include/miniawarch/` | [miniawarch-design-module/SKILL.md](miniawarch-design-module/SKILL.md) |
| `miniawarch-rt-review` | Auditing a diff, branch, PR, benchmark, or file for real-time, concurrency, crash, and wire-layout defects | [miniawarch-rt-review/SKILL.md](miniawarch-rt-review/SKILL.md) |
| `miniawarch-docs-sync` | Updating or auditing bilingual English and Simplified Chinese documentation across entry and design tiers | [miniawarch-docs-sync/SKILL.md](miniawarch-docs-sync/SKILL.md) |
| `miniawarch-paper-figures` | Designing, generating, and auditing publication-grade communication architecture and benchmark SVG figures (EN and ZH pairs) | [miniawarch-paper-figures/SKILL.md](miniawarch-paper-figures/SKILL.md) |

## Workflow

1. Run `miniawarch-explore` to trace live declarations, implementations, tests, and git history before touching an unfamiliar subsystem.
2. Run `miniawarch-design-module` before adding or changing public headers under `include/miniawarch/` so data shapes, shared-state ownership, and generality gates are settled first.
3. Run `miniawarch-rt-review` on the resulting diff before committing or opening a pull request.
4. Run `miniawarch-docs-sync` to keep entry docs, `docs/design/` pairs, and `CHANGELOG.md` synchronized.
5. Run `miniawarch-paper-figures` whenever updating benchmark charts or architecture SVGs under `docs/assets/diagrams/`.

When `pstack` is installed alongside these skills, each skill maps directly onto its matching general workflow: `miniawarch-explore` pairs with `how` and `why`, `miniawarch-design-module` pairs with `architect` and `arena`, `miniawarch-rt-review` pairs with `interrogate` and `benchmark-checklist`, and `miniawarch-docs-sync` pairs with `unslop` and `technical-writing`.

## Installation

Install with the [skills CLI](https://github.com/vercel-labs/skills):

```bash
npx skills add AwakeLion-Robot-Lab/miniAWARCH
```

For clients scanning `.agents/skills/` or `.claude/skills/` inside a local checkout (both paths are gitignored), symlink or copy the subdirectories from `skills/` into that directory.
