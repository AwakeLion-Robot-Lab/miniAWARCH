# miniAWARCH Agent Skills

Repository-scoped [Agent Skills](https://agentskills.io/specification) for reading, extending, auditing, and documenting `miniAWARCH`.

## Available skills

| Skill | Use when | Entry point |
| --- | --- | --- |
| `miniawarch-explore` | Exploring architecture, tracing cross-process data or crash paths, or onboarding to a layer | [miniawarch-explore/SKILL.md](miniawarch-explore/SKILL.md) |
| `miniawarch-design-module` | Proposing or implementing a core module, public interface, or FlatBuffers schema under `include/miniawarch/` | [miniawarch-design-module/SKILL.md](miniawarch-design-module/SKILL.md) |
| `miniawarch-rt-review` | Performing a read-only real-time, concurrency, memory-model, and wire-layout audit on a diff, branch, PR, or file | [miniawarch-rt-review/SKILL.md](miniawarch-rt-review/SKILL.md) |
| `miniawarch-docs-sync` | Updating or auditing bilingual English and Simplified Chinese documentation across entry and design tiers | [miniawarch-docs-sync/SKILL.md](miniawarch-docs-sync/SKILL.md) |

## Typical workflow

1. Start in an unfamiliar subsystem with `miniawarch-explore` to trace the live declaration, implementation, and test files.
2. Before modifying or adding core headers under `include/miniawarch/`, run `miniawarch-design-module` to pass the generality gates and pin layout and concurrency invariants.
3. Audit the resulting diff with `miniawarch-rt-review` before opening a pull request.
4. Keep entry-point and `docs/design/` pairs aligned with `miniawarch-docs-sync`.

## Installation and discovery

Install directly with the [skills CLI](https://github.com/vercel-labs/skills):

```bash
npx skills add AwakeLion-Robot-Lab/miniAWARCH
```

For clients scanning `.agents/skills/` or `.claude/skills/` inside a local checkout (both paths stay gitignored), symlink or copy the subdirectories from `skills/` into the client's local skills directory.
