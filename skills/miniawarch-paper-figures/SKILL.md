---
name: miniawarch-paper-figures
description: Design, generate, and audit publication-grade communication architecture and benchmark SVG figures for miniAWARCH (EN and ZH pairs). Synthesizes OSDI/SOSP/IEEE/Nature visual hygiene: pure white canvas, despined axes, CVD- and grayscale-safe redundant encoding (color + dash + marker), direct endpoint labels, and deterministic geometry/contrast verification via scripts/audit_svg.py. Use when creating or optimizing benchmark charts, latency/fan-out plots, or technical diagrams under docs/assets/diagrams/.
license: Apache-2.0
---

# Author and audit publication-grade miniAWARCH figures

Read [references/figure-tokens.md](references/figure-tokens.md) before authoring or editing any SVG under `docs/assets/diagrams/`.

## 1. Lock data provenance and message first

1. Read raw benchmark tables, benchmark source code (`benchmark/`), or header layouts before plotting. Never invent, round inconsistently, or hand-smooth measured numbers.
2. State one concrete takeaway per panel and verify every encoded mark against the source numbers (payload size, sample count, unit, percentile definition, and contention or drop caveats).
3. Keep EN (`<name>.svg`) and Simplified Chinese (`<name>.zh_CN.svg`) pairs synchronized from the same coordinate generator so geometry and numbers stay identical across languages.

## 2. Draw a journal figure, not a web dashboard

Apply these layout rules from [references/figure-tokens.md](references/figure-tokens.md):

1. **Pure white canvas**: `#FFFFFF` background with zero dot grids, zero rounded grey cards, zero drop shadows, zero gradients, and zero floating chips covering plot space.
2. **Despined axes and quiet reference hairlines**: draw left and bottom `#1E293B` axes (`1.2px`) with outward tick marks (`4px`) and light `#E5E7EB` grid hairlines (`0.75px`) behind data. Keep structural dividers thin and dashed (`#CBD5E1`).
3. **Layout-first hierarchy (`AGENTS.md`)**: place bold upright panel letters `(a)`, `(b)`, `(c)` flush top-left of each panel with a short title. Omit figure subtitles, panel subtitles, in-plot prose callouts, and multi-line footers; keep testbed and methodology text in surrounding Markdown documents so the layout, axes, and direct values do the explaining.
4. **Frameless shared legend + direct labels**: place one compact frameless legend strip under the header rule with concise tokens (`p50`, `p99`, `p99.9`), and label curve endpoints or horizontal bars directly.
5. **Redundant CVD- and grayscale-safe encoding**: pair every system hue with a unique line dash pattern and a unique marker shape; give focal `miniAWARCH` the darkest chromatic stroke (`#005A9E`, solid `2.6px`, filled circle with white halo) drawn last on top. Connect `p99` bars to `p99.9` diamond markers with a thin whisker hairline.
6. **4px structural grid and offline fonts**: align panel origins, margins, and row pitches to multiples of 4px; emit system offline sans/mono font lists with zero remote `@import` webfonts and zero Type-3-risk Unicode glyphs (use `µs` U+00B5, never Greek `μs` U+03BC).

## 3. Author cleanly and run the deterministic gate

Edit EN and ZH SVGs directly with file-editing tools using exact coordinates computed from the raw dataset, then run the bundled stdlib auditor on every updated file:

```bash
python3 skills/miniawarch-paper-figures/scripts/audit_svg.py docs/assets/diagrams/<name>.svg
python3 skills/miniawarch-paper-figures/scripts/audit_svg.py docs/assets/diagrams/<name>.zh_CN.svg
```

Fix every reported error (XML structure, `viewBox` overflow, text overlap, WCAG contrast below `3.0:1`, banned dashboard patterns, or inconsistent microsecond glyphs) until the auditor exits with code `0` and `0 error(s)`.
