# Publication-Grade Figure Tokens (`miniawarch-paper-figures`)

Unified visual tokens synthesized from systems and robotics publication standards (`LKCY23/paperfig`, `narenp12/figure-gate`, `Wavelix/claude-figure-skill`, `TAO-QKV/Icarus-Figures`).

## 1. Canvas, typography, and structural grid

- **Canvas**: pure white `#FFFFFF` (no dot-grid pattern, no tinted card boxes, no shadows, no gradients).
- **Structural grid**: panel origins, widths, margins, and bar row pitches use multiples of `4px`.
- **Offline font stacks**:
  - English sans: `"Helvetica Neue", Helvetica, Arial, "Segoe UI", "DejaVu Sans", sans-serif`
  - Simplified Chinese sans: `"PingFang SC", "Microsoft YaHei", "Noto Sans CJK SC", "Helvetica Neue", Arial, sans-serif`
  - Monospace (ticks and numeric values): `"Cascadia Code", "JetBrains Mono", Consolas, "SF Mono", "DejaVu Sans Mono", monospace`
- **Minimum readable sizes** (at `1280px` figure width):
  - Figure title: `18px` (`700`, `#0F172A`)
  - Panel label `(a)` + short title: `13px` (`700`, `#0F172A`)
  - Legend labels: `10.5px–10.8px` (`#1E293B`)
  - Axis ticks / direct data values / row labels: `10px–10.8px` (`#334155` / `#0F172A`)
  - Omit figure subtitles, panel subtitles, in-plot prose callouts, and footer paragraphs per `AGENTS.md`.
- **Microsecond glyph**: always use Micro Sign `µs` (`U+00B5`), never Greek Mu `μs` (`U+03BC`).

## 2. Multi-framework IPC palette (CVD-safe, grayscale-safe, WCAG >= 4.1:1)

Every series carries a unique `(Hue, Line Dash, Marker Shape)` triple so plots stay unambiguous under deuteranopia, protanopia, and grayscale printing.

| Series | Primary Hex | Contrast on `#FFFFFF` | Tint (`p99` fill) | Line Style | Marker Shape | Role |
| --- | --- | --- | --- | --- | --- | --- |
| `miniAWARCH` | `#005A9E` | `7.15:1` | `#BFDBFE` | Solid `2.6px` (top z-order) | Filled circle (`r=4.0`, white halo) | Focal system (`Ours`) |
| `iceoryx2 v0.11.0` | `#008B74` | `4.19:1` | `#99F6E4` | Long dash `7 3` (`2.0px`) | Filled square (`6.4×6.4`, white halo) | Zero-copy SHM peer |
| `HORUS v0.4.1` | `#7B3F8F` | `6.66:1` | `#E9D5FF` | Dash-dot `7 2.5 1.8 2.5` (`2.0px`) | Up triangle (`▲`, white halo) | Robotics SHM peer |
| `ROS 2 FastDDS Loan` | `#C84B31` | `4.86:1` | `#FED7AA` | Short dash `4 2.5` (`2.0px`) | Diamond (`◆`, white halo) | DDS DataSharing baseline |
| `ROS 2 FastDDS` | `#B45309` | `5.02:1` | `#FDE68A` | Dotted `2 2.5` (`1.9px`) | Hollow square (`#FFFFFF` fill) | Default DDS baseline |
| `ROS 2 CycloneDDS` | `#9D174D` | `8.17:1` | `#FBCFE8` | Dash-dot-dot `6 2 1.5 2 1.5 2` (`1.7px`) | Down triangle (`▼`) | Alternative DDS baseline |
| `AF_UNIX` / `pthread_rwlock` | `#57534E` | `7.55:1` | `#D6D3D1` | Medium dash `5 3` (`1.6px`) | Hollow circle (`#FFFFFF` fill) | OS IPC / lock baseline |
| `raw_shm_seqlock` | `#64748B` | `4.76:1` | — | Thin reference dash `3.5 3` (`1.3px`) | None | Hardware floor reference |

## 3. Stacked encode/decode palette (lightness-separated for grayscale print)

| Segment | Fill Hex | Stroke Hex | Contrast on `#FFFFFF` | Grayscale Luminance |
| --- | --- | --- | --- | --- |
| Encode | `#005A9E` | `#004578` | `7.15:1` | Dark (`0.10`) |
| Decode / Zero-Copy Verify + Read | `#D97706` | `#92400E` | `3.19:1` | Medium-light (`0.27`) |
| Selected default row accent band | `#EFF6FF` | `#005A9E` (`2.5px` left tick) | — | Subtle paper tint |

## 4. Percentile and uncertainty encoding

- **`p50` solid bar**: filled with the system's primary hex color.
- **`p99` range extension**: filled with the system's light tint and a `0.8px` matching primary border so edges stay crisp in print.
- **`p99.9` tail marker**: thin `1.2px` horizontal whisker line from the right edge of `p99` to a filled diamond marker at `p99.9`.
- **Single-point secondary metric (`SubReadOnly p50`)**: dark ink `#0F172A` filled circle (`r=3.8`) with `1.2px` white knockout halo overlaid on the end-to-end bar.

## 5. Hard bans checked by `scripts/audit_svg.py`

1. No `<pattern>` dot-grid backgrounds, `<filter>` drop shadows, or `<linearGradient>` / `<radialGradient>` fills.
2. No remote `@import` or webfont URLs.
3. No element or estimated text bounding box protruding outside `viewBox`.
4. No overlapping `<text>` labels inside the same panel.
5. No data strokes or body text below WCAG `3.0:1` contrast against `#FFFFFF`.
6. No Greek Mu `μ` (`U+03BC`) where Micro Sign `µ` (`U+00B5`) is expected, and no emoji glyphs.
