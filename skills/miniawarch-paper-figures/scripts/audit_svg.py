import math
import pathlib
import re
import sys
import xml.etree.ElementTree as ET

SVG_NS = "http://www.w3.org/2000/svg"
HEX_RE = re.compile(r"^#([0-9a-fA-F]{6})$")
CLASS_FILL_RE = re.compile(r"\.([a-zA-Z0-9_-]+)\s*\{([^}]*)\}")
PROP_RE = re.compile(r"([a-zA-Z-]+)\s*:\s*([^;]+)")


def srgb_to_linear(channel: int) -> float:
    c = channel / 255.0
    return c / 12.92 if c <= 0.03928 else ((c + 0.055) / 1.055) ** 2.4


def relative_luminance(hex_color: str) -> float:
    m = HEX_RE.match(hex_color.strip())
    if not m:
        return 0.0
    v = m.group(1)
    r = srgb_to_linear(int(v[0:2], 16))
    g = srgb_to_linear(int(v[2:4], 16))
    b = srgb_to_linear(int(v[4:6], 16))
    return 0.2126 * r + 0.7152 * g + 0.0722 * b


def contrast_ratio(hex_a: str, hex_b: str = "#FFFFFF") -> float:
    l1 = relative_luminance(hex_a)
    l2 = relative_luminance(hex_b)
    hi, lo = max(l1, l2), min(l1, l2)
    return (hi + 0.05) / (lo + 0.05)


def parse_translate(transform: str) -> tuple[float, float]:
    if not transform:
        return (0.0, 0.0)
    dx, dy = 0.0, 0.0
    for m in re.finditer(r"translate\(\s*([-0-9.]+)(?:[\s,]+([-0-9.]+))?\s*\)", transform):
        dx += float(m.group(1))
        dy += float(m.group(2)) if m.group(2) is not None else 0.0
    return (dx, dy)


def estimate_text_width(text: str, font_size: float, is_mono: bool) -> float:
    width = 0.0
    for ch in text:
        code = ord(ch)
        if code >= 0x2E80:
            width += font_size * 0.98
        elif ch in "ilI1|!.,:;'` ":
            width += font_size * (0.58 if is_mono else 0.30)
        elif ch in "MW@#%&":
            width += font_size * (0.64 if is_mono else 0.85)
        else:
            width += font_size * (0.60 if is_mono else 0.54)
    return width


def parse_styles(root: ET.Element) -> dict[str, dict[str, str]]:
    styles: dict[str, dict[str, str]] = {}
    for el in root.iter():
        if el.tag.endswith("style") and el.text:
            for m in CLASS_FILL_RE.finditer(el.text):
                cls = m.group(1)
                props = {}
                for pm in PROP_RE.finditer(m.group(2)):
                    props[pm.group(1).strip()] = pm.group(2).strip()
                styles[cls] = props
    return styles


def audit_file(path: pathlib.Path) -> tuple[list[str], list[str]]:
    errors: list[str] = []
    warnings: list[str] = []
    raw = path.read_text(encoding="utf-8")

    if "@import" in raw or "fonts.googleapis.com" in raw:
        errors.append("Remote webfont import found; keep SVG strictly offline")
    if "\u03bc" in raw:
        errors.append("Greek Mu U+03BC found; standardize microsecond unit to Micro Sign U+00B5 (µ)")
    if re.search(r"[\U0001F300-\U0001FAFF]", raw):
        errors.append("Emoji glyph found; use vector primitives instead")

    try:
        root = ET.fromstring(raw)
    except ET.ParseError as exc:
        return ([f"Invalid XML: {exc}"], warnings)

    vb = root.attrib.get("viewBox", "")
    vb_parts = [float(x) for x in vb.split()] if vb else []
    if len(vb_parts) != 4:
        errors.append("Missing or malformed viewBox attribute")
        return (errors, warnings)
    vx, vy, vw, vh = vb_parts

    has_title = any(el.tag.endswith("title") and (el.text or "").strip() for el in root)
    has_desc = any(el.tag.endswith("desc") and (el.text or "").strip() for el in root)
    if not has_title or not has_desc:
        errors.append("Missing <title> or <desc> accessibility metadata")

    for el in root.iter():
        tag = el.tag.split("}")[-1]
        if tag in ("pattern", "filter", "linearGradient", "radialGradient"):
            errors.append(f"Disallowed decorative element <{tag}> found")

    styles = parse_styles(root)
    text_boxes: list[tuple[float, float, float, float, str]] = []

    def walk(node: ET.Element, ox: float, oy: float, inherited_cls: str, inherited_anchor: str) -> None:
        dx, dy = parse_translate(node.attrib.get("transform", ""))
        cx, cy = ox + dx, oy + dy
        tag = node.tag.split("}")[-1]
        cls = node.attrib.get("class", inherited_cls)
        anchor = node.attrib.get("text-anchor", inherited_anchor)

        # 检查几何元素是否越出 viewBox
        if tag == "rect":
            x = float(node.attrib.get("x", "0")) + cx
            y = float(node.attrib.get("y", "0")) + cy
            w = float(node.attrib.get("width", "0"))
            h = float(node.attrib.get("height", "0"))
            if x < vx - 0.5 or y < vy - 0.5 or x + w > vx + vw + 0.5 or y + h > vy + vh + 0.5:
                errors.append(f"<rect> protrudes outside viewBox: ({x:.1f},{y:.1f},{w:.1f}x{h:.1f})")
        elif tag == "text":
            txt = "".join(node.itertext()).strip()
            if txt and "transform" not in node.attrib:
                x = float(node.attrib.get("x", "0")) + cx
                y = float(node.attrib.get("y", "0")) + cy
                font_size = 11.0
                fill_hex = None
                is_mono = "mono" in cls.split()
                for c in cls.split():
                    if c in styles:
                        if "font-size" in styles[c]:
                            font_size = float(styles[c]["font-size"].replace("px", "").strip())
                        if "fill" in styles[c]:
                            fill_hex = styles[c]["fill"]
                if "font-size" in node.attrib:
                    font_size = float(node.attrib["font-size"].replace("px", "").strip())
                if "fill" in node.attrib:
                    fill_hex = node.attrib["fill"]
                if fill_hex and HEX_RE.match(fill_hex):
                    ratio = contrast_ratio(fill_hex, "#FFFFFF")
                    if ratio < 3.0:
                        errors.append(f"Low text contrast {ratio:.2f}:1 ({fill_hex}) on '{txt[:32]}'")

                tw = estimate_text_width(txt, font_size, is_mono)
                if anchor == "middle":
                    x0, x1 = x - tw / 2.0, x + tw / 2.0
                elif anchor == "end":
                    x0, x1 = x - tw, x
                else:
                    x0, x1 = x, x + tw
                y0, y1 = y - font_size * 0.78, y + font_size * 0.22

                if x0 < vx - 2.0 or x1 > vx + vw + 2.0 or y0 < vy - 2.0 or y1 > vy + vh + 2.0:
                    errors.append(
                        f"Text outside viewBox [{x0:.1f}..{x1:.1f}, {y0:.1f}..{y1:.1f}]: '{txt[:40]}'"
                    )
                text_boxes.append((x0, y0, x1, y1, txt))
        elif tag in ("polyline", "line"):
            stroke = node.attrib.get("stroke", "")
            sw = float(node.attrib.get("stroke-width", "1.0"))
            # 仅检查数据曲线（线宽 >= 1.5px）的图形对比度
            if sw >= 1.5 and HEX_RE.match(stroke):
                ratio = contrast_ratio(stroke, "#FFFFFF")
                if ratio < 3.0:
                    errors.append(f"Low data-line contrast {ratio:.2f}:1 ({stroke})")

        for child in node:
            walk(child, cx, cy, cls, anchor)

    walk(root, 0.0, 0.0, "", "start")

    # 检查任意两段文本是否存在明显重叠（容忍 1.5px 估算误差）
    for i in range(len(text_boxes)):
        ax0, ay0, ax1, ay1, atxt = text_boxes[i]
        for j in range(i + 1, len(text_boxes)):
            bx0, by0, bx1, by1, btxt = text_boxes[j]
            ox = min(ax1, bx1) - max(ax0, bx0)
            oy = min(ay1, by1) - max(ay0, by0)
            if ox > 2.5 and oy > 2.5:
                errors.append(
                    f"Text overlap ({ox:.1f}x{oy:.1f}px): '{atxt[:28]}' vs '{btxt[:28]}'"
                )

    return (errors, warnings)


def main() -> int:
    if len(sys.argv) < 2:
        print("Usage: audit_svg.py <file1.svg> [file2.svg ...]")
        return 2

    total_errors = 0
    for arg in sys.argv[1:]:
        path = pathlib.Path(arg)
        errors, warnings = audit_file(path)
        print(f"=== {path.as_posix()} ===")
        for w in warnings:
            print(f"  WARN: {w}")
        for e in errors:
            print(f"  FAIL: {e}")
        if not errors:
            print("  PASS (0 error(s))")
        total_errors += len(errors)

    print(f"Summary: {len(sys.argv) - 1} file(s) checked, {total_errors} error(s).")
    return 1 if total_errors > 0 else 0


if __name__ == "__main__":
    sys.exit(main())
