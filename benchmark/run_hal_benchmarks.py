import argparse
import csv
import json
import os
import platform
import re
import subprocess
import sys
from pathlib import Path

PEER_REPOS = {
    "c-periphery": (
        "https://github.com/vsergeev/c-periphery.git",
        "v2.5.2",
    ),
    "libgpiod": (
        "https://github.com/brgl/libgpiod.git",
        "v2.3.2",
    ),
    "asio": (
        "https://github.com/chriskohlhoff/asio.git",
        "asio-1-32-0",
    ),
}

CSV_FIELDS = (
    "scenario",
    "peripheral",
    "library",
    "operation",
    "param_size",
    "param_count",
    "samples",
    "min_ns",
    "p50_ns",
    "p95_ns",
    "p99_ns",
    "p999_ns",
    "max_ns",
    "mean_ns",
    "ops_per_sec",
    "alloc_calls",
    "alloc_bytes",
    "fd_delta",
    "minflt",
    "majflt",
    "nvcsw",
    "nivcsw",
    "errors",
    "note",
)

AUDIT_FIELDS = (
    "peripheral",
    "library",
    "handle_bytes",
    "ctor_alloc_calls",
    "ctor_alloc_bytes",
    "fd_delta",
    "hot_iters",
    "alloc_calls",
    "alloc_bytes",
    "feature_note",
)

LSCPU_RE = re.compile(r"Model name|Architecture|CPU\(s\):|Thread\(s\)|Core\(s\)|Cluster")


def run_capture(argv: list[str], cwd: Path | None = None) -> str:
    result = subprocess.run(
        argv,
        cwd=str(cwd) if cwd is not None else None,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        check=False,
    )
    if result.returncode != 0:
        return "unavailable"
    return result.stdout.strip()


def run_checked(argv: list[str], cwd: Path | None = None, env: dict[str, str] | None = None) -> str:
    print("+ " + " ".join(argv), flush=True)
    result = subprocess.run(
        argv,
        cwd=str(cwd) if cwd is not None else None,
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        check=False,
    )
    if result.returncode != 0:
        sys.stderr.write(result.stdout + "\n")
        raise RuntimeError(f"command failed ({result.returncode}): {' '.join(argv)}")
    return result.stdout


def read_first_line(path: str) -> str:
    p = Path(path)
    if not p.exists():
        return "unavailable"
    return p.read_text(encoding="utf-8", errors="ignore").replace("\x00", "").strip()


def is_safe_pwm_chip(chip: int) -> bool:
    chip_dir = Path(f"/sys/class/pwm/pwmchip{chip}")
    if not chip_dir.exists():
        return False
    if not os.access(chip_dir / "export", os.W_OK):
        return False
    dev_link = chip_dir / "device"
    if dev_link.exists():
        real = dev_link.resolve()
        if "tach" in str(real):
            return False
        for entry in real.iterdir():
            if "pwm-fan" in entry.name:
                return False
    return True


def detect_safe_pwm_chip(requested: int | None) -> int | None:
    if requested is not None:
        if not is_safe_pwm_chip(requested):
            raise RuntimeError(f"requested pwmchip{requested} is unavailable or unsafe")
        return requested
    pwm_root = Path("/sys/class/pwm")
    if not pwm_root.is_dir():
        return None
    chips = sorted(
        int(p.name.removeprefix("pwmchip"))
        for p in pwm_root.iterdir()
        if p.name.startswith("pwmchip") and p.name.removeprefix("pwmchip").isdigit()
    )
    for c in chips:
        if is_safe_pwm_chip(c):
            return c
    return None


def fetch_peers(peers_dir: Path) -> dict[str, Path]:
    peers_dir.mkdir(parents=True, exist_ok=True)
    paths: dict[str, Path] = {}
    for name, (url, tag) in PEER_REPOS.items():
        dst = peers_dir / f"{name}-{tag}"
        if not (dst / ".git").exists():
            run_checked(
                ["git", "clone", "--depth", "1", "--branch", tag, url, str(dst)]
            )
        paths[name] = dst
    return paths


def cpu_opt_flag() -> str:
    arch = platform.machine()
    return "-mcpu=native" if arch in ("aarch64", "arm64") else "-march=native"


def build_static_archive(
    cc: str,
    sources: list[Path],
    flags: list[str],
    obj_dir: Path,
    archive: Path,
) -> None:
    obj_dir.mkdir(parents=True, exist_ok=True)
    objs: list[str] = []
    for src in sources:
        obj = obj_dir / (src.stem + ".o")
        if not obj.exists() or obj.stat().st_mtime < src.stat().st_mtime:
            run_checked([cc, *flags, "-c", str(src), "-o", str(obj)])
        objs.append(str(obj))
    if archive.exists():
        archive.unlink()
    run_checked(["ar", "rcs", str(archive), *objs])


def build_all(repo_root: Path, scratch: Path) -> dict[str, Path]:
    peers_dir = scratch / "hal_peers"
    build_dir = scratch / "hal_build"
    build_dir.mkdir(parents=True, exist_ok=True)

    peers = fetch_peers(peers_dir)
    cperiph_dir = peers["c-periphery"]
    gpiod_dir = peers["libgpiod"]
    asio_dir = peers["asio"]
    cpu_flag = cpu_opt_flag()

    # 编译 c-periphery v2.5.2 静态库
    cperiph_srcs = [
        cperiph_dir / "src" / name
        for name in (
            "gpio.c",
            "gpio_cdev_v1.c",
            "gpio_cdev_v2.c",
            "gpio_sysfs.c",
            "spi.c",
            "pwm.c",
            "serial.c",
        )
    ]
    cperiph_lib = build_dir / "libcperiphery.a"
    build_static_archive(
        "gcc",
        cperiph_srcs,
        [
            "-O3",
            "-DNDEBUG",
            "-std=gnu11",
            cpu_flag,
            "-DPERIPHERY_GPIO_CDEV_SUPPORT=2",
            f"-I{cperiph_dir / 'src'}",
        ],
        build_dir / "obj_cperiph",
        cperiph_lib,
    )

    # 编译 libgpiod v2.3.2 C 核心库与 C++ 绑定静态库
    gpiod_c_srcs = [
        gpiod_dir / "lib" / name
        for name in (
            "chip.c",
            "chip-info.c",
            "edge-event.c",
            "info-event.c",
            "internal.c",
            "line-config.c",
            "line-info.c",
            "line-request.c",
            "line-settings.c",
            "misc.c",
            "request-config.c",
        )
    ]
    gpiod_c_lib = build_dir / "libgpiod.a"
    build_static_archive(
        "gcc",
        gpiod_c_srcs,
        [
            "-O3",
            "-DNDEBUG",
            "-std=gnu11",
            cpu_flag,
            "-D_GNU_SOURCE",
            '-DGPIOD_VERSION_STR="2.3.2"',
            '-DGPIOD_API_VERSION_STR="2.3.2"',
            "-fvisibility=hidden",
            f"-I{gpiod_dir / 'lib' / 'uapi'}",
            f"-I{gpiod_dir / 'include'}",
            f"-I{gpiod_dir / 'lib'}",
        ],
        build_dir / "obj_gpiod_c",
        gpiod_c_lib,
    )

    gpiod_cxx_srcs = [
        gpiod_dir / "bindings" / "cxx" / name
        for name in (
            "chip.cpp",
            "chip-info.cpp",
            "edge-event-buffer.cpp",
            "edge-event.cpp",
            "exception.cpp",
            "info-event.cpp",
            "internal.cpp",
            "line.cpp",
            "line-config.cpp",
            "line-info.cpp",
            "line-request.cpp",
            "line-settings.cpp",
            "misc.cpp",
            "request-builder.cpp",
            "request-config.cpp",
        )
    ]
    gpiod_cxx_lib = build_dir / "libgpiodcxx.a"
    build_static_archive(
        "g++",
        gpiod_cxx_srcs,
        [
            "-O3",
            "-DNDEBUG",
            "-std=c++20",
            cpu_flag,
            '-DGPIOD_VERSION_STR="2.3.2"',
            '-DGPIOD_API_VERSION_STR="2.3.2"',
            "-fvisibility=hidden",
            f"-I{gpiod_dir / 'include'}",
            f"-I{gpiod_dir / 'bindings' / 'cxx'}",
        ],
        build_dir / "obj_gpiod_cxx",
        gpiod_cxx_lib,
    )

    hal_src = repo_root / "benchmark" / "hal"
    common_cxx = [
        "g++",
        "-O3",
        "-DNDEBUG",
        "-std=c++20",
        cpu_flag,
        "-Wall",
        "-Wextra",
        f"-I{repo_root / 'include'}",
        f"-I{hal_src}",
        f"-isystem{cperiph_dir / 'src'}",
        f"-isystem{gpiod_dir / 'include'}",
        f"-isystem{gpiod_dir / 'bindings' / 'cxx'}",
        f"-isystem{asio_dir / 'asio' / 'include'}",
    ]
    wrap_ld = [
        "-Wl,--wrap=malloc",
        "-Wl,--wrap=calloc",
        "-Wl,--wrap=realloc",
    ]

    bins: dict[str, Path] = {}
    targets = [
        ("h1", hal_src / "bench_h1_uart.cpp", [str(cperiph_lib), "-lutil", "-lpthread", "-lrt"]),
        (
            "h2",
            hal_src / "bench_h2_gpio.cpp",
            [str(gpiod_cxx_lib), str(gpiod_c_lib), str(cperiph_lib), "-lpthread", "-lrt"],
        ),
        ("h3", hal_src / "bench_h3_spi.cpp", [str(cperiph_lib), "-lpthread", "-lrt"]),
        ("h4", hal_src / "bench_h4_pwm.cpp", [str(cperiph_lib), "-lpthread", "-lrt"]),
        (
            "h5",
            hal_src / "bench_h5_hal_audit.cpp",
            [str(gpiod_cxx_lib), str(gpiod_c_lib), str(cperiph_lib), "-lutil", "-lpthread", "-lrt"],
        ),
    ]
    for key, src, libs in targets:
        out_bin = build_dir / f"bench_{key}"
        run_checked([*common_cxx, str(src), *libs, *wrap_ld, "-o", str(out_bin)])
        bins[key] = out_bin

    # 编译 ASan + LSan + UBSan 验证门禁程序
    san_bin = build_dir / "bench_h5_sanitizer"
    run_checked(
        [
            "g++",
            "-O1",
            "-g",
            "-fno-omit-frame-pointer",
            "-std=c++20",
            "-fsanitize=address,leak,undefined",
            "-DHAL_BENCH_NO_ALLOC_WRAP",
            "-Wall",
            "-Wextra",
            f"-I{repo_root / 'include'}",
            f"-I{hal_src}",
            f"-isystem{cperiph_dir / 'src'}",
            f"-isystem{gpiod_dir / 'include'}",
            f"-isystem{gpiod_dir / 'bindings' / 'cxx'}",
            f"-isystem{asio_dir / 'asio' / 'include'}",
            str(hal_src / "bench_h5_hal_audit.cpp"),
            str(gpiod_cxx_lib),
            str(gpiod_c_lib),
            str(cperiph_lib),
            "-lutil",
            "-lpthread",
            "-lrt",
            "-o",
            str(san_bin),
        ]
    )
    bins["h5_san"] = san_bin
    return bins


def collect_env(
    repo_root: Path,
    results_dir: Path,
    gpio_chip: str,
    spi_device: str,
    pwm_chip: int | None,
    gpio_allow_output: bool,
) -> dict:
    board = read_first_line("/proc/device-tree/model")
    if board == "unavailable":
        board = read_first_line("/sys/devices/virtual/dmi/id/product_name")
    lscpu_raw = run_capture(["lscpu"])
    cpu_model = "\n".join(line for line in lscpu_raw.splitlines() if LSCPU_RE.search(line))
    env = {
        "git_sha": run_capture(["git", "-C", str(repo_root), "rev-parse", "--short", "HEAD"]),
        "git_full_sha": run_capture(["git", "-C", str(repo_root), "rev-parse", "HEAD"]),
        "board_model": board,
        "uname": run_capture(["uname", "-a"]),
        "kernel": run_capture(["uname", "-r"]),
        "arch": platform.machine(),
        "nproc": run_capture(["nproc"]),
        "cpu_model": cpu_model or "unavailable",
        "scaling_governor": read_first_line(
            "/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor"
        ),
        "scaling_cur_freq_khz": read_first_line(
            "/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq"
        ),
        "scaling_max_freq_khz": read_first_line(
            "/sys/devices/system/cpu/cpu0/cpufreq/scaling_max_freq"
        ),
        "preempt_rt_sysfs": read_first_line("/sys/kernel/realtime"),
        "gpp_version": run_capture(["g++", "--version"]).splitlines()[0],
        "peers": {k: tag for k, (_, tag) in PEER_REPOS.items()},
        "peripherals": {
            "uart": "openpty_termios2",
            "gpio_chip": gpio_chip if os.access(gpio_chip, os.R_OK | os.W_OK) else "unavailable",
            "gpio_allow_output": gpio_allow_output,
            "spi_device": spi_device if os.access(spi_device, os.R_OK | os.W_OK) else "unavailable",
            "pwm_chip": f"/sys/class/pwm/pwmchip{pwm_chip}" if pwm_chip is not None else "unavailable",
        },
    }
    (results_dir / "env_hal.json").write_text(json.dumps(env, indent=2) + "\n", encoding="utf-8")
    return env


def fmt_lat(ns_val: float) -> str:
    if ns_val >= 1_000_000.0:
        return f"{ns_val / 1_000_000.0:.2f} ms"
    if ns_val >= 10_000.0:
        return f"{ns_val / 1000.0:.2f} us"
    if ns_val >= 1_000.0:
        return f"{ns_val / 1000.0:.2f} us"
    return f"{ns_val:.1f} ns"


def parse_and_validate(csv_lines: list[str]) -> list[dict]:
    rows: list[dict] = []
    reader = csv.DictReader(csv_lines, fieldnames=CSV_FIELDS)
    for r in reader:
        row = {
            "scenario": r["scenario"],
            "peripheral": r["peripheral"],
            "library": r["library"],
            "operation": r["operation"],
            "param_size": int(r["param_size"]),
            "param_count": int(r["param_count"]),
            "samples": int(r["samples"]),
            "min_ns": float(r["min_ns"]),
            "p50_ns": float(r["p50_ns"]),
            "p95_ns": float(r["p95_ns"]),
            "p99_ns": float(r["p99_ns"]),
            "p999_ns": float(r["p999_ns"]),
            "max_ns": float(r["max_ns"]),
            "mean_ns": float(r["mean_ns"]),
            "ops_per_sec": float(r["ops_per_sec"]),
            "alloc_calls": int(r["alloc_calls"]),
            "alloc_bytes": int(r["alloc_bytes"]),
            "fd_delta": int(r["fd_delta"]),
            "minflt": int(r["minflt"]),
            "majflt": int(r["majflt"]),
            "nvcsw": int(r["nvcsw"]),
            "nivcsw": int(r["nivcsw"]),
            "errors": int(r["errors"]),
            "note": r["note"],
        }
        if row["samples"] <= 0:
            raise RuntimeError(f"zero samples in row: {row}")
        if not (
            0.0
            <= row["min_ns"]
            <= row["p50_ns"]
            <= row["p95_ns"]
            <= row["p99_ns"]
            <= row["p999_ns"]
            <= row["max_ns"]
        ):
            raise RuntimeError(f"non-monotonic quantiles in row: {row}")
        if row["errors"] != 0:
            raise RuntimeError(f"non-zero error count in row: {row}")
        rows.append(row)
    return rows


def generate_markdown_report(
    env: dict,
    rows: list[dict],
    audit_rows: list[dict],
    sanitizer_status: str,
    report_path: Path,
) -> None:
    lines = [
        "# miniAWARCH Linux HAL Benchmark Report (H0-H5)",
        "",
        "## H0 — Environment & Hardware Provenance",
        "",
        "| Field | Value |",
        "| :--- | :--- |",
        f"| Git SHA | `{env['git_sha']}` (`{env['git_full_sha']}`) |",
        f"| Board | `{env['board_model']}` |",
        f"| Kernel | `{env['kernel']}` (`{env['arch']}`, {env['nproc']} CPUs) |",
        f"| Governor / Freq | `{env['scaling_governor']}` ({env['scaling_cur_freq_khz']} / {env['scaling_max_freq_khz']} kHz) |",
        f"| Compiler | `{env['gpp_version']}` |",
        f"| Peers | `c-periphery {env['peers']['c-periphery']}`, `libgpiod {env['peers']['libgpiod']}`, `asio {env['peers']['asio']}` |",
        f"| Targets | UART=`{env['peripherals']['uart']}`, GPIO=`{env['peripherals']['gpio_chip']}` (output=`{env['peripherals']['gpio_allow_output']}`), SPI=`{env['peripherals']['spi_device']}`, PWM=`{env['peripherals']['pwm_chip']}` |",
        f"| Sanitizer Gate (`ASan+LSan+UBSan`) | `{sanitizer_status}` |",
        "",
    ]

    scenarios = []
    for r in rows:
        if r["scenario"] not in scenarios:
            scenarios.append(r["scenario"])

    for sc in scenarios:
        sub = [r for r in rows if r["scenario"] == sc]
        lines.extend(
            [
                f"## {sc}",
                "",
                "| Library | Operation | Size | Count | Samples | p50 | p95 | p99 | p99.9 | Max | Ops/s | Allocs (calls/B) | FDs | Note |",
                "| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | :---: | ---: | :--- |",
            ]
        )
        for r in sub:
            lines.append(
                f"| `{r['library']}` | `{r['operation']}` | {r['param_size']} | {r['param_count']} | {r['samples']} "
                f"| {fmt_lat(r['p50_ns'])} | {fmt_lat(r['p95_ns'])} | {fmt_lat(r['p99_ns'])} "
                f"| {fmt_lat(r['p999_ns'])} | {fmt_lat(r['max_ns'])} | {r['ops_per_sec']:,.0f} "
                f"| {r['alloc_calls']}/{r['alloc_bytes']} | {r['fd_delta']} | `{r['note']}` |"
            )
        lines.append("")

    if audit_rows:
        lines.extend(
            [
                "## H5a — Handle Footprint, Ctor Heap, Live FDs & Hot-Path Heap Audit (1,000 Iterations)",
                "",
                "| Peripheral | Library | Handle `sizeof` (B) | Ctor Allocs (calls/B) | Live FDs | Hot Iters | Hot Allocs (calls/B) | Notes |",
                "| :--- | :--- | ---: | :---: | ---: | ---: | :---: | :--- |",
            ]
        )
        for a in audit_rows:
            lines.append(
                f"| `{a['peripheral']}` | `{a['library']}` | {a['handle_bytes']} "
                f"| {a['ctor_alloc_calls']}/{a['ctor_alloc_bytes']} | {a['fd_delta']} "
                f"| {a['hot_iters']} | {a['alloc_calls']}/{a['alloc_bytes']} | `{a['feature_note']}` |"
            )
        lines.append("")

    report_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description="miniAWARCH Linux HAL Benchmark Runner (H0-H5)")
    parser.add_argument("--repo-root", default=os.environ.get("REPO_ROOT", str(Path(__file__).resolve().parents[1])))
    parser.add_argument("--build-only", action="store_true")
    parser.add_argument("--skip-build", action="store_true")
    parser.add_argument("--gpio-chip", default="/dev/gpiochip0")
    parser.add_argument(
        "--gpio-lines",
        default="144,105,106,85,41,43,96,98,50,51,52,53,112,113,122,123",
    )
    parser.add_argument("--gpio-output-lines", default="144,105,106,85,41,43,96,98")
    parser.add_argument("--gpio-allow-output", action="store_true")
    parser.add_argument("--spi-device", default="/dev/spidev0.0")
    parser.add_argument("--spi-speed-hz", type=int, default=10_000_000)
    parser.add_argument("--pwm-chip", type=int, default=None)
    parser.add_argument("--pwm-channel", type=int, default=0)
    parser.add_argument("--scratch-dir", default=None)
    parser.add_argument("--fifo", action="store_true")
    parser.add_argument("--skip-sanitizer", action="store_true")
    args = parser.parse_args()

    repo_root = Path(args.repo_root).resolve()
    scratch = (
        Path(args.scratch_dir).resolve()
        if args.scratch_dir
        else (repo_root / ".tmp" / "hal_benchmark")
    )
    results_dir = repo_root / "benchmark" / "results" / "hal"
    results_dir.mkdir(parents=True, exist_ok=True)

    safe_pwm = detect_safe_pwm_chip(args.pwm_chip)
    env = collect_env(
        repo_root,
        results_dir,
        args.gpio_chip,
        args.spi_device,
        safe_pwm,
        args.gpio_allow_output,
    )
    if env["scaling_governor"] not in ("performance", "unavailable"):
        print(
            f"NOTE: scaling_governor={env['scaling_governor']} "
            "(lock clocks via jetson_clocks or performance governor for locked-clock runs)",
            flush=True,
        )

    if args.skip_build:
        build_dir = scratch / "hal_build"
        bins = {
            "h1": build_dir / "bench_h1",
            "h2": build_dir / "bench_h2",
            "h3": build_dir / "bench_h3",
            "h4": build_dir / "bench_h4",
            "h5": build_dir / "bench_h5",
            "h5_san": build_dir / "bench_h5_sanitizer",
        }
    else:
        bins = build_all(repo_root, scratch)

    if args.build_only:
        print("=== HAL benchmark build-only complete ===")
        return

    csv_lines: list[str] = []
    audit_lines: list[str] = []

    def capture_bench(label: str, argv: list[str], extra_env: dict[str, str] | None = None) -> str:
        print(f"=== Running {label} ===", flush=True)
        out = run_checked(argv, env=extra_env)
        for line in out.splitlines():
            if line.startswith("CSV,"):
                csv_lines.append(line[4:])
            elif line.startswith("AUDIT,"):
                audit_lines.append(line[6:])
        return out

    # H1: UART (PTY)
    h1_cmd = [str(bins["h1"])]
    if args.fifo:
        h1_cmd.append("--fifo")
    capture_bench("H1 UART (PTY RTT, 1 kHz Paced WaitSet/Executor, EmptyPoll)", h1_cmd)

    # H2: GPIO v2
    if os.access(args.gpio_chip, os.R_OK | os.W_OK):
        h2_cmd = [
            str(bins["h2"]),
            "--chip",
            args.gpio_chip,
            "--lines",
            args.gpio_lines,
            "--output-lines",
            args.gpio_output_lines,
        ]
        if args.gpio_allow_output:
            h2_cmd.append("--allow-output")
        capture_bench(f"H2 GPIO v2 ({args.gpio_chip})", h2_cmd)
    else:
        print(f"SKIP H2: {args.gpio_chip} not accessible", flush=True)

    # H3: SPI
    if os.access(args.spi_device, os.R_OK | os.W_OK):
        h3_cmd = [
            str(bins["h3"]),
            "--device",
            args.spi_device,
            "--speed-hz",
            str(args.spi_speed_hz),
        ]
        if args.fifo:
            h3_cmd.append("--fifo")
        capture_bench(
            f"H3 SPI ({args.spi_device} @ {args.spi_speed_hz} Hz)",
            h3_cmd,
        )
    else:
        print(f"SKIP H3: {args.spi_device} not accessible", flush=True)

    # H4: PWM
    if safe_pwm is not None:
        capture_bench(
            f"H4 PWM (/sys/class/pwm/pwmchip{safe_pwm}/pwm{args.pwm_channel})",
            [
                str(bins["h4"]),
                "--chip",
                str(safe_pwm),
                "--channel",
                str(args.pwm_channel),
            ],
        )
    else:
        print("SKIP H4: no safe writable pwmchip available", flush=True)

    # H5: Audit & Combined 1 kHz Control Loop
    h5_args = [
        "--gpio-chip",
        args.gpio_chip,
        "--gpio-lines",
        ",".join(args.gpio_lines.split(",")[:4]),
        "--spi-device",
        args.spi_device,
        "--pwm-chip",
        str(safe_pwm if safe_pwm is not None else 999),
        "--pwm-channel",
        str(args.pwm_channel),
    ]
    h5_cmd = [str(bins["h5"]), *h5_args]
    if args.fifo:
        h5_cmd.append("--fifo")
    capture_bench("H5 HAL Audit & Combined 1 kHz Control Loop", h5_cmd)

    sanitizer_status = "SKIPPED"
    if not args.skip_sanitizer:
        san_env = os.environ.copy()
        san_env["ASAN_OPTIONS"] = "detect_leaks=1:halt_on_error=1:exitcode=77"
        san_env["UBSAN_OPTIONS"] = "print_stacktrace=1:halt_on_error=1"
        san_out = run_checked([str(bins["h5_san"]), *h5_args, "--sanitizer"], env=san_env)
        (results_dir / "hal_sanitizer.txt").write_text(san_out, encoding="utf-8")
        if "SANITIZER,PASS" not in san_out:
            raise RuntimeError("H5 sanitizer gate did not emit SANITIZER,PASS")
        sanitizer_status = "PASS (ASan+LSan+UBSan, 0 errors, 0 leaks)"

    rows = parse_and_validate(csv_lines)
    audit_rows = list(csv.DictReader(audit_lines, fieldnames=AUDIT_FIELDS))

    raw_csv = results_dir / "raw_hal_results.csv"
    with raw_csv.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=CSV_FIELDS)
        writer.writeheader()
        writer.writerows(rows)

    audit_csv = results_dir / "hal_audit.csv"
    with audit_csv.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=AUDIT_FIELDS)
        writer.writeheader()
        writer.writerows(audit_rows)

    (results_dir / "raw_hal_results.json").write_text(
        json.dumps(
            {
                "environment": env,
                "sanitizer_status": sanitizer_status,
                "results": rows,
                "audit": audit_rows,
            },
            indent=2,
        )
        + "\n",
        encoding="utf-8",
    )

    report_path = results_dir / "local_hal_report.md"
    generate_markdown_report(env, rows, audit_rows, sanitizer_status, report_path)
    print(f"=== HAL benchmark suite complete: {report_path} ===", flush=True)


if __name__ == "__main__":
    main()
