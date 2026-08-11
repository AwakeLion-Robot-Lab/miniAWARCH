# EasyLogger POSIX Single-Header Port Design

## Goal

Implement an independent C++20/POSIX port of EasyLogger 2.2.99 in
`include/miniawarch/utils/logger.hpp`. Preserve EasyLogger's public calling
style and feature organization without importing its C sources or adding a
new production source-file hierarchy.

The existing EasyLogger MIT notice remains in `logger.hpp` because the port is
derived from its documented behavior and interface.

## Scope

The port provides:

- assert, error, warn, info, debug, and verbose levels;
- `elog_*` lifecycle, configuration, filter, raw-output, and logging functions;
- `elog_a/e/w/i/d/v` and `log_a/e/w/i/d/v` compatibility macros;
- compile-time output-level filtering and runtime global-level filtering;
- tag substring, keyword, and per-tag level filters;
- per-level format masks for level, tag, time, process, thread, file, function,
  and line metadata;
- optional ANSI colors;
- direct, buffered, and bounded asynchronous output modes;
- POSIX terminal output, locking, clock, process information, and thread
  information;
- explicit start, stop, flush, and deinitialization behavior.

Hexdump output is intentionally excluded. The EasyLogger file-output plugin,
flash plugin, and parser utilities are also outside this single-header core
port.

The header supplies defaults for every required configuration macro while
allowing a translation unit or build definition to override them before the
header is included. The default profile enables terminal output, ANSI colors,
and POSIX asynchronous output; selects the verbose compile-time level; uses a
1024-byte line buffer and a ten-line asynchronous buffer; and sends every
enabled level through the asynchronous path. Buffered mode remains available
as an alternative compile-time mode rather than running beside asynchronous
mode.

## Module Shape

`logger.hpp` remains one header-only module. Its interface retains the
EasyLogger-style constants, format flags, configuration functions, output
functions, and macros. Its implementation uses C++20 `inline` functions and
inline state so the header can be included by multiple translation units
without violating the one-definition rule.

The implementation keeps EasyLogger's existing conceptual layers inside the
header:

1. configuration constants and public compatibility macros;
2. logger state, filtering, and line formatting;
3. buffered and asynchronous output state;
4. POSIX output and synchronization helpers.

No virtual interface, policy template, source file, or external logger
dependency is introduced in this port.

## Behavior And Data Flow

A logging macro applies the compile-time level gate and captures source
metadata. The output function then checks whether logging is started, applies
the global and per-tag level filters and the tag filter, formats one bounded
line, applies the keyword filter, and appends the configured newline.

Direct mode writes the completed bytes to the terminal. Buffered mode appends
them to its fixed buffer and writes when full or flushed. Asynchronous mode
copies completed records into a fixed-capacity ring and wakes one POSIX worker
thread. Records more severe than the configured asynchronous threshold may be
written directly, matching EasyLogger's level-threshold behavior.

All shared formatting, configuration, buffer, and queue state is protected by
POSIX synchronization. Output uses `write()` in a loop, retries `EINTR`, and
handles partial writes.

## Lifecycle And Failure Handling

Initialization and start are explicit and idempotent. Calling a logging macro
before start produces no output. `stop()` first prevents new records, then
drains buffered or queued records. `deinit()` joins the asynchronous worker and
releases POSIX synchronization resources. Repeated stop and deinit calls are
safe.

The asynchronous queue is bounded. When it lacks space for a complete record,
the new record is dropped rather than partially enqueued. A dropped-record
counter is exposed so loss is observable. Logger functions do not throw C++
exceptions across the EasyLogger-compatible interface. POSIX initialization
failures are returned from `elog_init()` as a non-success error code.

## Compatibility Decisions

The port preserves the EasyLogger names and printf-style formatting so current
examples remain source-compatible. It does not redefine the standard `assert`
macro, because global replacement would change unrelated program behavior.
Pointer and string arguments are validated defensively rather than relying on
EasyLogger's potentially blocking internal assertion loop.

The implementation is intended for normal and soft real-time threads. Like
EasyLogger, printf formatting and contended output locking are not guaranteed
to be hard real-time safe.

## Verification

Host-side tests exercise the public interface rather than implementation
details. They cover level and tag filters, keyword filters, format masks,
truncation, raw output, color control, buffering, asynchronous delivery,
queue overflow accounting, flush and shutdown draining, repeated lifecycle
operations, and inclusion from multiple translation units.

Tests are written and observed failing before production implementation. Final
verification compiles with C++20 and strict warnings, runs the complete host
test suite, and performs an available project build. Cross-compilation is
reported separately if the configured RISC-V toolchain is unavailable.
