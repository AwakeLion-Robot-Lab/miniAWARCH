# miniAWARCH Six-Pillar Audit Reference

Consult during Step 2 of `miniawarch-rt-review`. Check every bullet matching the touched paths.

## Pillar 1: Concurrency, Atomics & Memory Model

- **Release/acquire pairing**: every `memory_order_release` store must pair with a matching `memory_order_acquire` load on the same atomic. Verify `memory_order_release` precedes publishing an index, magic word, or bucket slot so readers observe initialized metadata and payload bytes.
- **Seqlock data-race freedom**: shared payloads read concurrently with writes must transfer bytes through `utils::details::seqlockAtomicStoreBytes()` and `seqlockAtomicLoadBytes()` (`std::atomic_ref`), bracketed by `std::atomic_thread_fence(std::memory_order_release)` on write and `std::atomic_thread_fence(std::memory_order_acquire)` plus sequence re-check on read.
- **ABA & generation checks**: `MemPool` and `PacketBuffer` must validate the 48-bit slot `generation` after loading payload coordinates and preserve bit-63 allocation-in-progress guards.
- **Lock ordering**: when combining process-local `std::mutex` and cross-process Linux `F_OFD_SETLKW` locks, verify identical acquisition order (local mutex first, then OFD lock) and strict DAG order across hierarchies (`child -> parent` in `Blackboard`).
- **Moved-from & self-assignment safety**: verify `operator=(&&)` handles self-move and moved-from objects behave safely on all `noexcept` queries and destructors.

## Pillar 2: Shared-Memory Lifecycle, OFD Locks & Crash Boundaries

- **Magic publication**: `TopicHeader::magic` (`AWIPC`) and `Blackboard::header_t::magic` (`AWBB`) must be written last with `memory_order_release` after all buckets, slots, and offsets are initialized and after acquiring the owner OFD byte lock.
- **`SIGKILL` vs. `SIGSTOP`**: liveness checks must rely on kernel-released Linux OFD locks (`F_OFD_SETLK` / `F_OFD_GETLK`), preserving suspended (`SIGSTOP`) readers while reclaiming `SIGKILL`ed owners or subscribers.
- **Owner's own OFD probe**: Linux `F_OFD_GETLK` reports `F_UNLCK` when probed on the lock holder's own open file description; owner liveness checks (`isSessionOk()`) must gate `isRangeLocked()` on `!shm.isOwner()`.
- **`fork()` boundary**: warn if code or tests construct `SHM`, `Publisher`, `Subscriber`, or `Blackboard` before `fork()` without `exec()` (inherited fds keep OFD locks held past owner exit).
- **Surviving handle safety**: `Subscriber::tryReconnect()` must keep detached `session_t` mappings alive while any old `ReadHandle` remains live; releasing the final old handle runs outside hot loops.
- **Mid-write odd-`seq` recovery**: multi-writer or cross-process seqlock entries (`Blackboard::entry_view_t::write`) must recover an odd `seq` left by a `SIGKILL`ed writer cleanly (`(old_seq & 1) ? old_seq + 2 : old_seq + 1`).
- **Teardown race**: `CreateOrRecover` falling back to attach on `EWOULDBLOCK` must handle the brief window between owner `Closed` state / lock unlock and `shm_unlink()`.

## Pillar 3: Real-Time Hot-Path & `mlockall` Safety

- **Zero heap on hot paths**: verify `publish()`, `tryLoan()`, `tryBorrow()`, `Inline`/`RawPool` `subscribe()`, `Serializer::tryView()`, `Blackboard::get()`/`has()`/`isExpired()`, `WaitSet::wait()`, `Logger` submission, `Crc`, and `PeriodicTimer::wait()` perform zero dynamic allocations (`std::string`, `std::vector`, `std::make_shared`, `new`).
- **Zero blocking on hot paths**: verify no `std::mutex`, blocking `fcntl(F_OFD_SETLKW)`, `sleep`, or unbounded spin loops execute on `noexcept` read/publish hot paths.
- **False sharing**: verify independently updated atomic fields (`head`, `tail`, `dropped`, `entry_count`, `TopicHeader` lines 0–3, `Blackboard::header_t` lines 0–1, `Blackboard::entry_t` 64 B) are separated onto distinct `alignas(64)` cache lines.
- **Bounded memory**: check any new background thread honors explicit stack/memory sizing compatible with `osal::lockProcessMemory()` (`mlockall`).
- **Exception discipline**: cold-path errors fail immediately with typed exceptions; `try*` methods stay `noexcept` and `[[nodiscard]]`.

## Pillar 4: Wire Layout, Arithmetic & Narrowing Boundaries

- **Compile-time layout locks**: every shared-memory header and slot metadata struct must have `static_assert` on `sizeof`, `alignof`, critical `offsetof`, and `std::atomic<T>::is_always_lock_free`.
- **Overflow-checked sizing**: pool, ring, bucket, and byte-offset math must guard subtraction/multiplication before execution (`alignUp`, `roundUpPow2` returning `0` on overflow; checking `off <= max_off && len <= max_off - off`).
- **32-bit ARM / narrowing casts**: cast `std::uint64_t` offsets to `std::size_t` before pointer arithmetic after verifying `mapped_size >= total_bytes`; check `size_t -> uint32_t` and `size_t -> off_t` bounds.
- **Attach-time hardening**: untrusted offsets read from shared memory (`key_offset`, `value_offset`, `parent_name_offset`, `bucket_slot`, `entry_idx`) must be bounds-checked against pool lengths before dereferencing.
- **Non-default-constructible PODs**: value reads (`seqlock`, `Blackboard::entry_view_t::read`) should reconstruct `RawPodMessageCpt<T>` via `std::bit_cast<T>` so POD structs with deleted default constructors work cleanly.

## Pillar 5: Public Interface, Concepts & Build Wiring

- **Core boundary (`AGENTS.md`)**: flag any vendor SDK symbol, board pinout, sensor part number, robot morphology, or business state machine inside `include/miniawarch/`.
- **Private access & standalone compile**: verify helper functions touching private nested types (`header_t`, `entry_t`, `scope_t`) live inside nested member scope (legal under C++20) and every modified `.hpp` / `impl/*_impl.hpp` includes all headers it directly uses.
- **Naming & guards (`CONTRIBUTING.md`)**: verify `<LAYER>__<FILE>_HPP` / `IMPL__<LAYER>__<FILE>_IMPL_HPP`, `get*`/`set*` prefixes, `PascalCaseCpt`, `snake_case_t`, and sorted grouped `#include`s.
- **`xmake.lua` install export**: verify every new header directory is covered by `add_headerfiles(...)` in its `target("miniawarch-*")`, and FlatBuffers tests wire `add_rules("miniawarch.flatbuffers")`.
- **FlatBuffers traits (`tools/fbs_traits_gen.cpp`)**: verify `(raw_variable)` is rejected on `table`, `force_align > 64` fails at build time, and wire-view `Foo` is rejected by `TopicContract`.

## Pillar 6: Test Integrity & Documentation Sync

- **Zero mocks or tautologies**: tests must exercise real `/dev/shm`, `eventfd`, `pthread`, and `fork()` paths with independent expected values.
- **`fork()` teardown trap**: child processes testing normal destructor teardown (`Closed` state, `shm_unlink`) must let RAII handles exit scope before calling `::_exit()`.
- **Multi-process cleanup**: `SIGKILL` tests must recover or unlink `/dev/shm` entries before test exit so `/dev/shm` stays clean.
- **Clang `-Wall -Wextra -Werror` traps**: watch for unused private fields in test-only non-standard-layout helper structs, unused parameters, and signed/unsigned comparisons.
- **Documentation drift**: if public APIs, wire layouts, channel limits, target files, or requirement statuses changed, flag missing updates to `CHANGELOG.md`, `docs/PRD*.md`, `docs/design/README*.md`, and the matching `docs/design/*.md` pair (invoke `miniawarch-docs-sync`).
