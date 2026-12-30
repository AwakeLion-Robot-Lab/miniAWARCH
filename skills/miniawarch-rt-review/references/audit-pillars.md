# miniAWARCH Six-Pillar Audit Reference

Consult during Step 2 of `miniawarch-rt-review`.

## Pillar 1: Concurrency, atomics, and memory model

- **Release/acquire pairing**: every `memory_order_release` store pairs with a `memory_order_acquire` load on the same atomic. Release stores precede publishing any index, magic word, or bucket slot.
- **Seqlock data-race freedom**: concurrent shared payloads transfer bytes via `mar::utils::details::seqlockAtomicStoreBytes()` and `seqlockAtomicLoadBytes()` (`std::atomic_ref`), bracketed by `std::atomic_thread_fence(std::memory_order_release)` on write and `std::atomic_thread_fence(std::memory_order_acquire)` plus sequence re-check on read.
- **ABA and generation checks**: `MemPool` and `PacketBuffer` validate the 48-bit slot `generation` after reading payload coordinates and preserve bit-63 allocation-in-progress guards.
- **Lock ordering**: when combining process-local `std::mutex` and Linux `F_OFD_SETLKW`, verify identical acquisition order (local mutex first, then OFD lock) and strict DAG order across hierarchies (`child -> parent`).
- **Moved-from and self-move safety**: verify `operator=(&&)` handles self-move and moved-from objects stay safe across all `noexcept` queries and destructors.

## Pillar 2: Shared-memory lifecycle, OFD locks, and crash boundaries

- **Magic publication**: `TopicHeader::magic` (`AWIPC`) and `Blackboard::header_t::magic` (`AWBB`) store last with `memory_order_release` after all geometry, buckets, and slots are initialized and after acquiring the owner OFD lock.
- **`SIGKILL` vs `SIGSTOP`**: liveness checks rely on kernel-released Linux OFD locks (`F_OFD_SETLK` / `F_OFD_GETLK`), preserving suspended (`SIGSTOP`) readers while reclaiming `SIGKILL`ed owners or subscribers.
- **Owner's own OFD probe**: Linux `F_OFD_GETLK` returns `F_UNLCK` when probed on the lock holder's own open file description; `isSessionOk()` must gate `isRangeLocked()` on `!shm.isOwner()`.
- **`fork()` boundary**: flag code or tests constructing `SHM`, `Publisher`, `Subscriber`, `Blackboard`, or `ServiceServer`/`ServiceClient` before `fork()` without `exec()` (inherited fds keep OFD locks or listening sockets held past owner exit).
- **Surviving handle safety**: `Subscriber::tryReconnect()` keeps detached `session_t` mappings alive while any old `ReadHandle` survives; final release runs outside hot loops.
- **Mid-write odd-`seq` recovery**: cross-process seqlock writers recover an odd `seq` left by a `SIGKILL`ed writer (`(old_seq & 1) ? old_seq + 2 : old_seq + 1`).
- **Teardown race**: `CreateOrRecover` falling back to attach on `EWOULDBLOCK` handles the window between `Closed` / unlock and `shm_unlink()`.

## Pillar 3: Real-time hot path and shared-state discipline

- **Zero heap on hot paths**: `publish()`, `tryLoan()`, `tryBorrow()`, `Inline`/`RawPool` `subscribe()`, `Serializer::tryView()`, `Blackboard::get()`/`getCount()`/`has()`/`isExpired()`, `SlotHandle` reads/`readIfChanged()`, post-first-write `Blackboard::set()`/`SlotHandle::write()`, `Param<T>::read()`/`readIfChanged()`/`tryReadIfChanged()`, `Lifecycle::getSnapshot()`/`isRunning()`, `Node::step()`/`getStats()`, `Executor::requestStop()`/`getGroupStats()` and frozen dispatch loops, `RTNode::getRTStats()` and periodic worker loops, `UART::readSome()`/`writeSome()`, `GPIO::getValues()`/`setValues()`/`readEvent()`/`readEvents()`, `SPI::transfer()`/`transferBatch()`, `PWM` attribute `set*`/`get*`, `WaitSet::wait()`, `Logger` submission, `CRC`, and `PeriodicTimer::wait()` perform zero dynamic allocations.
- **Shared-state serialization smell**: flag `std::mutex` or blocking `fcntl(F_OFD_SETLKW)` placed on a hot write/read path when single-writer ownership or a cold-path handle lock eliminates per-call locking.
- **False sharing**: independently updated atomics (`head`, `tail`, `dropped`, `TopicHeader` lines 0-3, `Blackboard::header_t` lines 0-1, `Blackboard::ctrl_slot_t` 64 B, double-buffered `data_pool` slots, `Param` `version_`/`rejected_count_`/`slots_[0..1]`, `SPSCQueue` indices, `PacketBuffer` `ring_desc_`, `Logger` config/async state, `Lifecycle::packed_state_`, `Node::step_gate_`/`tick_count_`/`logger_`, and `Executor`/`RTNode` `rt_loop_telemetry_t` counters) sit on distinct `alignas(64)` cache lines.
- **Bounded memory**: background worker threads bound thread memory explicitly for `mar::osal::lockProcessMemory()` (`mar::lockProcessMemory()`, `mlockall`) compatibility.
- **Exception discipline**: cold-path errors fail immediately with typed exceptions; `try*` methods stay `noexcept` and `[[nodiscard]]`.

## Pillar 4: Wire layout, arithmetic, and narrowing

- **Compile-time layout locks**: every shared-memory header, slot metadata struct, and IPC wire frame or service payload (`service_frame_header_t`, `LifecycleSnapshot`, `LifecycleServiceRequest`, `LifecycleServiceResponse`) locks `sizeof`, `alignof`, critical `offsetof`, and `std::atomic<T>::is_always_lock_free` (where atomic) with `static_assert`.
- **Overflow-checked sizing**: pool, ring, bucket, and offset math checks overflow before executing (`alignUp` and `roundUpPow2` returning `0`; `off <= max_off && len <= max_off - off`).
- **32-bit ARM and narrowing**: cast `std::uint64_t` offsets to `std::size_t` only after verifying `mapped_size >= total_bytes`; check `size_t -> uint32_t` and `size_t -> off_t` bounds.
- **Attach-time hardening**: bounds-check every untrusted offset loaded from `/dev/shm` (`key_offset`, `value_offset`, `parent_name_offset`, `bucket_slot`, `entry_idx`) against pool lengths before dereferencing.
- **Non-default-constructible PODs**: value reads reconstruct `RawPODMessageCpt<T>` via `std::bit_cast<T>` so deleted default constructors compile cleanly.

## Pillar 5: Public interface, concepts, and build wiring

- **Core boundary**: flag vendor SDK symbols, board pinouts, sensor part numbers, robot morphologies, or business state machines inside `include/miniawarch/`.
- **Private access and standalone compile**: verify helpers touching private nested types stay inside nested member scope and every modified header includes everything it uses directly.
- **`xmake.lua` target wiring**: verify new header directories appear in `add_headerfiles(...)` on the right target (`miniawarch-comm-ipc` vs `miniawarch-comm-web`), FlatBuffers tests wire `add_rules("miniawarch.flatbuffers")`, and global `option(...)` stays unchanged.
- **Namespaces and facades**: public declarations live under root `mar::` (`mar::osal`, `mar::hal`, `mar::utils`, `mar::comm`, `mar::comm::ipc`, `mar::comm::web`, `mar::core`, `mar::tf`, or `mar::utils::urdf` aliased as `mar::urdf`) with one-hop re-exports into `mar::` (and `mar::tf` for `comm/tf.hpp`), matching the unified umbrella facade header (`miniawarch/miniawarch.hpp`), and `namespace mar.msg;` in built-in `.fbs` schemas.
- **FlatBuffers traits (`tools/fbs_traits_gen.cpp`)**: `(raw_variable)` on a `table` fails the build, `force_align > 64` fails the build, and `TopicContract` rejects wire-view `Foo`.

## Pillar 6: Test, benchmark, and documentation integrity

- **Zero mocks or tautologies**: tests exercise real `/dev/shm`, `eventfd`, `pthread`, and `fork()` paths against independent expected values.
- **`fork()` teardown trap**: child processes verifying destructor teardown (`Closed`, `shm_unlink`) exit the RAII scope before calling `::_exit()`.
- **Multi-process cleanup**: `SIGKILL` tests recover or unlink `/dev/shm` entries before exiting.
- **Clang `-Wall -Wextra -Werror` traps**: flag unused private fields in test helper structs, unused parameters, and signed/unsigned comparisons.
- **Benchmark validity**: verify non-zero sample buffer pre-touch (no COW page faults in timed loops), explicit error/drop/`nullopt` counts, identical release flags and data paths across competitors, and named limiters (per `benchmark-checklist`).
- **Documentation drift**: flag missing updates to `CHANGELOG.md`, `docs/PRD*.md`, `docs/design/README*.md`, and the owning `docs/design/*.md` pair when public APIs, wire layouts, targets, or measured numbers changed.
