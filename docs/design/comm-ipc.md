# Shared-Memory IPC Design (`miniawarch-comm`)

[English](comm-ipc.md) | [简体中文](comm-ipc.zh_CN.md) | [Design Index](README.md)

## Terminology

- **Topic**: A named single-writer, multi-reader communication channel such as `imu` or `robot/sensors/imu` backed by a POSIX shared-memory object.
- **Channel Mode**: Compile-time transport path selected by `layout::getChannelMode<MsgT>()`: `Inline` (small fixed POD `<= 64 B`), `RawPool` (large fixed POD `> 64 B` or variable-length POD), or `SerializedPool` (non-POD C++ objects serialized with FlatBuffers).
- **Loan / Borrow (`WriteHandle` / `ReadHandle`)**: Process-local, move-only RAII handles that translate slot indices into valid virtual addresses and manage per-slot ownership automatically on scope exit.
- **OFD Lock**: Linux Open File Description byte-range lock (`F_OFD_SETLK`) bound to an open file description, released immediately by the kernel when a process terminates with `SIGKILL`.
- **Session (`session_t`)**: Reference-counted subscriber state holding a mapped `SHM`, `TopicHeader`, `PacketBuffer`, and subscriber ID so surviving `ReadHandle` objects keep old mappings readable across publisher restarts.

## Overview

`miniawarch-comm` builds single-writer, multi-reader local shared-memory topics and FlatBuffers non-POD serialization on top of [osal/shm](osal.md#shared-memory-osalshm), [utils/seqlock](utils.md#alignment-queues-and-seqlock), and [utils/mempool + utils/packet_buffer](utils.md#shared-memory-pool-utilsmempool-and-packet-buffer-utilspacket_buffer).

> [!TIP]
> **Highlights**
>
> - **Zero-copy handle sharing for large and variable-length payloads**: Images and point clouds exist once in physical RAM, processes exchange 24-byte integer descriptors, and multiple subscribers read the same pages concurrently.
> - **Automatic compile-time tri-channel dispatch**: One `Publisher<MsgT>` and `Subscriber<MsgT>` API routes fixed POD `<= 64 B` to an inline seqlock ring, larger fixed and variable-length POD to `RawPool`, and dynamic non-POD types to `SerializedPool`.
> - **Heap-free tail-aligned FlatBuffers encoding**: `FixedSlotAllocator` encodes tables backward from the slot tail with no byte shift; local readers inspect verified views via `tryView()`, and the planned `zenoh-pico` bridge can forward the exact `(getData(), getSize())` slice to Foxglove or MCAP with no board-side transcoding.
> - **Build-time `.fbs` traits generation**: `rule("miniawarch.flatbuffers")` and [fbs_traits_gen.cpp](../../tools/fbs_traits_gen.cpp) emit channel modes, `file_identifier`, and recursive `force_align` constraints automatically while rejecting wire-view `Foo` misuse at compile time.
> - **Targeted crash reclamation, live reconnection, and per-subscriber delivery order**: OFD locks and slot ownership bitmaps reclaim `SIGKILL`-terminated subscribers safely, `tryReconnect()` attaches to restarted publishers without breaking outstanding handles, and each subscriber picks `Latest` or `Sequential` independently.

The framework owns mappings, slots, handles, and gap counters. Downstream applications choose buffer depths from peak rates and memory budgets, decide how to react to missing frames, and schedule maintenance calls (`tryReconnect()` and `cleanupDeadSubscribers()`) outside hard real-time loops.

## Design Thinking

### Part 1: Fixed-size POD dual channels, shared pool, and local views

Communication carries the strictest real-time constraints in `miniAWARCH`. When designing `comm/ipc`, the first milestone targeted fixed-size POD payloads such as sensor samples, actuator commands, and camera frames. Drawing from Intel DPDK `mbuf` memory pools and coordinate-based sharing over POSIX shared memory established four foundational boundaries:

1. **Three-layer separation across `SHM`, `MemPool`, and `PacketBuffer`**
   - **`osal::SHM` (raw shared byte region)**: Reserves a contiguous shared memory segment under `/dev/shm` and maps it into each process via `mmap(MAP_SHARED)`. Normal reads and writes translate through the CPU MMU page tables straight to the same physical RAM pages in user space, with no kernel-buffer copy.
   - **`utils::MemPool` (shared slot shelf)**: Structures that raw byte region into a fixed count of 64-byte-aligned slots (`SlotData`) paired with a per-slot status table (`SlotMetaTable`) tracking each slot's `generation` and ownership state.
   - **`utils::PacketBuffer` (arrival board)**: Sits on top of the pool and uses a seqlock to publish a 24-byte integer descriptor telling subscribers which slot holds the available frame, which generation it belongs to, and its valid byte length.

2. **Why 64 bytes divides both cache-line isolation and the two fixed-size POD channels**
   - A CPU transfers memory between main RAM and private L1/L2 caches in 64-byte cache lines. Frequent updates to unrelated variables sharing one cache line invalidate copies on other cores (false sharing). The communication layer places hot atomic fields on dedicated `alignas(64)` cache lines and uses 64 bytes as the compile-time boundary between fixed-size channels:
     - **Small fixed POD (`sizeof(MsgT) <= 64` bytes, `ChannelMode::Inline`)**: An 800 Hz, 40-byte `Imu` sample fits inside one cache line and travels directly through an inline `/dev/shm` seqlock ring (default 64 slots covering 80 ms) using C++20 `std::atomic_ref`. Placing such small samples in `MemPool` plus `PacketBuffer` would run slot allocation, generation updates, metadata writes, and descriptor publication every 1.25 ms, funnel all high-rate readers onto the latest slot's metadata cache line, inflate per-slot storage, and shrink the default 8-slot window to 8.75 ms.
     - **Large fixed POD (`sizeof(MsgT) > 64` bytes, `ChannelMode::RawPool`)**: Placing a 2 MB image into an inline seqlock ring would stretch the copy window so far that readers repeatedly retry and drop frames. Channel dispatch is fixed at compile time on `sizeof(MsgT) > 64` with no runtime downgrade to inline, and invalid `depth` values (non-power-of-two or `< 2`) throw `std::invalid_argument` in the constructor.

3. **Shared physical memory, local views, and process-private handles**
   - **Payload bytes exist once in `/dev/shm` physical RAM**: An 8-slot, 2 MB image topic occupies 16 MB of physical memory in total, even with ten subscriber processes attached.
   - **`Publisher` / `Subscriber`, `PacketBuffer`, and `MemPool` are lightweight process-local views**: With Linux ASLR enabled, the same `/dev/shm` segment maps to different virtual bases in different processes (for example, `0x7f1a0000` in process A and `0x7f820000` in process B). Each process holds a small local view (roughly 200 bytes total, similar to `std::span`) storing its own base pointers so it can translate slot indices into valid process-local addresses.
   - **Processes exchange 24-byte integer descriptors; `WriteHandle` and `ReadHandle` stay local**: Raw pointers and handle objects never cross process boundaries. Following ROS 2 `rclcpp::LoanedMessage` ownership-transfer semantics, a publisher calls `tryLoan()` to obtain a local writable `WriteHandle`, writes directly into the physical slot, and transfers ownership via `publish(std::move(handle))` (an uncommitted handle returns its slot on destruction). A subscriber reads the integer descriptor and reconstructs a read-only `ReadHandle` from its own `MemPool` view, releasing the slot automatically when the handle goes out of scope. Splitting writable and read-only handles into separate types blocks accidental subscriber writes at compile time.

4. **Shared-memory backing modes, header splits, and CRTP bases**
   - `memfd_create(2)` automatically frees memory on exit and supports size sealing, while maintaining no global kernel name table; independent processes would need a central broker daemon or extra `AF_UNIX` plus `SCM_RIGHTS` listener threads to pass file descriptors. To stay broker-free and thread-free, `SHMType::Normal` uses `shm_open()` with `SHMOpenMode` (`CreateExclusive`, `CreateOrRecover`, `OpenExisting`) and an owner-only `flock` to clean up and recreate stale segments after a crash (subscribers never hold `flock`, so live readers never block publisher recovery). `SHMType::Anonymous` uses `memfd_create()` with size seals for parent-child `fork()` sharing, and `SHMType::Persistent` maps regular disk files.
   - Wire contracts and `<namespace>/<topic>` encoding live in [layout.hpp](../../include/miniawarch/comm/layout.hpp), `PacketBuffer` lives in [packet_buffer.hpp](../../include/miniawarch/utils/packet_buffer.hpp), and `BasePublisher` / `BaseSubscriber` provide CRTP static bases with zero virtual-table overhead to share contracts across IPC, real-time, and planned remote transports while pruning unsupported operations at compile time.

### Part 2: Variable-length POD, non-POD serialization, and build-time traits

Once the fixed-size dual channels were working, extending to perception and planning exposed two questions. How many points arrive in the next LiDAR scan? And what happens to the `std::vector` inside a `pcl::PointCloud` or a `std::string`? Copying such an object hands the reader a pointer into the publisher's private heap.

Splitting those two needs makes the data paths straightforward:

- **Variable-length POD payloads**: The fixed-stride `MemPool` handles them directly. A topic allocates slots sized for the per-frame upper bound (`capacity`); the publisher writes a fixed header followed by contiguous element bytes, then commits the actual byte `size` from the slot start inside `PacketBuffer::Descriptor`. Subscribers borrow a `ReadHandle` and read that exact slice in place with no serialization.
- **Non-POD payloads**: Objects holding process-private heap pointers cannot be dereferenced from another process address space. They are flattened before entering shared memory and viewed or reconstructed on the receiving side.

An early idea paired a C++-only binary serializer such as `zpp_bits` with a channel-mode flag inside `MemPool`. Tracing a loan from allocation to release clarified the boundary: `MemPool` only needs the slot size, its generation, and its owners. `TopicHeader` records the channel mode, serializer identity, and capacity contract so `miniawarch-utils` stays focused on raw byte storage.

Looking at local IPC alongside the planned `zenoh-pico` TCP bridge for Foxglove, PlotJuggler, and `rqt` exposed another trade-off. If local non-POD slots held a C++-only format, the on-board bridge would decode and re-encode every frame into a cross-language wire format before sending it over TCP, followed by another decode on the host — four conversions total, with two running on the board CPU.

What about lending a second `ReadHandle` to `zenoh_pub`? Checking physical memory ownership showed this works cleanly in two cases: fixed or contiguous variable-length POD (local readers inspect bytes in place while the bridge encodes once), and non-POD payloads that share one cross-language wire format locally and remotely. Two different byte layouts would still force two encodings and two slot buffers.

To pick a cross-language serializer backed by real numbers, round-trip latency was measured for `zpp_bits v4.7.7`, `flatbuffers v25.12.19`, `fast-cdr v2.4.0`, and `protobuf-cpp 36.2` on an AMD Ryzen 9 7945HX with MSVC 14.50, `/O2` Release, and a preallocated 512 KB slot (median of seven runs) across a 40 B `Imu`, a nested 4 KB `PathPlan`, and a variable-length 160 KB `PointCloud`:

![miniAWARCH serializer round-trip latency benchmark](../assets/diagrams/comm-serializer-benchmark.svg)

For the 4 KB `PathPlan`, FlatBuffers took `380.3 ns` to encode, verify, and read, including `29.2 ns` on the read side. Fast-CDR took `2337.6 ns`, and Protobuf took `2548.9 ns` with generated messages and `3166.1 ns` through C++ structs. The 160 KB point cloud took `2.65 μs` with FlatBuffers, including `18.9 ns` per reader. With Foxglove and MCAP compatibility built in, [serializer.hpp](../../include/miniawarch/comm/serializer.hpp) uses `FlatBuffers v25.12.19` for `SerializedPool`. `FixedSlotAllocator`, `SerializerTraits<MsgT>`, and `Serializer<MsgT>` encode backward from the end of a preallocated slot, and the 24-byte `PacketBuffer::Descriptor` plus 32-byte `MemPool::ReadHandle` carry the resulting `(offset, size)` slice with zero extra handle overhead.

Integrating `.fbs` schemas raised one more engineering question: how to move channel dispatch and metadata maintenance to build time and compile time to eliminate manual boilerplate and configuration drift. Manually wrapping `RawVariable<HeaderT>`, repeating `file_identifier` and `force_align` in C++, or passing a wire-view type `Foo` into `Publisher<Foo>` invites subtle mistakes.

An initial attempt considered adding a plain `bool` field inside a `.fbs` `struct` so C++ could deduce variable-length channels from `flatc` output. Inspecting `flatc --cpp` revealed two hard limits: FlatBuffers forbids default values on `struct` fields (so a runtime `bool` cannot be evaluated at compile time and occupies real payload bytes), and `flatc --cpp` omits custom `.fbs` attributes (`(raw_variable)`), root `file_identifier` strings, and recursive `force_align` requirements from generated C++ traits.

Drawing from ROS 2 `rosidl_generator_traits`, the workflow splits into two cooperating stages:

- **Build-time reflection traits generation**: `rule("miniawarch.flatbuffers")` in [xmake.lua](../../xmake.lua) runs `flatc --cpp --gen-object-api --gen-name-strings` and `flatc -b --schema --bfbs-filenames` on each `.fbs` file, then invokes [fbs_traits_gen.cpp](../../tools/fbs_traits_gen.cpp) on the `.bfbs` binary schema to emit `*_traits.hpp` carrying `is_raw_variable_v<T>`, `channel_mode_v<T>`, `FlatBuffersTableMeta<FooT>` (root `file_identifier` and recursive `force_align`), and `static_assert` cross-checks. Annotating `(raw_variable)` on a `table` or exceeding 64-byte alignment fails the build immediately.
- **Compile-time lookup and automatic binding**: [layout.hpp](../../include/miniawarch/comm/layout.hpp) provides `consteval layout::getChannelMode<MsgT>()` and auto-binds `TypeTag<MsgT>` from `GetFullyQualifiedName()`. [serializer.hpp](../../include/miniawarch/comm/serializer.hpp) provides a generic `FlatBuffersNativeTableCpt<MsgT>` specialization (unpacking into a fresh temporary before move-assigning `out` to clear absent fields with strong exception safety), while `TopicContract<MsgT>` rejects wire-view `Foo` parameters and conflicting specializations at compile time.

### Part 3: From lab bring-up to long-running robots (wire protocol v3 to v4)

Once all three channels ran end to end, what actually happens on a real robot running for hours? Picture a camera driver publishing into an 8-slot shared-memory pool while perception, recording, and monitoring processes read independently, alongside an 800 Hz inline IMU stream. On a clean lab bench where every process exits cleanly, the v3 layout (`TopicHeader` v3, `PacketBuffer` v3, `MemPool` v2) behaved fine. Testing real field faults in standalone multi-process suites exposed three IPC-level structural flaws (and two synchronizer-level flaws covered in [comm-synchronizer.md](comm-synchronizer.md#design-thinking)):

1. **What happens to the pool when a subscriber holding a frame is killed with `SIGKILL`?**
   - In v3 (`MemPool` v2), each `SlotMetaTable` entry held an aggregate reference count `ref` paired with a lock-free `FreeSlotRing` queue. When the publisher, process B, and process C held slot `#0`, `ref` was `3`; decrementing `ref` from `1` to `0` pushed the slot index back into `FreeSlotRing`. When `SIGKILL` killed process B while holding a `ReadHandle`, its destructor never ran, pinning `ref` permanently. Killing 7 subscribers holding 7 distinct frames in an 8-slot pool (plus 1 slot held by the publisher) froze the pool completely: the publisher's next **1,000 publishes failed** (`getDroppedCount() == 1000`).
   - First instinct: have the publisher detect a dead subscriber and decrement `ref` by 1. Two walls appear immediately: `ref = 3` never identifies which increment belonged to process B (decrementing blindly risks overwriting process C's live frame), and decrementing `ref` plus pushing into `FreeSlotRing` happened in two separate steps where a mid-step crash lost slots permanently or stalled the queue.
   - **Settled design (`MemPool` v3 + `TopicHeader` v4)**: Drop both aggregate `ref` and `FreeSlotRing`. Split each slot's metadata into an 8-byte `generation` and an 8-byte `owners` bitmap: bit 0 belongs to the publisher, bits 1 through 62 belong to up to 62 subscribers, and bit 63 marks allocation in progress (publisher + process B + process C gives `owners = 0b111 = 7`). Any slot with `owners == 0` is immediately free, leaving a 64-byte `FreeAllocRing` holding the rotating scan index `idx`. Liveness is delegated to the Linux kernel: `TopicHeader` v4 reserves bytes `192..253` (paired with `active_sub`) so each subscriber holds an exclusive Linux OFD byte lock (`F_OFD_SETLK`). On `SIGKILL` (even while the process is a zombie waiting for `waitpid()`), the kernel releases the lock immediately; a live subscriber paused with `SIGSTOP` keeps its lock intact. Calling `cleanupDeadSubscribers()` acquires released locks and clears that subscriber's bit with one idempotent atomic `fetch_and(~bit)`. Because one subscriber process may borrow multiple `ReadHandle` objects for the same slot, each `MemPool` view maintains a lock-free atomic array `local_handles_[slot]` (48-bit generation + 16-bit local count), setting the shared bit on `0 -> 1` and clearing it on `1 -> 0` with zero spinlocks.

2. **What happens when the camera driver crashes and restarts while subscribers stay running?**
   - In v3, a restarted publisher unlinked the old name, created a new `/dev/shm` inode under the same topic name, and published 1,000 new frames (201, 202, 203...). A freshly started monitor received all 1,000 frames, yet the long-running subscriber received **0 / 1,000 frames** because it remained mapped to the unlinked old inode.
   - First instinct: unmap the old region and reopen the new segment as soon as the publisher exits. Wall hit: if a perception thread is still computing on frame 103 through an existing `ReadHandle`, unmapping immediately triggers a segmentation fault.
   - **Settled design**: Separate new-frame reading from old-mapping lifetime. `osal::SHM` records `(st_dev, st_ino)` identity with non-blocking `probeId()`, while `TopicHeader` v4 cache line 2 adds `topic_state` (`Closed` on clean shutdown) and publisher OFD lock byte `191` so `isSessionOk()` detects dead or replaced publishers directly. `Subscriber` wraps its mapping, header, `PacketBuffer`, and subscriber ID inside a reference-counted `session_t` hooked into `MemPool` acquire/release callbacks (`addRef()` / `releaseRef()`). Calling `tryReconnect()` switches new reads to the replacement segment while every outstanding `ReadHandle` keeps the old `session_t` mapped even after the `Subscriber` itself is destroyed, unmapping only when the final old handle drops.

3. **With zero crashes, does an 800 Hz IMU pre-integrator or recorder receive every sample?**
   - Publishing 10 IMU frames in v3 delivered only frame 10 on the first read and nothing on the second; reading frame 9 followed by commits 10 through 14 jumped straight to 14 while `Publisher::getDroppedCount()` stayed at `0`. `PacketBuffer` v3 stored only a single 24-byte latest descriptor in `ControlBlock` cache line 1 and kept a single writer `prev_` handle; `Inline` similarly jumped straight to the newest slot.
   - **Settled design (`PacketBuffer` v4)**: Keep only the monotonic progress counter `head` in `ControlBlock` cache line 1 and place `slot_count` 8-byte sequence markers (`ring_seq_`) and `slot_count` 24-byte descriptors (`ring_desc_`) after `MemPool`. That preserves the fixed 448-byte, 64-byte-aligned offset of `MemPool` while retaining `depth` historical descriptors at the tail. On the writer side, `pos_` tracks the next 0-based commit sequence and `handles_` (`handle_ring_t`) keeps up to `depth - 1` handles, releasing the oldest handle under pressure via `pool_.tryAllocSlot(slot)` while retaining at least the latest commit. On the reader side, both channel families unify their cursor as `next_pos_`. Constructing a `Subscriber` picks `ReceivePolicy::Latest` (default) or `ReceivePolicy::Sequential`, and `ReceiveInfo { sequence, missed, reconnected }`, `getMissedCount()`, and `getHistoryCapacity()` (`depth` for `Inline`, `depth - 1` for pools) report exact gaps. When a per-process `kMaxRefCount` limit temporarily blocks borrowing, `pool_.isSlotInUse()` confirms the frame is still live and leaves `next_pos_` unchanged for retry.

| Dimension | Protocol v3 (`TopicHeader` v3 / `PacketBuffer` v3 / `MemPool` v2) | Protocol v4 (`TopicHeader` v4 / `PacketBuffer` v4 / `MemPool` v3) |
| --- | --- | --- |
| Slot ownership & free tracking | Aggregate `ref` counter + lock-free `FreeSlotRing` | 64-bit `owners` bitmap + 64-byte rotating `FreeAllocRing` + lock-free `local_handles_` |
| Liveness & crash reclamation | Destructor-only; `SIGKILL` permanently pins slots | Publisher (`byte 191`) & 62 subscriber (`bytes 192..253`) Linux OFD locks + idempotent `cleanupDeadSubscribers()` |
| Reconnect & old handle safety | Single-shot mapping on construction; silent stall after restart | `SharedObjectIdentity` + `topic_state` + ref-counted `session_t` + explicit `tryReconnect()` |
| Descriptor & history window | Single latest descriptor in `ControlBlock` CL1 + writer `prev_` | `head` only in `ControlBlock` CL1 + trailing `ring_seq_` / `ring_desc_` + elastic writer `handles_` (up to `depth - 1`) |
| Delivery policy | Latest-only reads | Per-subscriber `Latest` / `Sequential` policies + `ReceiveInfo::missed` + `getMissedCount()` |

## Requirements and Real-Time Boundaries

Linked to [PRD.md](../PRD.md): `R-RT-01` through `R-RT-06`, `R-COMM-01` through `R-COMM-04`, `R-COMM-06`.

- **Hot path (`noexcept`, lock-free, zero heap)**: `publish()`, `tryLoan()`, `tryBorrow()`, `subscribe()` for `Inline` and `RawPool`, `Serializer<MsgT>::tryView()`, and all `get*` counters execute with zero heap allocations and zero locks. Unpacking a `SerializedPool` message with `subscribe(out)` may allocate dynamic `std::string` or `std::vector` members; inspect frames in place with `tryView(*handle)` on real-time loops.
- **Cold path (fail-fast)**: `Publisher` and `Subscriber` constructors, `tryReconnect()`, and `cleanupDeadSubscribers()` run outside real-time loops. Constructors validate topic names, depth (`power of 2 >= 2`), capacity, `TopicHeader` version, type ID, alignment, and serializer ID, throwing typed exceptions immediately on mismatch.
- **Process boundary**: Create endpoints after `fork()` or `exec()`. Inheriting a file description across `fork()` shares the OFD lock until every sharing process closes its descriptor. Finish using every `WriteHandle` before destroying its `Publisher`.

## Use Cases

### Use Case 1: Mixed-rate readers on one IMU topic

- **As a** robotics engineer running both a 1 kHz state estimator and a 50 Hz telemetry monitor
- **I want** both processes to subscribe to `sensors/imu` without interfering with each other
- **So that** the estimator reads every consecutive sample while the monitor always reads the freshest state
- **Given** a `Publisher<ImuSample>("sensors/imu")` publishing at 800 Hz
- **When** the estimator attaches with `ReceivePolicy::Sequential` and the monitor attaches with `ReceivePolicy::Latest`
- **Then** the estimator drains retained samples in order with `ReceiveInfo::missed == 0`, while the monitor reads the latest commit and sees the exact skipped count in `ReceiveInfo::missed`

### Use Case 2: Zero-copy camera sharing across driver restart and reader crash

- **As a** perception pipeline developer
- **I want** perception and recording processes to borrow 2 MB camera frames directly from shared memory and survive restarts or OOM kills
- **So that** memory bandwidth stays bounded and one crashed process never halts the camera driver
- **Given** an 8-slot `RawPool` topic `camera/left`
- **When** one subscriber is killed with `SIGKILL` while holding a handle, or the camera driver restarts under the same topic name
- **Then** `pub.cleanupDeadSubscribers()` reclaims the dead subscriber's pins without touching live readers, and `sub.tryReconnect()` attaches surviving readers to the new driver while existing `ReadHandle` objects finish reading old frames safely

## Usage and Public API

Headers:
- [layout.hpp](../../include/miniawarch/comm/layout.hpp), [serializer.hpp](../../include/miniawarch/comm/serializer.hpp)
- [base_publisher.hpp](../../include/miniawarch/comm/base_publisher.hpp), [base_subscriber.hpp](../../include/miniawarch/comm/base_subscriber.hpp)
- [publisher.hpp](../../include/miniawarch/comm/ipc/publisher.hpp), [subscriber.hpp](../../include/miniawarch/comm/ipc/subscriber.hpp)

Construct fixed-size topics with `Publisher<MsgT>(topic, depth)` (default depth 64 for `Inline`, 8 for pools). Construct variable-length `RawPool` and `SerializedPool` topics with `Publisher<MsgT>(topic, capacity, depth)`. Subscribers attach with `Subscriber<MsgT>(topic, policy)` and read capacity and depth from `TopicHeader`.

```cpp
#include "miniawarch/comm/ipc/publisher.hpp"
#include "miniawarch/comm/ipc/subscriber.hpp"

struct Frame {
    std::uint64_t timestamp_ns;
    std::byte pixels[640 * 480];
};

// Large POD (> 64 B) routes automatically to zero-copy RawPool
miniawarch::comm::ipc::Publisher<Frame> pub("camera/left", 8);
miniawarch::comm::ipc::Subscriber<Frame> sub("camera/left", miniawarch::comm::ReceivePolicy::Sequential);

if (auto loan = pub.tryLoan())
{
    loan->as<Frame>()->timestamp_ns = 1'000'000ULL;
    pub.publish(std::move(*loan));
}

miniawarch::comm::ReceiveInfo info {};
if (auto frame = sub.tryBorrow(info))
{
    const auto ts = frame->as<Frame>()->timestamp_ns;
    (void)ts;
}
```

For FlatBuffers native tables (for example `miniawarch::msg::LogT` from `miniawarch-comm-msgs`), borrow a handle and verify in place:

```cpp
if (auto loan = log_sub.tryBorrow())
{
    if (const auto* view = miniawarch::comm::Serializer<miniawarch::msg::LogT>::tryView(*loan))
    {
        // Keep `loan` alive while reading fields on `view`
        (void)view;
    }
}
```

## Implementation and Wire Layout

### Topic name encoding

Topics accept a single segment such as `imu` or a hierarchy such as `robot/sensors/imu`. `layout::encodeTopicShmName()` validates every segment, replaces slashes with underscores in the first 200 characters, and appends the full name's FNV-1a digest as 16 hexadecimal digits. `SHMType::Normal` prepends `aw_` under `/dev/shm`, so `robot/imu` and `robot_imu` map to distinct shared-memory objects.

### Fixed-size POD pipeline (`Inline` and fixed `RawPool`)

![miniAWARCH fixed-size POD shared-memory IPC pipeline](../assets/diagrams/comm-ipc-pipeline.svg)

### Variable-length and non-POD pipeline (variable `RawPool` and `SerializedPool`)

![miniAWARCH variable-length and non-POD shared-memory IPC pipeline](../assets/diagrams/comm-ipc-variable-pipeline.svg)

### Shared-memory byte layout

Offsets start at byte 0 of the topic mapping. Inline topics place the seqlock ring directly after `TopicHeader`; pool topics place `PacketBuffer`, `MemPool`, and the trailing descriptor ring in order.

| Section | Header | Layout and responsibility |
| --- | --- | --- |
| `TopicHeader` | [layout.hpp](../../include/miniawarch/comm/layout.hpp) | Version 4, 256 bytes, 64-byte aligned. Line 0 stores `AWIPC` magic, version, `type_size` (0 for serialized objects), `type_align` (`Serializer::kSlotAlignment` for serialized objects), `depth`, `type_id` (`getTypeId`, `getRawVariableTypeId`, or `getSerializedTypeId`), `total_bytes`, `inline_stride`, `channel_mode`, `serializer_id`, and `capacity`. Line 1 isolates inline `head`. Line 2 holds `topic_state` and `active_sub`. Publisher OFD lock is byte 191; 62 subscriber OFD locks occupy bytes `192..253`. |
| `PacketBuffer` control block | [packet_buffer.hpp](../../include/miniawarch/utils/packet_buffer.hpp) | Version 4, offsets `256..447`. Three 64-byte cache lines hold configuration, pool `head`, and `dropped`. `tryReserve()` acquires a write handle; `commit()` stores it in the writer's local `handles_` ring; `discard()` releases an aborted loan and increments `dropped`. |
| `MemPool` and slots | [mempool.hpp](../../include/miniawarch/utils/mempool.hpp) | Version 3, starting at offset 448. `PoolHeader` and `FreeAllocRing` each occupy 64 bytes. Each slot has 64 bytes of metadata (`generation`, `owners`) and payload stride `alignUp(capacity, 64)`. |
| Descriptor ring | [packet_buffer_impl.hpp](../../include/miniawarch/impl/utils/packet_buffer_impl.hpp) | Placed after `MemPool`: `depth` 8-byte sequence numbers followed by `depth` 24-byte descriptors (`slot`, `generation`, `(offset << 32) \| size`). The publisher advances `head` after writing the entry. |
| Inline ring | [seqlock.hpp](../../include/miniawarch/utils/seqlock.hpp) | At default depth 64, 512 bytes of sequence numbers precede 4,096 bytes of inline payload (slot 0 at offset 768, total 4,864 bytes). Subscribers copy samples with `std::atomic_ref`. |

### Read successive samples and identify gaps

A subscriber starts at the latest commit available when it attaches. `ReceivePolicy::Latest` suits current-state controllers; attach before sampling begins with `ReceivePolicy::Sequential` to drain consecutive samples.

Suppose a subscriber reads sequence 9 and the publisher commits 10 through 14. While those commits remain retained, a sequential reader retrieves 10 through 14 in order (`missed == 0`); a latest reader receives sequence 14 with `ReceiveInfo::missed == 4`.

- `subscribe(out, info)` and `tryBorrow(info)` report the zero-based publish sequence and skipped commits for that read; `getMissedCount()` accumulates skips for the subscriber. Application fields such as `seq` remain independent.
- `Publisher::getDroppedCount()` counts failures at the publisher, while `Subscriber::getMissedCount()` counts committed samples overwritten before that subscriber caught up.
- For `Inline`, `getHistoryCapacity()` equals `depth` (at 800 Hz, 64 slots span 80 ms, with at most 63 complete samples readable during a concurrent write). For pools, `getHistoryCapacity()` is `depth - 1`, and active loans or slow readers can trigger early eviction of older retained handles.

### Recover after a process exits

Schedule `tryReconnect()` and `cleanupDeadSubscribers()` outside time-critical loops, and serialize `tryReconnect()` with reads on the same `Subscriber`. `isConnected()` reports whether a local session exists; `isSessionOk()` checks `topic_state`, the publisher OFD lock, and the named object's `(st_dev, st_ino)`.

#### Reading frames across a publisher restart

```mermaid
sequenceDiagram
    participant A as Old object A
    participant S as Original subscriber process
    participant B as New object B (same name)
    S->>A: tryBorrow()
    A-->>S: ReadHandle for frame 103
    Note over A,S: Publisher exits. Handle keeps A mapped.
    Note over B: New publisher commits 201, 202, 203
    S->>B: tryReconnect() validates layout and registers subscriber
    B-->>S: Reconnected
    alt Latest
        B-->>S: 203 (sequence = 2)
    else Sequential
        B-->>S: 201, 202, 203 in order (sequence = 0, 1, 2)
    end
    S->>A: Read 103 through old handle, then release it
    Note over A,S: Final old reference unmaps A.
```

| `sub.tryReconnect()` result | Application action |
| --- | --- |
| `UpToDate` | Continue reading the active mapping. |
| `Unavailable` | Retry on the next maintenance tick (publisher still starting or all 62 registrations full). |
| `ContractMismatch` | Inspect protocol version, type, serializer, or layout mismatch (`getContractErrorCount()` increments). |
| `Reconnected` | `Latest` starts at the newest commit; `Sequential` starts at sequence 0 of the new publisher. `getReconnectCount()` increments and the first delivery sets `ReceiveInfo::reconnected = true`. |

`getMissedCount()` tracks gaps within each mapping; use capture timestamps to measure downtime across a publisher restart. Release the final `ReadHandle` referencing a detached mapping outside time-critical loops because releasing it unmaps the old segment.

#### Reclaiming references from a terminated subscriber

Each pool topic supports 62 subscriber registrations (OFD lock bytes `192..253`). Multiple borrows inside one mapping share a single bit in `owners`, cleared when the last local handle drops.

```mermaid
sequenceDiagram
    participant R as Subscriber 0
    participant P as Publisher
    participant L as Subscriber 1
    Note over R,L: Both subscribers hold one frame (owners = 0b110)
    Note over R: SIGKILL terminates Subscriber 0; kernel releases its OFD lock
    P->>P: cleanupDeadSubscribers() acquires registration 0 lock
    P->>P: Clear bit 1 (owners = 0b100)
    Note over P,L: Subscriber 1 keeps its lock even if suspended via SIGSTOP
    L->>L: Release last local handle
    Note over P,L: owners = 0; slot is reusable
```

`pub.cleanupDeadSubscribers()` returns `CleanupResult { subscribers, cleared_pins, freed_slots }`. In the sequence above, it returns `subscribers = 1`, `cleared_pins = 1`, and `freed_slots = 0`.

### Standard messages, install export, and planned extensions

- **Built-in schemas (`miniawarch-comm-msgs`)**: [header.fbs](../../include/miniawarch/comm/msg/header.fbs) (`Header`, 16 B, `Inline`), [imu.fbs](../../include/miniawarch/comm/msg/imu.fbs) (`Imu`, 40 B, `Inline`), [servo.fbs](../../include/miniawarch/comm/msg/servo.fbs) (`Servo`, 32 B, `Inline`), and [log.fbs](../../include/miniawarch/comm/msg/log.fbs) (`Log`/`LogT`, `file_identifier "MLOG"`, `SerializedPool`). `xmake install -o <prefix>` exports all public and generated headers alongside component-aware `miniAWARCHConfig.cmake`, `miniAWARCHConfigVersion.cmake`, `*Targets.cmake`, and `.pc` files.
- **Planned Phase 1 extensions**: `zenoh-pico` C++ wrappers and `IpcLogAppender` reusing local shared-memory topic names and borrowed slices for `PlotJuggler`, `Foxglove`, `rqt`, and `awakelion-viewer`, plus `rt_publisher.hpp`, `rt_subscriber.hpp`, and `blackboard.hpp`.

## Verification

Covered by [test_ipc_pubsub.cpp](../../test/test_ipc_pubsub.cpp) and [test_fbs_pubsub.cpp](../../test/test_fbs_pubsub.cpp):

- Compile-time concept checks (`PublisherLikeCpt`, `SubscriberLikeCpt`), channel dispatch (`Inline` / `RawPool` / `SerializedPool`), and wire-view rejection.
- End-to-end `miniawarch.flatbuffers` rule and `fbs_traits_gen` reflection across `test/fbs/*.fbs` and `miniawarch-comm-msgs`, including `force_align: 16`, root `file_identifier`, and `subscribe(out)` field reset.
- Multi-process `fork()` zero-copy transfers, repeated `SIGKILL` publisher restarts with live old `ReadHandle` retention, `SIGKILL` vs `SIGSTOP` subscriber reclamation (including 7 dead subscribers pinning 7 slots in an 8-slot pool), and exact sequential gap verification.
