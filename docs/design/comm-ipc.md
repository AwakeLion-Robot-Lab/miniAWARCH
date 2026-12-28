# Shared-memory IPC design (`miniawarch-comm-ipc`)

English | [简体中文](comm-ipc.zh_CN.md) | [Design Index](README.md)

## Terminology

| Term | Meaning |
| --- | --- |
| **SMP & Weak Memory Ordering** | Symmetric multiprocessing where multiple cores share one main memory. Weakly ordered CPUs such as ARM64 allow cores and compilers to reorder reads and writes, requiring explicit atomic memory ordering for cross-core visibility. |
| **Cache Line & False Sharing** | The minimum unit of transfer between CPU caches and RAM (typically 64 bytes). Frequent writes by multiple cores to distinct variables on the same cache line repeatedly invalidate peer caches, causing false sharing. |
| **Seqlock** | A single-writer, multi-reader lock-free synchronization pattern. The writer advances a sequence counter to an odd number before writing and an even number afterward; readers check that the counter stays even and unchanged around the read. |
| **Topic & Channel Mode** | A hierarchically named single-writer, multi-reader shared-memory stream (such as `imu` or `robot/sensors/imu`). Compile-time dispatch selects `Inline` (small fixed POD `<= 64 B`), `RawPool` (large fixed or variable-length POD), or `SerializedPool` (FlatBuffers non-POD). |
| **Loan / Borrow Handles** | `WriteHandle` and `ReadHandle`, process-local move-only RAII handles that translate shared slot indices into valid local virtual addresses and release slot ownership on scope exit. |
| **OFD Byte Lock** | A Linux Open File Description byte-range lock bound to an individual open file description. The kernel releases it immediately upon `SIGKILL`, enabling reliable liveness detection and dead-slot reclamation. |
| **Session (`session_t`)** | Reference-counted subscriber mapping state that keeps old shared-memory mappings readable for surviving `ReadHandle` objects after a publisher restarts on a replacement segment. |
| **Blackboard (`Blackboard`)** | A named shared-memory key-value segment for random-access latest-value state such as runtime parameters, flags, and coordinate transforms (TF), supporting lock-free reads, monotonic TTL expiration, per-slot multi-writer isolation, and parent-chain aliases. |
| **Local IPC Service (`ServiceServer` / `ServiceClient`)** | A broker-free request/response endpoint bound to a Linux abstract-namespace `AF_UNIX` `SOCK_SEQPACKET` address (`\0aw_svc_<encoded>`), supporting POD and FlatBuffers payloads, compile-time contract verification, single-descriptor `WaitSet` integration, and kernel-reclaimed crash cleanup. |

## Overview

Processes on a multi-core ARM64 Linux robotics board exchange three distinct shapes of data: continuous streams (IMU samples, camera frames, LiDAR point clouds, actuator commands), random-access latest state looked up by name (PID gains, mode flags, coordinate transforms), and control-plane request/response calls (lifecycle transitions, calibration triggers, structured diagnostic queries). Sending high-rate streams or shared state through kernel sockets copies payloads repeatedly across the user-kernel boundary; adding a central broker daemon or cross-process mutexes increases tail latency and leaves wedged locks behind after an abrupt crash.

`miniawarch-comm-ipc` builds a broker-free local communication layer on top of [osal/shm](osal.md#shared-memory-osalshm), [utils/seqlock](utils.md#alignment-queues-and-seqlock), and [utils/mempool + utils/packet_buffer](utils.md#shared-memory-pool-utilsmempool-and-packet-buffer-utilspacket_buffer). Continuous streams go through one `Publisher<MsgT>` / `Subscriber<MsgT>` interface that dispatches at compile time to an inline ring, a zero-copy memory pool, or a FlatBuffers pool sharing the same wire format with `miniawarch-comm-web` to avoid on-board transcoding. Random-access state lives in hierarchical shared-memory `Blackboard` segments, which also back cross-process static and dynamic coordinate transforms (`comm/tf`). Control-plane request/response calls travel over `ServiceServer` and `ServiceClient` (`comm/ipc/service`) using Linux abstract `AF_UNIX` `SOCK_SEQPACKET` sockets with zero background threads and single-descriptor `WaitSet` integration.

The framework owns shared mappings, lock-free reads and writes, crash-safe slot reclamation, reconnection sessions, and miss counters. Applications choose buffer depths from peak rates and memory budgets, decide how to respond to missing samples, and schedule reconnection, cleanup, and liveness probes outside real-time loops.

## Design thinking

### Part 0: SMP communication design under weak memory ordering models

Lock-free shared-memory code that holds up cleanly on an x86 laptop can silently tear payloads, expose stale flags, or misbehave unpredictably once moved to a multi-core ARM64 board such as a Jetson or Raspberry Pi. Before designing individual channels or key-value tables, four compiler, hardware, and operating-system realities shape the entire communication architecture:

1. **Both compilers and hardware reorder memory operations: x86 habits fail on ARM64**
   - **What it is**: Source-code order does not guarantee actual memory-access order. Compilers at `-O2`/`-O3` freely reorder independent loads and stores as long as single-threaded results stay unchanged. At the hardware level, multi-core symmetric multiprocessors (SMP) layer **Store Buffers** and **Invalidate Queues** onto MESI cache coherency so cores do not stall on write misses or invalidation acknowledgments (see [Memory Barrier Principles](https://zhuanlan.zhihu.com/p/94421667)). Unflushed writes in a store buffer and unprocessed invalidations in an invalidate queue make it routine for one core to finish writing while another still reads old bytes; **x86 hardware masks most of this reordering under Total Store Order (TSO), whereas ARM64 adopts a weak memory model where both the CPU pipeline and the compiler reorder independent loads and stores freely.**
   - **Why it shapes the design**: Writing "update payload first, flip flag second" gives no guarantee on ARM64 that another core sees them in that order; a reader can observe the new flag while still reading stale bytes. C++ memory ordering constrains memory-access reordering **within a single thread**, then pairs across threads to establish `synchronizes-with` and `happens-before` visibility (see [Memory Model and Memory Order](https://www.cnblogs.com/gaoxingnjiagoutansuo/p/16383137.html)). Between `Relaxed` (atomicity only, suited for plain counters), `Acquire-Release` (no prior access sinks past release, no later access floats ahead of acquire), and `Sequential Consistency` (strict global order at maximum barrier cost), every cross-core handoff in `miniawarch-comm-ipc` uses paired `Acquire-Release` causality. Writers finish payload updates before a `release` publication and readers `acquire` the version before reading payload bytes, eliminating hidden x86 assumptions, mutex kernel transitions, and unnecessary full-system barriers on hot paths.

2. **Lock-free readers will inevitably collide with live writers**
   - **What it is**: Real-time streams require readers never to stall writers, meaning a reader can inspect a memory slot while the writer is actively overwriting it. Even when the reader detects a version mismatch afterward and retries, unconstrained plain reads against a concurrent write remain undefined under modern C++ concurrency rules and can be hoisted past version checks on weak hardware.
   - **Why it shapes the design**: Guaranteeing tear-free reads with zero locks requires two complementary choices. First, every optimistic payload read and its surrounding version checks sit inside paired memory-ordering barriers (a write fence after marking a write in progress and a read fence between payload loads and closing version verification). Second, collision probability scales with copy duration: tiny messages of a few dozen bytes can retry cheaply in place, whereas megabyte camera frames stretch the write window too far and require separating large payload storage from lightweight index publication. That trade-off directly drives the 64-byte channel split in Part 1.

3. **Cache-coherency traffic hurts multi-core latency more than raw compute**
   - **What it is**: SMP interconnects transfer memory in 64-byte cache lines. Whenever two hot variables share one line, a write on one core invalidates the entire line on every peer core, bouncing ownership back and forth (false sharing). On weakly ordered hardware, every unnecessary metadata line touch or monotonic clock query inside a tight loop adds measurable synchronization and pipeline stalls.
   - **Why it shapes the design**: Shared layouts are partitioned by write frequency, access role, and mutability. Hot atomic writers occupy isolated cache lines, while creation-time immutable metadata lives on separate lines so reader cores keep it stably cached in shared state. For high-rate polling of rarely changing state, a single version check short-circuits unchanged keys, and non-expiring entries skip clock reads altogether to minimize both cache traffic and barrier cost on the hot path.

4. **Shared memory cannot detect sudden process death: hot and cold paths need a clean split**
   - **What it is**: Shared memory is plain physical RAM mapped into multiple processes. When a process holding a write slot or borrow pin terminates under `SIGKILL`, destructors never execute and its shared-memory state stays frozen permanently. Conversely, asking the operating system kernel whether peers are still alive on every send or receive injects system calls and path lookups straight into real-time loops.
   - **Why it shapes the design**: The communication layer separates responsibilities cleanly from the start. High-frequency data transfer forms the hot path and executes entirely in user-space mapped RAM with zero system calls, zero mutexes, and zero heap allocations. Process liveness detection, dead-slot reclamation, segment recovery, and session probes form the cold path, delegated to Linux kernel primitives and scheduled strictly during startup, teardown, or low-rate maintenance ticks.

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

Looking at local IPC alongside the planned `zenoh-pico` TCP bridge for Foxglove, PlotJuggler, and `rqt` exposed another trade-off. If local non-POD slots held a C++-only format, the on-board bridge would decode and re-encode every frame into a cross-language wire format before sending it over TCP, followed by another decode on the host. That adds up to four conversions total, with two running on the board CPU.

What about lending a second `ReadHandle` to `zenoh_pub`? Checking physical memory ownership showed this works cleanly in two cases: fixed or contiguous variable-length POD (local readers inspect bytes in place while the bridge encodes once), and non-POD payloads that share one cross-language wire format locally and remotely. Two different byte layouts would still force two encodings and two slot buffers.

To pick a cross-language serializer backed by real numbers, round-trip latency was measured for `zpp_bits v4.7.7`, `flatbuffers v25.12.19`, `fast-cdr v2.4.0`, and `protobuf-cpp 36.2` on an AMD Ryzen 9 7945HX with MSVC 14.50, `/O2` Release, and a preallocated 512 KB slot (median of seven runs) across a 40 B `Imu`, a nested 4 KB `PathPlan`, and a variable-length 160 KB `PointCloud`:

![miniAWARCH serializer round-trip latency benchmark](../assets/diagrams/comm-serializer-benchmark.svg)

For the 4 KB `PathPlan`, FlatBuffers took `380.3 ns` to encode, verify, and read, including `29.2 ns` on the read side. Fast-CDR took `2337.6 ns`, and Protobuf took `2548.9 ns` with generated messages and `3166.1 ns` through C++ structs. The 160 KB point cloud took `2.65 µs` with FlatBuffers, including `18.9 ns` per reader. With Foxglove and MCAP compatibility built in, [serializer.hpp](../../include/miniawarch/comm/serializer.hpp) uses `FlatBuffers v25.12.19` for `SerializedPool`. `FixedSlotAllocator`, `SerializerTraits<MsgT>`, and `Serializer<MsgT>` encode backward from the end of a preallocated slot, and the 24-byte `PacketBuffer::Descriptor` plus 32-byte `MemPool::ReadHandle` carry the resulting `(offset, size)` slice with zero extra handle overhead.

Integrating `.fbs` schemas raised one more engineering question: how to move channel dispatch and metadata maintenance to build time and compile time to eliminate manual boilerplate and configuration drift. Manually wrapping `RawVariable<HeaderT>`, repeating `file_identifier` and `force_align` in C++, or passing a wire-view type `Foo` into `Publisher<Foo>` invites subtle mistakes.

An initial attempt considered adding a plain `bool` field inside a `.fbs` `struct` so C++ could deduce variable-length channels from `flatc` output. Inspecting `flatc --cpp` revealed two hard limits: FlatBuffers forbids default values on `struct` fields (so a runtime `bool` cannot be evaluated at compile time and occupies real payload bytes), and `flatc --cpp` omits custom `.fbs` attributes (`(raw_variable)`), root `file_identifier` strings, and recursive `force_align` requirements from generated C++ traits.

Drawing from ROS 2 `rosidl_generator_traits`, the workflow splits into two cooperating stages:

- **Build-time reflection traits generation**: `rule("miniawarch.flatbuffers")` in [flatbuffers.lua](../../xmake/rules/flatbuffers.lua) runs `flatc --cpp --gen-object-api --gen-name-strings` and `flatc -b --schema --bfbs-filenames` on each `.fbs` file, then invokes [fbs_traits_gen.cpp](../../tools/fbs_traits_gen.cpp) on the `.bfbs` binary schema to emit `*_traits.hpp` carrying `is_raw_variable_v<T>`, `channel_mode_v<T>`, `FlatBuffersTableMeta<FooT>` (root `file_identifier` and recursive `force_align`), and `static_assert` cross-checks. Annotating `(raw_variable)` on a `table` or exceeding 64-byte alignment fails the build immediately.
- **Compile-time lookup and automatic binding**: [layout.hpp](../../include/miniawarch/comm/layout.hpp) provides `consteval layout::getChannelMode<MsgT>()` and auto-binds `TypeTag<MsgT>` from `GetFullyQualifiedName()`. [serializer.hpp](../../include/miniawarch/comm/serializer.hpp) provides a generic `FlatBuffersNativeTableCpt<MsgT>` specialization (unpacking into a fresh temporary before move-assigning `out` to clear absent fields with strong exception safety), while `TopicContract<MsgT>` rejects wire-view `Foo` parameters and conflicting specializations at compile time.

### Part 3: From lab bring-up to long-running robots

Once all three channels ran end to end, what actually happens on a real robot running for hours? Picture a camera driver publishing into an 8-slot shared-memory pool while perception, recording, and monitoring processes read independently, alongside an 800 Hz inline IMU stream. On a clean lab bench where every process exits cleanly, the early prototype layout behaved fine. Testing real field faults in standalone multi-process suites exposed three IPC-level structural flaws (and two synchronizer-level flaws covered in [comm-synchronizer.md](comm-synchronizer.md#design-thinking)):

1. **What happens to the pool when a subscriber holding a frame is killed with `SIGKILL`?**
   - In the early prototype, each `SlotMetaTable` entry held an aggregate reference count `ref` paired with a lock-free `FreeSlotRing` queue. When the publisher, process B, and process C held slot `#0`, `ref` was `3`; decrementing `ref` from `1` to `0` pushed the slot index back into `FreeSlotRing`. When `SIGKILL` killed process B while holding a `ReadHandle`, its destructor never ran, pinning `ref` permanently. Killing 7 subscribers holding 7 distinct frames in an 8-slot pool (plus 1 slot held by the publisher) froze the pool completely: the publisher's next **1,000 publishes failed** (`getDroppedCount() == 1000`).
   - First instinct: have the publisher detect a dead subscriber and decrement `ref` by 1. Two walls appear immediately: `ref = 3` never identifies which increment belonged to process B (decrementing blindly risks overwriting process C's live frame), and decrementing `ref` plus pushing into `FreeSlotRing` happened in two separate steps where a mid-step crash lost slots permanently or stalled the queue.
   - **Settled design (`MemPool` + `TopicHeader`)**: Drop both aggregate `ref` and `FreeSlotRing`. Split each slot's metadata into an 8-byte `generation` and an 8-byte `owners` bitmap: bit 0 belongs to the publisher, bits 1 through 62 belong to up to 62 subscribers, and bit 63 marks allocation in progress (publisher + process B + process C gives `owners = 0b111 = 7`). Any slot with `owners == 0` is immediately free, leaving a 64-byte `FreeAllocRing` holding the rotating scan index `idx`. Liveness is delegated to the Linux kernel: `TopicHeader` reserves bytes `192..253` (paired with `active_sub`) so each subscriber holds an exclusive Linux OFD byte lock (`F_OFD_SETLK`). On `SIGKILL` (even while the process is a zombie waiting for `waitpid()`), the kernel releases the lock immediately; a live subscriber paused with `SIGSTOP` keeps its lock intact. Calling `cleanupDeadSubscribers()` acquires released locks and clears that subscriber's bit with one idempotent atomic `fetch_and(~bit)`. Because one subscriber process may borrow multiple `ReadHandle` objects for the same slot, each `MemPool` view maintains a lock-free atomic array `local_handles_[slot]` (48-bit generation + 16-bit local count), setting the shared bit on `0 -> 1` and clearing it on `1 -> 0` with zero spinlocks.

2. **What happens when the camera driver crashes and restarts while subscribers stay running?**
   - In the early prototype, a restarted publisher unlinked the old name, created a new `/dev/shm` inode under the same topic name, and published 1,000 new frames (201, 202, 203...). A freshly started monitor received all 1,000 frames, yet the long-running subscriber received **0 / 1,000 frames** because it remained mapped to the unlinked old inode.
   - First instinct: unmap the old region and reopen the new segment as soon as the publisher exits. Wall hit: if a perception thread is still computing on frame 103 through an existing `ReadHandle`, unmapping immediately triggers a segmentation fault.
   - **Settled design**: Separate new-frame reading from old-mapping lifetime. `osal::SHM` records `(st_dev, st_ino)` identity via `getID()` and detects replacement via `isBackingReplaced()`, while `TopicHeader` cache line 2 adds `topic_state` (`Closed` on clean shutdown) and publisher OFD lock byte `191` so `isSessionOk()` detects dead or replaced publishers directly. `Subscriber` wraps its mapping, header, `PacketBuffer`, and subscriber ID inside a reference-counted `session_t` hooked into `MemPool` acquire/release callbacks (`addRef()` / `releaseRef()`). Calling `tryReconnect()` switches new reads to the replacement segment while every outstanding `ReadHandle` keeps the old `session_t` mapped even after the `Subscriber` itself is destroyed, unmapping only when the final old handle drops.

3. **With zero crashes, does an 800 Hz IMU pre-integrator or recorder receive every sample?**
   - Publishing 10 IMU frames in the early prototype delivered only frame 10 on the first read and nothing on the second; reading frame 9 followed by commits 10 through 14 jumped straight to 14 while `Publisher::getDroppedCount()` stayed at `0`. The early `PacketBuffer` stored only a single 24-byte latest descriptor in `ControlBlock` cache line 1 and kept a single writer `prev_` handle; `Inline` similarly jumped straight to the newest slot.
   - **Settled design (`PacketBuffer`)**: Keep only the monotonic progress counter `head` in `ControlBlock` cache line 1 and place `slot_count` 8-byte sequence markers (`ring_seq_`) and `slot_count` 24-byte descriptors (`ring_desc_`) after `MemPool`. That preserves the fixed 448-byte, 64-byte-aligned offset of `MemPool` while retaining `depth` historical descriptors at the tail. On the writer side, `pos_` tracks the next 0-based commit sequence and `handles_` (`handle_ring_t`) keeps up to `depth - 1` handles, releasing the oldest handle under pressure via `pool_.tryAllocSlot(slot)` while retaining at least the latest commit. On the reader side, both channel families unify their cursor as `next_pos_`. Constructing a `Subscriber` picks `ReceivePolicy::Latest` (default) or `ReceivePolicy::Sequential`, and `ReceiveInfo { sequence, missed, reconnected }`, `getMissedCount()`, and `getHistoryCapacity()` (`depth` for `Inline`, `depth - 1` for pools) report exact gaps. When a per-process `kMaxRefCount` limit temporarily blocks borrowing, `pool_.isSlotInUse()` confirms the frame is still live and leaves `next_pos_` unchanged for retry.

| Dimension | Early prototype | Current design |
| --- | --- | --- |
| Slot ownership & free tracking | Aggregate `ref` counter + lock-free `FreeSlotRing` | 64-bit `owners` bitmap + 64-byte rotating `FreeAllocRing` + lock-free `local_handles_` |
| Liveness & crash reclamation | Destructor-only; `SIGKILL` permanently pins slots | Publisher (`byte 191`) & 62 subscriber (`bytes 192..253`) Linux OFD locks + idempotent `cleanupDeadSubscribers()` |
| Reconnect & old handle safety | Single-shot mapping on construction; silent stall after restart | `SharedObjectIdentity` + `topic_state` + ref-counted `session_t` + explicit `tryReconnect()` |
| Descriptor & history window | Single latest descriptor in `ControlBlock` CL1 + writer `prev_` | `head` only in `ControlBlock` CL1 + trailing `ring_seq_` / `ring_desc_` + elastic writer `handles_` (up to `depth - 1`) |
| Delivery policy | Latest-only reads | Per-subscriber `Latest` / `Sequential` policies + `ReceiveInfo::missed` + `getMissedCount()` |

### Part 4: Hierarchical shared-memory blackboard for shared state, parameters, and transforms

Streaming topics handle continuous sensor feeds and actuator commands well, yet a running robot also shares a different kind of state across processes: coordinate transforms (TF), PID gains, safety limits, and mission flags. These entries share four traits: dozens of small typed keys, random-access latest-value reads on demand, no queue-history requirement, and far more readers than writers.

Creating a separate `Publisher` / `Subscriber` topic for every parameter multiplies `/dev/shm` mappings, ring buffers, and file descriptors. Keeping live hot-reload inside [yaml_parser.hpp](../../include/miniawarch/utils/yaml_parser.hpp) hits a different wall: disk I/O and text parsing do not belong on 1 kHz control loops. Separating cold-path YAML parsing from a dedicated shared-memory key-value segment (`/dev/shm/aw_bb_<encoded_name>`, prepending `"bb_"` before `layout::encodeTopicSHMName()` to isolate it from topic names) resolves both pressures. Drawing from `BehaviorTree.CPP` scoped blackboards and `eclipse-iceoryx/iceoryx2` shared-memory blackboards, [blackboard.hpp](../../include/miniawarch/comm/blackboard.hpp) settles four engineering trade-offs:

1. **Why freeze the key schema at creation and forbid runtime insertion, deletion, or rehashing?**
   - First instinct: allow dynamic key insertion, deletion, and table growth like `std::unordered_map`. Wall hit: modifying or resizing a shared hash table concurrently requires intra-process table locks plus cross-process locking or epoch reclamation on real-time lookup paths.
   - **Settled mechanism**: The creator constructs `Blackboard(name)` (or `Blackboard(name, parent_name)`), registers every `LocalData` key and `ParentLink` alias via overloaded `add()`, and calls `create()`. `create()` computes exact sizes for six 64-byte-aligned regions, sets `bucket_count = roundUpPow2(entry_count * 2)` so linear probing keeps load factor at or below `0.5`, writes every initial payload to buffer 0, publishes `AWBB` magic last with `memory_order_release`, and frees temporary staging memory immediately. After `create()`, `buckets[]` (plain `std::uint32_t`), `entries[]`, and `key_pool` stay permanently read-only with zero table mutexes. Readers probe without atomic bucket loads, check frozen `type_id` (`layout::getTypeID<T>()`), `sizeof(T)`, and `alignof(T)` via `matchesEntryType<T>()`, and reconstruct objects via `std::bit_cast<T>` (supporting non-default-constructible `RawPODMessageCpt<T>` structs).

2. **How do readers catch stale gains and survive mid-write `SIGKILL` without torn reads?**
   - If a pose estimator stalls or a tuning tool disconnects, silently reusing stale control gains drives unsafe actuator commands. Overwriting a single buffer in place also leaves readers without a readable snapshot if `SIGKILL` terminates the writer halfway through a payload copy.
   - **Settled mechanism**: `LocalData` slots separate read-only `entry_t` metadata from a dedicated 64-byte `ctrl_slot_t` holding `count`, `slot_seq[2]`, `timestamp_ns[2]`, `expiration_ns[2]`, and per-slot OFD lock byte `63`, paired with two 64-byte-aligned payload buffers (`2 * slot_stride`) in `data_pool`. Every `set()` writes into the inactive buffer `(count & 1)`, updates `timestamp_ns` and `expiration_ns`, closes `slot_seq` even with `memory_order_release`, and publishes `count + 1` last to switch the active buffer atomically. If `SIGKILL` terminates a writer before `count` advances, `count` still selects the untouched previous buffer so readers continue receiving valid snapshots without interruption. `readSlotWithMeta<T>()` evaluates `CLOCK_MONOTONIC` expiration lazily (omitting `MonotonicTimePoint::now()` on `Duration::max()` and zero-TTL slots via `details::isExpiredTimestampLazy()`) and loads payload bytes inside one `slot_seq` bracket (`s1 == s2`); `isExpired(key)` checks the same atomic triple via `storage_t::isSlotExpired()`, `getCount(key)` returns `count` without copying payload bytes, and `SlotHandle<T>` caches validated `(slot_stride_, slot_index_)` at `resolve()` time alongside `readIfChanged(last_count)` for single-`acquire`-load polling on unchanged keys.

3. **How do multiple processes and threads write safely with zero `std::mutex` and zero hot-path system calls?**
   - Sharing one `fd` across threads breaks Linux OFD byte-lock isolation, while calling `fcntl(F_OFD_SETLKW)` on every `set()` spends roughly two microseconds inside the kernel per overwrite.
   - **Settled mechanism**: `Blackboard` is move-only, and each instance (along with each ancestor in its `scope_t` chain) owns an independent `SHM` descriptor (`fd`). `create()` holds only the creator liveness OFD lock at `header_t` byte `127` and claims no slot write locks, allowing attaching peers to write disjoint keys concurrently. Each `storage_t` maintains a local `owned_slots` byte array of length `slot_count`: the first `set(key, value)` on an instance checks type metadata, claims a non-blocking per-slot OFD lock (`tryLockRange()` on `ctrl_slots_offset + slot_index * 64 + 63`), throws `std::system_error(EWOULDBLOCK)` if another instance holds that key, and caches ownership in `owned_slots[slot_index] = 1`. Every subsequent `set()` bypasses `fcntl` completely and updates the inactive buffer purely in user space. `releaseWrite(key)` voluntarily unlocks a slot for handoff, and object destruction or `SIGKILL` closes `fd` so the kernel releases all held locks automatically; the next writer heals any odd `slot_seq` left on the inactive buffer via `(old_seq & 1) ? old_seq + 2 : old_seq + 1`. Owner liveness uses byte `127` and `BBState::Active` / `BBState::Closed`, verified end to end by `isSessionOk()`.

4. **How do subsystems isolate private keys while sharing parent-level global keys?**
   - An arm or chassis subsystem needs local private keys alongside transparent access to global keys such as mapping local `"pid"` to parent `"control/pid"`. Changing parent pointers or aliases at runtime would race with lock-free lookups.
   - **Settled mechanism**: `Blackboard(name, parent_name)` records `parent_name` at the start of the child `key_pool`. Calling `add(local_key, parent_key)` stages an immutable `entry_type_t::ParentLink` entry; `create()` attaches the parent chain (validating acyclic depth up to `kMaxHierarchyDepth = 16` via `visited_chain_t`) and verifies every alias target resolves to a valid `LocalData` slot before creating the child segment. Pure-alias child segments (`slot_count == 0`, `data_pool_bytes == 0`) require zero `ctrl_slot_t` or `data_pool` storage.

### Part 5: Cross-process coordinate transforms (TF): frame conventions, compact POD, and multi-hop trade-offs

Once `Blackboard` solved random-access shared state, another shared structure touched by almost every robotics process came next: coordinate transforms (TF). Odometry refreshes `World -> Base`, a gimbal driver updates `Base -> GimbalYaw -> GimbalPitch`, perception projects camera detections into `World`, and estimators look up cross-branch paths such as `Imu -> Optical`. Meeting zero heap allocation, parallel lock-free multi-process writes, and deterministic nanosecond reads on constrained embedded boards required settling four concrete questions:

1. **How do `from(parent) -> to(child)`, `target -> source`, basis transition matrices, and active rotations fit together?**
   - One frequent source of confusion is that ROS 2 `tf2` writes `lookupTransform(target_frame, source_frame)` while tree edges and `miniAWARCH` write `lookupTransform<FromT, ToT>()`. Both take $A$ as the first argument and $B$ as the second argument and return the exact same rigid-body transform ${}^A T_B$, read from two complementary views:
     - **Frame pose view (`from(parent) -> to(child)`)**: describes the pose of child frame $B$ inside parent frame $A$. In linear algebra, its rotational block $R$ is the **basis transition matrix** $P$ from parent basis $\alpha$ to child basis $\beta$ ($\beta = \alpha P$), so coordinates of the same vector satisfy $v_{\text{Parent}} = P\,v_{\text{Child}}$ and downward tree chains compose as ${}^A T_C = {}^A T_B \cdot {}^B T_C$.
     - **Point projection view (`source -> target`)**: converts coordinates expressed in `source` ($B$) into `target` ($A$) by cancelling adjacent subscripts on left multiplication: $p_{\text{target}} = {}^{\text{target}}T_{\text{source}} \cdot p_{\text{source}} = R\,p_{\text{source}} + t$. Accordingly, `cast<ToT>(pose)` in [tf_traits_impl.hpp](../../include/miniawarch/impl/utils/tf_traits_impl.hpp) computes `lookupTransform<ToT, FromT>() * pose`, placing the destination frame `ToT` first and the pose's source frame `FromT` second.
     - **Why the basis transition matrix also equals the active rotation matrix**: transposing $P$ once produces $P^T$, the passive coordinate change along `Parent -> Child` ($v_c = P^T v_p$); transposing a second time from passive coordinate change back to active rotation returns $(P^T)^T = P$. Physically, mapping a body-fixed point $v_c$ into the parent frame equals aligning the child rigid body with the parent frame first (where the point sits at $v_c$), then actively rotating the body by $P$ to the child orientation and adding translation $t$. For a 1D shift `World -> Base` of $t = (+1, 0, 0)$, a point at $(2, 0, 0)$ in `Base` maps to $(3, 0, 0)$ in `World`; for a $+90^\circ$ counter-clockwise `Child` frame, $(1, 0)^T$ in `Child` left-multiplied by $P = R(+90^\circ)$ lands at $(0, 1)^T$ in `Parent`.

2. **Why store edges as compact `64 B` PODs, separate static and dynamic trees, and allocate one blackboard slot per edge?**
   - `Blackboard` slots require `RawPODMessageCpt` payloads (standard-layout, trivially copyable, zero implicit padding). Packing `Translation` (`24 B`), Hamilton unit quaternion `Rotation` (`32 B`), and monotonic `stamp_ns` (`8 B`) into `StampedTransform<double>` fills one exact `64 B` cache line (`StampedTransform<float>` uses an explicit zero-initialized 4-byte `reserved` field for `40 B`). A 6-edge robot tree occupies `336 B` locally and `2,048 B` total in `/dev/shm` with zero heap allocation (compared to `tfl`, which preallocates `8.79 MB` for 64 frames and `140.6 MB` at its default 1,024 frames to support runtime registration and history buffers).
   - Fixed extrinsics and dynamic joints have distinct lifecycles: `StaticTransform` enforces `FixedChildLinksCpt` to prune all mutators at compile time, pulls all edges once into local `tree_` at attachment, and runs runtime reads with zero atomic loads and zero shared-memory copies. `DynamicTransform` registers one `Blackboard` slot per directed edge `"<ParentName>-><ChildName>"` so each edge owns an isolated Linux OFD lock byte `63` and independent monotonic TTL, enabling parallel multi-process writers and minimal subset attachments.
   - Under 1-writer + 1-reader contention (GCC 13.3, `-O3 -DNDEBUG -DEIGEN_DONT_PARALLELIZE`, Ryzen 9 7945HX), cross-process `miniAWARCH comm` recorded `0` failures with `p99.9` of `220 ns` (10 kHz) and `471 ns` (busy write); in-process threaded `ROS 2 tf2` hit `std::mutex` contention at `23.3 µs` and `57.8 µs` `p99.9`, while `tfl` returned `119` and `13.3%` empty reads under multi-edge time-window gaps and its 64-retry seqlock cap. This defines the module's scope boundary clearly: runtime dynamic string frame registration and historical SLERP interpolation belong to `tfl` and `ROS 2 tf2`, while `miniAWARCH` targets compile-time fixed topologies and deterministic latest-state cross-process synchronization.

3. **Why did the first multi-hop prototype spend ~40 ns per hop, and how did staying in POD yield a 3x speedup?**
   - The initial prototype materialized `manif::SE3` on every edge and called `SE3Base::compose()`. Benchmarks showed `186.2 ns` for 5 hops and `422.7 ns` for 10 hops (`38–42 ns` per hop), spent expanding every quaternion into a full `3x3` rotation matrix, constructing temporary `manif::SO3` objects, and running norm and optional-Jacobian checks on every hop.
   - **Settled mechanism**: `Transform<Scalar>` already encodes the complete rigid transform $(t, q)$, so the entire `From -> LCA -> To` chain composes directly in POD arithmetic: vector rotation via two cross products ($u = 2(q_v \times v)$, $\text{rotate}(q, v) = v + q_w u + q_v \times u$), Hamilton quaternion multiplication, and unit-conjugate inversion $(-\text{rotate}(q^{-1}, t), q^{-1})$. Multi-hop paths normalize once at the end under `details::kPathNeedsNormalize` (cancelling accumulated drift and mixed `float`/`double` promotion error) and fill `manif::SE3` coefficients directly once on demand (`details::toSE3Unchecked()`). Local 5-hop and 10-hop queries dropped to `56–57 ns` and `138 ns` (`3.1x–3.3x` faster).

4. **Why does `FastTF` remain faster on 10-hop V-tree lookups, and why settle specifically on validation hoisting plus two-phase sync/compose?**
   - On the 10-hop cross-branch V-tree (`L5 -> R5`), `FastTF` measured `72.0 ns`, `miniAWARCH utils` measured `138 ns`, and pre-hoist `miniAWARCH comm` measured `188–192 ns`. The gap separates into two distinct costs:
     - **Representation trade-off**: `FastTF` stores pre-expanded `128 B` `Eigen::Isometry3d` (`4x4` matrices) per edge for single-process unlocked reads without end-of-path normalization, trading `2.3x` memory for SIMD-friendly `4x4` matrix multiplies. `miniAWARCH` preserves `56 B` / `64 B` compact `(t, q)` PODs so dynamic edges transfer in one `/dev/shm` cache line with zero matrix expansion on write and a single final normalization on multi-hop reads.
     - **Removable cross-process hot-path overhead (validation hoisting + two-phase split)**: Inspecting the extra `54–70 ns` in `comm` over `utils` showed that `tryAccumulateTransform()` re-ran `isUnitRotation()` (squared norm, `std::isfinite`, and branch) on every traversed edge on every query, including count-unchanged `DynamicTransform` hits and immutable `StaticTransform` edges, while interleaving early-return branches inside the arithmetic chain and inhibiting compiler scheduling.
     - **Settled mechanism**: Add a 1-byte `valid` flag to `BaseTransform::edge_meta_t` (`40 B`/edge) and hoist `isUnitRotation()` to the three data-entry boundaries: once per edge during `StaticTransform` creation and `pullAllImmutableOnce()`; once per write inside `DynamicTransform::setTransform()`; and only on the `cur_count != meta.count` slow path of `DynamicTransform::syncEdge()` (on corrupted data, `tree_` keeps its prior valid transform while `edge_meta_` records `snap->count` and `valid = false`, avoiding repeated `/dev/shm` copies on unchanged corrupted counts). Split `comm::tryLookupTransform()` (also exported as `mar::tf::tryLookupTransform()`) into Phase 1 (`syncValidateChain()`, syncing dynamic edges via `syncEdge()`, reading `edge_meta_.valid` on static edges, and validating raw `mar::tf::TransformTree` sources) followed by Phase 2 (branchless `accumulateVerifiedTransform()` over local contiguous mirrors).
     - **Measured barriered results (GCC 13.3, `-O3 -DNDEBUG -DEIGEN_DONT_PARALLELIZE`, Ryzen 9 7945HX)**: 5-hop downward `comm::tryLookupSE3` dropped from `102.5 ns` to `84.2 ns` (`tryLookupTransform` `78.7 ns`), 5-hop cross-branch LCA dropped from `91.7 ns` to `80.0 ns` (`+9.1 ns` over local `utils`), and 10-hop all-dynamic V-tree dropped from `187.8 ns` to `154.9 ns` (`tryLookupTransform` `150.9 ns`, leaving `+17.0 ns` total cross-process overhead across 10 dynamic edges, or `1.7 ns/edge`), with single-edge writes at `6.4 ns`.
     - **Deliberate exclusions from core**: Caching parallel local `3x4` affine matrices only pays off on read-heavy matrix-output workloads while adding matrix expansion on every write, matrix-to-quaternion conversion on `Transform`/`manif::SE3` outputs, and `152 B`/edge local storage; adding a shared global tree version counter introduces cross-core cache-line contention across concurrent writers; caching root-relative prefixes suffers numerical cancellation when `Root -> LCA` spans kilometer-scale world coordinates.

| Iteration | 5-hop down `comm` | 5-hop LCA `comm` | 10-hop V-tree `comm` | Single-edge write | Storage and concurrency profile |
| --- | --- | --- | --- | --- | --- |
| Initial (per-hop `manif::SE3`) | `175.4 ns` | `186.2 ns` (`utils`) | `420.9 ns` | `10.7 ns` | `64 B`/edge `/dev/shm`; `3x3` matrix expansion every hop |
| Second (POD multi-hop compose) | `102.5 ns` | `91.7 ns` | `187.8 ns` | `4.9 ns` | `64 B`/edge POD preserved; per-query unit check on every hop |
| Current (hoisted validation + two-phase) | `84.2 ns` (POD `78.7 ns`) | `80.0 ns` | `154.9 ns` (POD `150.9 ns`) | `6.4 ns` | `64 B`/edge `/dev/shm` unchanged; `40 B`/edge `edge_meta_t`; `17.0 ns` IPC overhead across 10 edges |

### Part 6: Broker-free local request/response services (`comm/ipc/service`)

Control-plane commands such as lifecycle transitions, sensor calibration triggers, and structured diagnostic queries need paired request/response delivery with per-call correlation, bounded timeouts, explicit server error reporting, and immediate disconnect notification. Mapping those calls onto two shared-memory pub/sub topics requires hand-building a multi-client routing table, an extra polling or wakeup loop, and per-client reply channels.

Four Linux kernel and concurrency constraints shaped [service.hpp](../../include/miniawarch/comm/ipc/service.hpp):

1. **Linux abstract-namespace `AF_UNIX` `SOCK_SEQPACKET` transport**:
   - `SOCK_SEQPACKET` delivers reliable, ordered, message-boundary-preserving frames in one `sendmsg(2)` / `recvmsg(2)` call while setting `MSG_TRUNC` when an incoming message exceeds the receiver buffer, eliminating stream reassembly state machines.
   - Binding an abstract address (`\0aw_svc_<prefix<=64>_<16hex_fnv1a64>`, reusing `layout::encodeTopicSHMName()` validation and FNV-1a hashing) requires zero filesystem path cleanup: when a server terminates under `SIGKILL`, the kernel reclaims the address immediately so a replacement server binds with zero `EADDRINUSE` window, while duplicate live servers fail immediately with `EADDRINUSE`.
   - Every socket sets `SOCK_NONBLOCK | SOCK_CLOEXEC` and transmits with `MSG_NOSIGNAL | MSG_DONTWAIT`, preventing `SIGPIPE` termination and ensuring slow clients never stall server dispatch.

2. **Constant single-descriptor `WaitSet` integration with zero background threads**:
   - Exposing every accepted client socket directly to `mar::WaitSet<MaxEntries>` would make `WaitSet` slot consumption grow with `max_clients` and force callers to mutate the wait set on every client connect or disconnect.
   - `ServiceServer` aggregates `listen_fd_` and all accepted client descriptors behind one internal `epoll_create1(EPOLL_CLOEXEC)` descriptor returned by `getWaitFD()`. Linux allows `ppoll(2)` to monitor an `epoll` fd directly, so each `ServiceServer` occupies exactly one `WaitSet` slot regardless of active client count while spawning zero background threads.

3. **Compile-time wire contract and dual payload paths**:
   - Every request and response frame begins with a 32-byte, 8-byte-aligned `service_frame_header_t` carrying `magic` (`0x56535741U`, `"AWSV"`), `version` (`1`), frame `kind`, `ServiceError`, 64-bit `request_id`, compile-time 64-bit `kContractHash` (combining both `ReqT` and `RespT` `TopicContract` `typeID`, `typeSize`, `typeAlign`, and `serializerID`), and `payload_size`.
   - The server validates `service_frame_header_t` and `kContractHash` via `validateRequestHeader()` before checking `MSG_TRUNC` and payload lengths, so an oversized request with a mismatched contract reports `ContractMismatch`.
   - `RawPODMessageCpt` payloads transmit via two-element `iovec` scatter/gather and reconstruct on receive via `std::bit_cast<T>` (supporting non-default-constructible POD types with zero extra heap allocation). FlatBuffers payloads (`HasSerializerTraitsCpt`) encode and decode inside construction-time `kCacheLineSize`-aligned `service_aligned_buffer_t` workspaces.

4. **HORUS-style client call modes and detached `PendingCall` safety**:
   - `ServiceClient` unifies blocking `call()`, optional `callOptional()`, exponential-backoff `callResilient()` (retrying only transient errors `Timeout`, `NoServer`, and `Transport` within one monotonic deadline budget), and pipelined non-blocking `callAsync()` returning move-only `PendingCall<RespT>`.
   - `ServiceClient` and outstanding `PendingCall<RespT>` handles share ownership of `details::service_client_state_t<RespT>` via `std::shared_ptr`, so destroying a `ServiceClient` while a `PendingCall` remains live stays memory-safe and dropping an unconsumed `PendingCall` immediately frees its `in_flight_` slot.

## Requirements and real-time boundaries

Linked to [PRD.md](../PRD.md): `R-RT-01` through `R-RT-06`, `R-COMM-01` through `R-COMM-03`, `R-COMM-05` through `R-COMM-09`, and `R-COMM-11`.

- **Hot path (`noexcept`, lock-free, zero heap)**: `publish()`, `tryLoan()`, `tryBorrow()`, `Inline` and `RawPool` `subscribe()`, `Serializer<MsgT>::tryView()`, `Blackboard::get()`, `Blackboard::getCount()`, `Blackboard::has()`, `Blackboard::isExpired()`, `SlotHandle::read()`, `SlotHandle::readWithMeta()`, `SlotHandle::readIfChanged()`, `SlotHandle::isExpired()`, `SlotHandle::getCount()`, and all `get*` counters execute with zero heap allocations and zero locks. Repeated `Blackboard::set()` and `SlotHandle::write()` calls after the first write to a key execute purely in user space with zero mutexes, zero heap allocations, and zero system calls. Unpacking a `SerializedPool` message with `subscribe(out)` may allocate dynamic `std::string` or `std::vector` members; inspect frames in place with `tryView(*handle)` on real-time loops.
- **Cold path and control-plane RPC (fail-fast and kernel primitives)**: `Publisher` and `Subscriber` constructors, `Blackboard` constructors, `Blackboard::add()`, `Blackboard::create()`, `Blackboard::resolve()`, first-time `Blackboard::set()` / `SlotHandle::write()` (acquiring the per-slot OFD lock), `Blackboard::releaseWrite()`, `BaseSubscriber::isSessionOk()`, `Blackboard::isSessionOk()` (kernel probes via `fcntl(F_OFD_GETLK)` and `SHM::isBackingReplaced()`), `tryReconnect()`, `cleanupDeadSubscribers()`, and `ServiceServer`/`ServiceClient` socket I/O run outside hard real-time loops (for real-time callers issuing infrequent control RPCs, `ServiceClient::callAsync()` plus `PendingCall::check()` perform non-blocking socket operations without sleeping). Constructors and creation methods validate names, depth (`power of 2 >= 2`), capacity, schema entries, header metadata, type ID, alignment, and serializer ID, throwing typed exceptions immediately on mismatch.
- **Process boundary**: Create endpoints after `fork()` or `exec()`. Inheriting a file description across `fork()` shares OFD locks or listening sockets until every sharing process closes its descriptor. Finish using every `WriteHandle` before destroying its `Publisher`.

## Use cases

| Scenario | Setup | Trigger | Expected behavior |
| --- | --- | --- | --- |
| Mixed-rate readers on one IMU topic | `Publisher<ImuSample>("sensors/imu")` publishing at 800 Hz; estimator attaches with `ReceivePolicy::Sequential` and monitor attaches with `ReceivePolicy::Latest`. | Both processes read concurrently at 1 kHz and 50 Hz. | Estimator drains retained samples in order (`ReceiveInfo::missed == 0`); monitor reads the newest commit and sees exact skip counts in `ReceiveInfo::missed`. |
| Zero-copy camera sharing across restart and crash | 8-slot `RawPool` topic `camera/left` shared by perception and recording subscribers. | One subscriber receives `SIGKILL` while borrowing a frame, or the camera publisher restarts under the same topic name. | `pub.cleanupDeadSubscribers()` reclaims dead subscriber pins without disturbing live readers; `sub.tryReconnect()` attaches surviving readers to the replacement segment while existing `ReadHandle` objects finish reading old frames. |
| Hierarchical shared blackboard with TTL | Root blackboard `robot/state` registers `control/pid`; child blackboard `robot/arm` adds alias `add("pid", "control/pid")` and calls `create()`. | Control loop reads `child.get<PidParams>("pid", now)` at 1 kHz while a writer updates with 200 ms TTL; owner later exits with `SIGKILL`. | Reads stay lock-free and heap-free, double buffering preserves the previous snapshot across mid-write termination, entries expire past 200 ms, and `isSessionOk()` detects owner loss immediately so a restarting owner recovers cleanly. |
| Broker-free local control-plane service | `ServiceServer<AddServiceSpec>` registers its single `getWaitFD()` in `WaitSet<4>` and serves multiple clients. | Clients invoke `call()`, `callResilient()`, and pipelined `callAsync()`, and the server process restarts after `SIGKILL`. | `WaitSet` wakes on client connects and requests using 1 slot total, mismatched payload contracts return `ContractMismatch`, kernel reclaims the abstract address on `SIGKILL`, and surviving `auto_connect` clients reconnect on the next call. |

## Usage and public API

Headers:
- [miniawarch.hpp](../../include/miniawarch/miniawarch.hpp) (unified umbrella facade)
- [layout.hpp](../../include/miniawarch/comm/layout.hpp), [serializer.hpp](../../include/miniawarch/comm/serializer.hpp), [blackboard.hpp](../../include/miniawarch/comm/blackboard.hpp), [tf.hpp](../../include/miniawarch/comm/tf.hpp)
- [base_publisher.hpp](../../include/miniawarch/comm/base_publisher.hpp), [base_subscriber.hpp](../../include/miniawarch/comm/base_subscriber.hpp)
- [publisher.hpp](../../include/miniawarch/comm/ipc/publisher.hpp), [subscriber.hpp](../../include/miniawarch/comm/ipc/subscriber.hpp), [service.hpp](../../include/miniawarch/comm/ipc/service.hpp)

All public IPC, blackboard, and serializer types live in `mar::comm` / `mar::comm::ipc` and are re-exported one hop into `mar::`; `comm/tf.hpp` symbols are exported in both `mar::comm` and `mar::tf`. Construct fixed-size topics with `mar::Publisher<MsgT>(topic, depth)` (default depth 64 for `Inline`, 8 for pools). Construct variable-length `RawPool` and `SerializedPool` topics with `mar::Publisher<MsgT>(topic, capacity, depth)`. Subscribers attach with `mar::Subscriber<MsgT>(topic, policy)` and read capacity and depth from `TopicHeader`.

```cpp
#include "miniawarch/comm/ipc/publisher.hpp"
#include "miniawarch/comm/ipc/subscriber.hpp"

struct Frame {
    std::uint64_t timestamp_ns;
    std::byte pixels[640 * 480];
};

// Large POD (> 64 B) routes automatically to zero-copy RawPool
mar::Publisher<Frame> pub("camera/left", 8);
mar::Subscriber<Frame> sub("camera/left", mar::ReceivePolicy::Sequential);

if (auto loan = pub.tryLoan())
{
    loan->as<Frame>()->timestamp_ns = 1'000'000ULL;
    pub.publish(std::move(*loan));
}

mar::ReceiveInfo info {};
if (auto frame = sub.tryBorrow(info))
{
    const auto ts = frame->as<Frame>()->timestamp_ns;
    (void)ts;
}
```

For FlatBuffers native tables (for example `mar::msg::LogT` from `miniawarch-comm-msgs`), borrow a handle and verify in place:

```cpp
if (auto loan = log_sub.tryBorrow())
{
    if (const auto* view = mar::Serializer<mar::msg::LogT>::tryView(*loan))
    {
        // Keep `loan` alive while reading fields on `view`
        (void)view;
    }
}
```

## Implementation and wire layout

### Topic name encoding

Topics accept a single segment such as `imu` or a hierarchy such as `robot/sensors/imu`. `layout::encodeTopicSHMName()` validates every segment, replaces slashes with underscores in the first 200 characters, and appends the full name's FNV-1a digest as 16 hexadecimal digits. `SHMType::Normal` prepends `aw_` under `/dev/shm`, so `robot/imu` and `robot_imu` map to distinct shared-memory objects.

### Fixed-size POD pipeline (`Inline` and fixed `RawPool`)

![miniAWARCH fixed-size POD shared-memory IPC pipeline](../assets/diagrams/comm-ipc-pipeline.svg)

### Variable-length and non-POD pipeline (variable `RawPool` and `SerializedPool`)

![miniAWARCH variable-length and non-POD shared-memory IPC pipeline](../assets/diagrams/comm-ipc-variable-pipeline.svg)

### Shared-memory byte layout

Offsets start at byte 0 of the topic mapping. Inline topics place the seqlock ring directly after `TopicHeader`; pool topics place `PacketBuffer`, `MemPool`, and the trailing descriptor ring in order.

| Section | Header | Layout and responsibility |
| --- | --- | --- |
| `TopicHeader` | [layout.hpp](../../include/miniawarch/comm/layout.hpp) | 256 bytes, 64-byte aligned. Line 0 stores `AWIPC` magic, `type_size` (0 for serialized objects), `type_align` (`Serializer::kSlotAlignment` for serialized objects), `depth`, `inline_stride`, `type_id` (`getTypeID`, `getRawVariableTypeID`, or `getSerializedTypeID`), `total_bytes`, `channel_mode`, `serializer_id`, and `capacity`. Line 1 isolates inline `head`. Line 2 holds `topic_state` and `active_sub`. Publisher OFD lock is byte 191; 62 subscriber OFD locks occupy bytes `192..253`. |
| `PacketBuffer` control block | [packet_buffer.hpp](../../include/miniawarch/utils/packet_buffer.hpp) | Offsets `256..447`. Three 64-byte cache lines hold configuration (`region_bytes`, `slot_count`, `slot_size`, `slot_stride`), pool `head`, and `dropped`. `tryReserve()` acquires a write handle; `commit()` stores it in the writer's local `handles_` ring; `discard()` releases an aborted loan and increments `dropped`. |
| `MemPool` and slots | [mempool.hpp](../../include/miniawarch/utils/mempool.hpp) | Starting at offset 448. `PoolHeader` and `FreeAllocRing` each occupy 64 bytes. Each slot has 64 bytes of metadata (`generation`, `owners`) and payload stride `alignUp(capacity, 64)`. |
| Descriptor ring | [packet_buffer_impl.hpp](../../include/miniawarch/impl/utils/packet_buffer_impl.hpp) | Placed after `MemPool`: `depth` 8-byte sequence numbers followed by `depth` 24-byte descriptors (`slot`, `generation`, `(offset << 32) \| size`) aligned to `kCacheLineSize` via `descDataOffset()`. The publisher advances `head` after writing the entry. |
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
    participant A as Old Segment A
    participant S as Subscriber
    participant B as New Segment B
    S->>A: tryBorrow()
    A-->>S: ReadHandle for frame 103
    Note over A,S: Publisher exits; handle keeps A mapped
    Note over B: New publisher commits 201, 202, 203
    S->>B: tryReconnect() validates layout and registers subscriber
    B-->>S: Reconnected
    alt Latest
        B-->>S: 203 (sequence = 2)
    else Sequential
        B-->>S: 201, 202, 203 in order (sequence = 0, 1, 2)
    end
    S->>A: Read 103 through old handle, then release it
    Note over A,S: Final old reference unmaps A
```

| `sub.tryReconnect()` result | Application action |
| --- | --- |
| `UpToDate` | Continue reading the active mapping. |
| `Unavailable` | Retry on the next maintenance tick (publisher still starting or all 62 registrations full). |
| `ContractMismatch` | Inspect channel mode, type, serializer, capacity, or layout mismatch (`getContractErrorCount()` increments). |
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

### Hierarchical shared-memory blackboard (`comm/blackboard`)

Headers: [blackboard.hpp](../../include/miniawarch/comm/blackboard.hpp) and [blackboard_impl.hpp](../../include/miniawarch/impl/comm/blackboard_impl.hpp).

`Blackboard` provides shared key-value state over `/dev/shm/aw_bb_<encoded_name>` (prefixed `"bb_"` before `layout::encodeTopicSHMName()` to isolate it from pub/sub topics). `Blackboard` is move-only and exposes a single public class for schema creation, attachment, and read/write operations: construct `Blackboard(name)` or `Blackboard(name, parent_name)`, register static `LocalData` keys via `add(key, initial_value, expiration)` and `ParentLink` aliases via `add(local_key, parent_key)`, and call `create(open_mode)`. Attaching processes construct `Blackboard(name, SHMOpenMode::OpenExisting)` or `Blackboard(name, parent_name, SHMOpenMode::OpenExisting)`. Private `attach()` verifies acyclic parent chains up to `kMaxHierarchyDepth` (16 hops) with `visited_chain_t` (`std::array<SharedObjectIdentity, kMaxHierarchyDepth + 1>`), giving each `scope_t` level its own independent `SHM` descriptor.

![miniAWARCH shared-memory blackboard pipeline](../assets/diagrams/comm-blackboard-pipeline.svg)

| Region | Layout and protocol |
| --- | --- |
| `header_t` | 128 bytes, 64-byte aligned. Line 0 stores `AWBB` magic (published last with `memory_order_release`), `total_bytes`, `entry_count`, `slot_count`, `bucket_count` (`roundUpPow2(entry_count * 2)`), `key_pool_bytes`, `data_pool_bytes`, `parent_name_len`, `buckets_offset`, `entries_offset`, and `ctrl_slots_offset`. Line 1 stores `key_pool_offset`, `data_pool_offset`, `parent_name_offset`, `bb_state` (`BBState::Active` / `BBState::Closed`), and owner liveness OFD lock byte `127`. |
| `buckets[]` | Read-only open-addressing index of plain `std::uint32_t` initialized to `UINT32_MAX` (load factor `<= 0.5`), published atomically by `header_t::magic`. |
| `entry_t` | 64 bytes per local entry, read-only after creation (`key_hash`, `type_id`, `key_offset`, `key_len`, `value_offset`, `value_size`, `value_align`, `slot_stride`, `slot_index`, `entry_type_t::LocalData` or `ParentLink`). `ParentLink` entries set `slot_index = UINT32_MAX` and store target key bytes in `key_pool`. |
| `ctrl_slot_t` | 64 bytes per `LocalData` slot (`count`, `slot_seq[2]`, `timestamp_ns[2]`, `expiration_ns[2]`, and per-slot OFD lock byte `63`). Active buffer index is `(count - 1) & 1`; `data_pool` allocates `2 * alignUp(sizeof(T), 64)` bytes per slot. |
| Slot access helpers | Private static zero-allocation helpers `matchesEntryType<T>()`, `writeSlot<T>()`, and `readSlotWithMeta<T>()` shared by key-lookup `Blackboard` methods and `SlotHandle<T>`. `matchesEntryType<T>()` verifies `LocalData` type, `layout::getTypeID<T>()`, `sizeof(T)`, and `alignof(T)`. On the first write for `slot_index`, `storage_t::ensureSlotWriteLock()` acquires a non-blocking OFD byte lock (`tryLockRange()`) and sets `owned_slots[slot_index] = 1`; subsequent writes run purely in user space. `writeSlot<T>()` updates the inactive buffer, heals any odd `slot_seq` left by a mid-write `SIGKILL` via `(old_seq & 1) ? old_seq + 2 : old_seq + 1`, and increments `count` to switch the active buffer atomically. `readSlotWithMeta<T>()` and `storage_t::isSlotExpired()` confirm `ctrl_->count == cur_count` immediately after loading even `slot_seq[buf_idx]` to bind snapshot metadata to the observed commit, copy payload bytes via `seqlockAtomicLoadBytes()`, evaluate `CLOCK_MONOTONIC` expiration lazily via `details::isExpiredTimestampLazy()` (omitting clock reads on `Duration::max()` and zero-TTL slots), and return `std::bit_cast<T>` (with `SlotSnapshot<T> { value, count, timestamp_ns, expiration_ns }`). |
| `SlotHandle<T>` | Public 32-byte pre-resolved handle returned by cold-path `Blackboard::resolve<T>(key)` (and `resolve<T>(key) const`, returning `SlotHandle<const ValueType>`). Validates key, slot bounds, `type_id`, `sizeof`, and `alignof` once at `resolve()` time, then caches `(storage_, ctrl_, base_buf_, slot_stride_, slot_index_)` so hot operations bypass `entry_t` cache lines entirely while remaining valid across moves of the owning `Blackboard` (whose mapped `scope_t` lives on the heap). `SlotHandle<T>` converts implicitly to `SlotHandle<const T>`; `requires(!kIsConst)` prunes `write()` and `releaseWrite()` at compile time. Hot-path `getCount()`, `read()`, `readWithMeta()`, `readIfChanged(last_count)`, `isExpired()`, `write()`, and `releaseWrite()` operate directly on `ctrl_slot_t` and `data_pool` with zero string hashing. |

- **Scope lookup and aliases**: `get()`, `getCount()`, `has()`, `isExpired()`, `set()`, `resolve()`, and `releaseWrite()` share `scope_t::resolveValue()`, which probes the local read-only hash table first, follows `ParentLink` entries into `parent`, and falls back to `parent` on miss. Read queries and `SlotHandle` operations stay lock-free, heap-free, `noexcept`, and safe across concurrent threads sharing a `const Blackboard&`.
- **Session liveness (cold path)**: `isSessionOk()` verifies `BBState::Active`, owner OFD byte lock `127` (`fcntl(F_OFD_GETLK)`), and `!shm.isBackingReplaced()` across every segment in the parent chain; schedule it on maintenance ticks outside real-time loops.

### Shared-memory coordinate transforms (`comm/tf`)

Headers: [tf.hpp](../../include/miniawarch/comm/tf.hpp) and [tf_impl.hpp](../../include/miniawarch/impl/comm/tf_impl.hpp).

`comm/tf` layers cross-process shared-memory transport over [utils/tf_traits.hpp](../../include/miniawarch/utils/tf_traits.hpp) (`namespace mar::tf`) and [comm/blackboard.hpp](../../include/miniawarch/comm/blackboard.hpp) using `BaseTransform<ChildTs...>` and two final subclasses: `StaticTransform<ChildTs...>` (constrained by `FixedChildLinksCpt`, mutators pruned at compile time) and `DynamicTransform<ChildTs...>` (constrained by `DynamicChildLinksCpt`). All public types, concepts, and cross-tree free functions in `comm/tf.hpp` are defined in `mar::comm` and re-exported into `mar::tf`.

![miniAWARCH shared-memory coordinate transform pipeline](../assets/diagrams/comm-tf-pipeline.svg)

- **Per-edge `Blackboard` slot protocol**: each directed edge `Parent -> Child` registers its own `LocalData` key `"<ParentName>-><ChildName>"` (resolving `LinkT::kName`, falling back to `layout::TypeTag<LinkT>::getName()`) carrying a padding-free `mar::tf::StampedTransform<Scalar>` (`64 B` for `double`, `40 B` for `float`). Per-edge slots isolate Linux OFD write locks across concurrent multi-process writers on distinct joints, support independent per-edge monotonic TTLs, and allow joining processes to attach to any edge subset.
- **Contiguous handle pack and cache-localized metadata**: `BaseTransform` declares `blackboard_` first, followed by `SlotPack` (`mar::tf::details::contiguous_pack_t` of pre-resolved `Blackboard::SlotHandle<StampedTransform<Scalar>>`), a local contiguous `mar::tf::TransformTree<ChildTs...>` mirror (`tree_`), and `std::array<edge_meta_t, kJointCount>` (`40 B` per edge: `count`, `timestamp_ns`, `expiration_ns`, `stamp_ns`, and cached unit-rotation validity flag `valid`). Move operations are `protected` on `BaseTransform`, and `clearMovedFrom()` resets moved-from handles and metadata (setting `valid = false`).
- **`StaticTransform` hot path**: creators publish all fixed edges once with `osal::Duration::max()` and populate `tree_` and `edge_meta_` directly from `initial_tree` (validating `mar::tf::details::isUnitRotation()` once per edge and caching `valid`); joiners pull all edges once during attachment via `pullAllImmutableOnce()`, validate and cache `valid`, and materialize the immutable local `tree_`. Parent-bound constructors forward `std::optional<std::string_view>` explicitly to `Blackboard`, rejecting empty parent names with `std::invalid_argument`. Runtime transform reads (`getTransform()`, `getSE3()`, `lookupSE3()`, `lookupTransform()`, `cast()`) execute purely on local contiguous memory with zero atomic loads and zero shared-memory copies (`getCount()` queries shared memory directly).
- **`DynamicTransform` synchronization and two-phase queries**: `setTransform()` accepts `Transform`, `(Translation, Rotation)`, or `manif::SE3` with single-clock default overloads (reading `MonotonicTimePoint::now()` once for both `StampedTransform::stamp_ns` and slot expiration metadata) plus explicit-timestamp overloads, commits through `SlotHandle::write()`, and updates `tree_` and `edge_meta_` (caching `valid` for the written rotation); `releaseWrite()` releases a single edge's OFD write lock for live writer handoff. Query methods (`syncEdge()`, `syncAll()`, `isEdgeExpired()`, `tryLookupTransform()`, `tryLookupSE3()`, `tryCast()`) provide both parameterless lazy-clock overloads (sharing one lazy `cached_now` across traversed edges and skipping `MonotonicTimePoint::now()` on `Duration::max()` and zero-TTL edges) and explicit-`now` overloads. `syncEdge()` loads `slot.getCount()` with `memory_order_acquire`; when unchanged, it verifies `meta.valid` and the cached `(timestamp_ns, expiration_ns)` locally via `isExpiredTimestampLazy()` with zero payload copy and zero floating-point validation, and otherwise calls `slot.readWithMeta()` and validates `isUnitRotation()` once, updating `tree_` only when valid while recording `edge_meta_` (caching `snap->count` and `valid = false` on corrupted data so unchanged corrupted versions avoid repeated shared-memory copies). `tryLookupTransform()`, `tryLookupSE3()`, and `tryCast()` are `noexcept` and execute in two phases: Phase 1 runs `syncValidateChain()` strictly on traversed edges along `From -> LCA -> To` (`syncEdge()` on dynamic edges, cached `edge_meta_.valid` on static edges, `isUnitRotation()` on raw local `TransformTree` sources), and Phase 2 runs branchless `accumulateVerifiedTransform()` on local contiguous mirrors in POD arithmetic with single final normalization (`details::kPathNeedsNormalize`), materializing `manif::SE3` once on demand (`details::toSE3Unchecked()`), returning `std::nullopt` if any path edge is expired, unreadable, or holds a non-unit rotation.
- **Mixed cross-tree queries**: `noexcept` free functions `mar::tf::tryLookupTransform()`, `mar::tf::tryLookupSE3()`, and `mar::tf::tryCast()` (also available in `mar::comm::`) provide parameterless lazy-clock and explicit-`now` overloads accepting any combination of `const StaticTransform&`, non-const `DynamicTransform&`, and local `mar::tf::TransformTree` / `TransformTreeView` sources constrained by `SyncableTransformSourcesCpt` (verifying unique edge ownership along the path and non-const `DynamicTransform` references).

### Local request/response services (`comm/ipc/service`)

Headers: [service.hpp](../../include/miniawarch/comm/ipc/service.hpp) and [service_impl.hpp](../../include/miniawarch/impl/comm/ipc/service_impl.hpp). Public types, concepts (`ServicePayloadCpt`, `ServiceSpecCpt`), and helpers (`toString`, `isTransientServiceError`) live in `mar::comm::ipc` and are re-exported one hop into `mar::`.

| Component | Layout and protocol |
| --- | --- |
| Abstract socket address | `\0aw_svc_<sanitized_prefix<=64>_<16hex_fnv1a64>` produced by `details::buildAbstractServiceAddress()` via `layout::encodeTopicSHMName()` validation and FNV-1a digest, guaranteed to fit inside `sockaddr_un::sun_path` (`<= 108 B`) by `static_assert`. |
| `service_frame_header_t` | 32-byte, 8-byte-aligned standard-layout POD (`static_assert` on `sizeof`, `alignof`, and field offsets): `magic` (`0x56535741U` `"AWSV"`, offset `0`), `version` (`1U`, offset `4`), `kind` (`Request=1`, `Response=2`, `ErrorResponse=3`, offset `6`), `error` (`ServiceError`, offset `7`), `request_id` (offset `8`), `contract_hash` (offset `16`), `payload_size` (offset `24`), and `flags` (offset `28`). |
| `ServiceResult<T>` | Value-semantic outcome carrying `ServiceError error`, `std::optional<T> value`, and a 128-byte inline NUL-terminated UTF-8 error buffer (`kMaxMessageLen = 127`) with zero heap allocation; `ServiceResult::fail(ServiceError::None, ...)` normalizes to `ServiceError::ServiceFailed`. |
| `ServiceServer<ReqT, RespT>` & `ServiceServer<SvcT>` | Move-only single-thread server delegating type-independent socket, `epoll`, client table (`max_clients`, `SO_PEERCRED`), and wire framing to `details::service_server_transport_t`. Exposes `setHandler()` (`Handler` and `PeerHandler`), `clearHandler()`, `getWaitFD()` (single aggregated `epoll` fd), `process(max_batch)`, `processFor(timeout, max_batch)`, `stop()`, and request/response/error counters. Exceptions thrown by user handlers are caught and returned as `ServiceError::ServiceFailed`. |
| `ServiceClient<ReqT, RespT>` & `ServiceClient<SvcT>` | Move-only single-thread client delegating socket I/O and retry math to non-template `details::service_client_socket_t` and `details::service_retry_schedule_t`, sharing `details::service_client_state_t<RespT>` with `PendingCall<RespT>`. Exposes `call()`, `callOptional()`, `callResilient()` (`RetryConfig`: `max_retries`, `initial_backoff`, `max_backoff`), `callAsync()` (bounded `max_in_flight` pipelining), `waitForService()`, `isConnected()`, `checkConnection()`, `tryReconnect()`, and `getWaitFD()`. |

- **Payload encoding and zero-default POD reconstruction**: `ServicePayloadCpt<T>` accepts fixed raw POD (`RawPODMessageCpt<T>`) and FlatBuffers native tables (`HasSerializerTraitsCpt<T>`), rejecting `RawVariable<T>` and FlatBuffers table views (`Foo`) at compile time. `ServiceEmpty` provides a 1-byte POD payload for trigger endpoints. POD payloads transfer through two-element `iovec` buffers and reconstruct via `std::bit_cast<T>` (compiling cleanly for non-default-constructible PODs). FlatBuffers payloads serialize and deserialize through construction-time `kCacheLineSize`-aligned `details::service_aligned_buffer_t` buffers (default 64 KiB cap).
- **Error precedence and backpressure**: `validateRequestHeader()` checks `magic`, `version`, `kind`, `request_id != 0`, and `contract_hash` before checking `MSG_TRUNC` or payload lengths. Kernel `EMSGSIZE` maps to `ServiceError::PayloadTooLarge`, non-blocking `EAGAIN`/`EWOULDBLOCK` maps to `ServiceError::QueueFull`, and peer disconnects (`EPIPE`, `ECONNRESET`, `recvmsg == 0`, `EPOLLHUP`, `EPOLLRDHUP`) close the socket and fail all in-flight slots with `ServiceError::Transport` (when `auto_connect` is enabled and `in_flight_count_ == 0`, a single stale-fd `EPIPE` reconnects transparently once).

### Remote communication wrappers (`comm/web`)

Headers: [miniawarch.hpp](../../include/miniawarch/miniawarch.hpp), [zenoh_session.hpp](../../include/miniawarch/comm/web/zenoh_session.hpp), [zenoh_publisher.hpp](../../include/miniawarch/comm/web/zenoh_publisher.hpp), [zenoh_subscriber.hpp](../../include/miniawarch/comm/web/zenoh_subscriber.hpp), and `include/miniawarch/impl/comm/web/*_impl.hpp`. Public types live in `mar::comm::web` and are re-exported one hop into `mar::`.

`miniawarch-comm-web` provides three shallow C++20 wrappers over `zenoh-pico 1.10.2` (compiled with `Z_FRAG_MAX_SIZE = 4 MiB`, multithreaded executor, unicast peer, matching status, session check, auto-reconnect, and encoding values) while keeping escape hatches (`loan()` / `loanMut()`) for direct C API calls:

- **`ZenohSession`**: non-copyable, non-movable RAII owner of `z_owned_session_t` configured via `ZenohSession::Option` (`ZenohMode::Peer` or `Client`, `connect` locators, peer `listen` locator, `multicast_scouting`, `scouting_timeout_ms`, `add_timestamp`, and page-aligned `worker_stack_size` forwarded through `z_open_options_t::executor_task_attributes`). Internal `details::zenoh_session_state_t` is held via `std::shared_ptr` so dependent publishers and subscribers remain memory-safe even if the `ZenohSession` closes or destructs early. Exposes `loan()`, `loanMut()`, `getZID()`, `isOpen()`, and idempotent `close()`.
- **`ZenohPublisher<MsgT>`**: inherits `BasePublisher<ZenohPublisher<MsgT>, MsgT>` and classifies `MsgT` at compile time into `ZenohPayloadType` (`FlatBuffers`, `RawPOD`, `RawVariable`, `ByteVector`, `UTF8String`), rejecting FlatBuffers table views (`Foo`) at compile time. FlatBuffers publishers pre-allocate a single 64-byte-aligned serialization workspace (`<= Z_FRAG_MAX_SIZE`) for zero-heap encoding; `Option::encoding` defaults to `"application/octet-stream;flatbuffers;<schema>"` for FlatBuffers, `"text/plain"` for `UTF8String`, and `"application/octet-stream"` for binary payloads, and normalizes through `z_encoding_to_string()` so `getEncoding()` matches subscriber `meta.encoding`. Unified `publish()` overloads accept typed values (`const MsgT&`), borrowed `utils::MemPool::ReadHandle` slices (zero-deserialization forwarding), exact `std::span<const std::byte>` / `std::span<std::byte>`, and UTF-8 `std::string_view`/literals (for `UTF8String`), each with an optional 2-argument attachment span. Exposes `hasMatchingSubscribers()`, `loan()`, `getEncoding()`, `getCapacity()`, and `getSerializeErrorCount()`.
- **`ZenohSubscriber<MsgT>`**: inherits `BaseSubscriber<ZenohSubscriber<MsgT>, MsgT>` and supports both pull mode (`ReceivePolicy::Latest` draining a ring channel to the newest sample and `ReceivePolicy::Sequential` reading a FIFO channel in order, with `subscribe(out)`, `subscribe(out, meta)` populating `ZenohSampleMeta`, and `subscribeBytes()`) and wildcard push-callback mode (`RawCallback`). Destructor order strictly executes `z_undeclare_subscriber()` (waiting for in-flight callbacks) before dropping pull handlers, callback state, and shared session references. Exposes `loan()`, `getDeserializeErrorCount()`, and `isCallbackMode()`.

### Standard messages, install export, and planned extensions

- **Built-in schemas (`miniawarch-comm-msgs`, `namespace mar.msg;`)**: [header.fbs](../../include/miniawarch/comm/msg/header.fbs) (`Header`, 16 B, `Inline`), [imu.fbs](../../include/miniawarch/comm/msg/imu.fbs) (`Imu`, 40 B, `Inline`), [servo.fbs](../../include/miniawarch/comm/msg/servo.fbs) (`Servo`, 32 B, `Inline`), and [log.fbs](../../include/miniawarch/comm/msg/log.fbs) (`Log`/`LogT`, `file_identifier "MLOG"`, `SerializedPool`) under C++ namespace `mar::msg`. `xmake install -o <prefix>` exports all public and generated headers alongside component-aware `miniAWARCHConfig.cmake`, `miniAWARCHConfigVersion.cmake`, `*Targets.cmake`, and `.pc` files.
- **Planned extensions**: Phase 1 adds `comm/ipc/bridge.hpp`, `rt_publisher.hpp`, and `rt_subscriber.hpp`. Phase 4 adds `comm/amp/` (`wire.hpp`, `transport.hpp`, `publisher.hpp`, `subscriber.hpp`) over `BasePublisher`/`BaseSubscriber` for heterogeneous inter-processor communication.

## Verification

Covered by [test_ipc_pubsub.cpp](../../test/test_ipc_pubsub.cpp), [test_ipc_service.cpp](../../test/test_ipc_service.cpp), [test_fbs_pubsub.cpp](../../test/test_fbs_pubsub.cpp), [test_blackboard.cpp](../../test/test_blackboard.cpp), [test_tf.cpp](../../test/test_tf.cpp), and [test_zenoh.cpp](../../test/test_zenoh.cpp):

- Compile-time concept checks (`PublisherLikeCpt`, `SubscriberLikeCpt`), channel dispatch (`Inline` / `RawPool` / `SerializedPool`), and wire-view rejection.
- End-to-end `miniawarch.flatbuffers` rule and `fbs_traits_gen` reflection across `test/fbs/*.fbs` and `miniawarch-comm-msgs`, including `force_align: 16`, root `file_identifier`, and `subscribe(out)` field reset.
- Multi-process `fork()` zero-copy transfers, repeated `SIGKILL` publisher restarts with live old `ReadHandle` retention, `SIGKILL` vs `SIGSTOP` subscriber reclamation (including 7 dead subscribers pinning 7 slots in an 8-slot pool), and exact sequential gap verification.
- `Blackboard` `RawPODMessageCpt` and move-only compile-time checks, non-default-constructible POD round-trips, creation-time schema freezing and `OpenExisting` attachment, `resolve()` and `SlotHandle` zero-hash reads/writes (`SlotSnapshot`, `readIfChanged()` fast path and concurrent monotonicity, lazy clock overloads on non-expiring/zero-TTL/finite-TTL slots, const handle conversion, move stability, OFD lock handoff), pure-alias children, monotonic TTL boundaries, `getCount()` monotonicity, 16-hop hierarchy chains, overloaded `add()` alias forwarding, per-slot OFD write exclusivity and `releaseWrite()`, multi-threaded tear-free stress, cross-process `fork()` sharing, `SIGKILL` owner recovery and non-owner writer lock reclamation, and double-buffered mid-write snapshot preservation with odd-`slot_seq` self-healing.
- `StaticTransform` and `DynamicTransform` compile-time mutability pruning and `noexcept` `try*` contracts, creation and full/subset `OpenExisting` attachment, parent-child hierarchy binding and empty-parent rejection, move and self-move handle stability (including moved-from `StaticTransform` returning `std::nullopt`), per-edge Linux OFD lock isolation and `releaseWrite()` handoff, single-clock default `setTransform()` timestamp parity, parameterless lazy-clock and explicit-`now` query overloads, count-short-circuit `syncEdge()`, path-selective TTL expiration, hoisted unit-rotation validation and recovery across dynamic, static, and local `TransformTree` sources (preserving prior local mirrors and short-circuiting unchanged corrupted counts), cross-tree `tryLookupTransform()`/`tryLookupSE3()`/`tryCast()` verified under `Eigen::internal::set_is_malloc_allowed(false)`, `fork()` multi-writer concurrency (forked before opening shared mappings), and both writer and owner `SIGKILL` recovery.
- `miniawarch-comm-web` compile-time `ZenohPayloadType` deduction, `PublisherLikeCpt`/`SubscriberLikeCpt` checks, strict `std::span` overload matching, `ZenohSession` option validation/`loan()`/`getZID()`/early close safety, dual-session loopback `RawPOD`, FlatBuffers `mar::msg::LogT` (workspace overflow, canonical wire encoding, custom encoding override, and corrupt wire payload rejection), borrowed `MemPool::ReadHandle` zero-deserialization forwarding, `RawVariable`, fragmented `ByteVector`, `UTF8String`, `Latest`/`Sequential` pull delivery, and wildcard push callbacks.
- `comm/ipc/service` compile-time `ServicePayloadCpt`/`ServiceSpecCpt` checks and `kContractHash` uniqueness, invalid name/option and duplicate-bind `EADDRINUSE` validation, single- and dual-parameter POD (including non-default-constructible POD, `ServiceEmpty`, and `LargePodPayload`) and FlatBuffers (`LogT`) round-trips and capacity limits, `SO_PEERCRED` peer credentials, long service name prefix disambiguation, handler failure/exception/unset/self-`stop()` isolation, `callOptional()` and `callResilient()` backoff/permanent-error behavior, `callAsync()` pipelining/`QueueFull`/abandon/expiry/detached `PendingCall`, single-slot `WaitSet` multi-client aggregation, `max_clients` enforcement and transparent reconnects, raw wire fault injection against both server and client, multi-process `fork()` RPC with `SIGKILL` immediate rebind recovery, and `EPIPE`/`EMSGSIZE`/`EAGAIN` transport boundaries.
