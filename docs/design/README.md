# miniAWARCH design and architecture guide

English | [简体中文](README.zh_CN.md)

This directory documents the layered architecture, cross-layer invariants, and module design rationale of `miniAWARCH`. For platform targets, numbered requirements, and release milestones, see [PRD.md](../PRD.md).

## Recommended reading order

If you are exploring the codebase for the first time, follow the dependency layers from bottom to top:

1. [OSAL and HAL design](osal.md): shared memory (`shm`), isolated clocks and periodic timers (`time`), `eventfd` and `WaitSet` (`event`), real-time threads (`thread`), and generic Linux peripheral abstractions (`hal/uart`, `hal/gpio`, `hal/spi`, `hal/pwm`).
2. [Utilities design](utils.md): alignment helpers, lock-free rings, `Seqlock`, `MemPool`, `PacketBuffer`, validated parameter snapshots (`Param<T>`), async `Logger`, `YAMLConfig`, URDF 1.0 parser (`utils/urdf_parser`), URDF-to-TF bridge (`utils/urdf_tf`, `tools/urdf_tf_gen.cpp`), hardware-accelerated `CRC`, and compile-time `TransformTree` (`utils/tf_traits`).
3. [Shared-memory IPC design](comm-ipc.md): the seven-part design walkthrough (Part 0 through Part 6), serializer benchmarks, wire layouts, sequential delivery, process crash recovery, local request/response services (`comm/ipc/service`), hierarchical blackboards, shared-memory coordinate transforms (`comm/tf`, `comm/msg/tf.fbs`), and remote `zenoh-pico` wrappers (`comm/web`).
4. [Multi-channel synchronizer design](comm-synchronizer.md): `BaseSynchronizer`, `SEAMSynchronizer`, `LatestTimeSynchronizer`, pool headroom reservation, and period-domain failover.
5. [Core runtime design](core.md): Linux kernel scheduling fundamentals (Part 0), `core/lifecycle` five-state machine, `core/node` composable base `Node` (`enterSafeState()`, quiescent `step_gate_` barrier, zero-heap `step()` stats, optional local IPC `LifecycleService`), `core/executor` multi-group scheduler and lifecycle orchestrator, and `core/rt_node` self-driven real-time `RTNode`.
6. [Design document template](template.md): template for proposing a new core module or wire-protocol revision.

## Layer boundaries and dependencies

Arrows show active target dependencies defined in [xmake.lua](../../xmake.lua). Independent Linux processes can link `miniawarch-comm-ipc` directly without linking `miniawarch-core`. Headers under `include/miniawarch/` contain generic Linux mechanisms; board adapters hold vendor SDK calls and pin maps, and downstream applications choose sampling rates, control laws, and recovery intervals.

```mermaid
flowchart TB
    App["Application / Board Adapter"]
    Core["miniawarch-core"]
    Msgs["miniawarch-comm-msgs"]
    CommWeb["miniawarch-comm-web"]
    CommIpc["miniawarch-comm-ipc"]
    Utils["miniawarch-utils"]
    AL["miniawarch-al"]

    App --> Core
    Core --> CommIpc
    Core --> Utils
    Core --> AL
    App --> Msgs
    App --> CommWeb
    App --> CommIpc
    Msgs --> CommIpc
    CommWeb --> CommIpc
    CommIpc --> Utils
    CommIpc --> AL
```

## Source map by target

Public declarations live under `include/miniawarch/<layer>/`, the unified umbrella facade header (`miniawarch/miniawarch.hpp`) lives directly under `include/miniawarch/`, paired inline and template implementations live under `include/miniawarch/impl/<layer>/`, and host-side code generators live in `tools/`.

| Target | Public headers | Implementation / generator files | Status | Design doc |
| --- | --- | --- | --- | --- |
| `miniawarch-al` | `osal/shm.hpp`, `osal/time.hpp`, `osal/event.hpp`, `osal/thread.hpp` | `impl/osal/*_impl.hpp` | Implemented | [osal.md](osal.md) |
| `miniawarch-al` (HAL) | `hal/gpio.hpp`, `hal/pwm.hpp`, `hal/spi.hpp`, `hal/uart.hpp` | `impl/hal/*_impl.hpp` | Implemented | [osal.md](osal.md) |
| `miniawarch-al` (AMP) | `osal/rpmsg.hpp` | `impl/osal/rpmsg_impl.hpp` | Planned (Phase 4) | — |
| `miniawarch-utils` | `utils/align.hpp`, `utils/crc.hpp`, `utils/spsc_queue.hpp`, `utils/mpmc_queue.hpp`, `utils/seqlock.hpp`, `utils/mempool.hpp`, `utils/packet_buffer.hpp`, `utils/param.hpp`, `utils/logger.hpp`, `utils/yaml_parser.hpp`, `utils/urdf_parser.hpp`, `utils/urdf_tf.hpp`, `utils/tf_traits.hpp` | `impl/utils/*_impl.hpp`, `tools/urdf_tf_gen.cpp` | Implemented | [utils.md](utils.md) |
| `miniawarch-comm-ipc` | `comm/layout.hpp`, `comm/serializer.hpp`, `comm/blackboard.hpp`, `comm/tf.hpp`, `comm/base_publisher.hpp`, `comm/base_subscriber.hpp`, `comm/base_synchronizer.hpp`, `comm/ipc/publisher.hpp`, `comm/ipc/subscriber.hpp`, `comm/ipc/service.hpp`, `comm/ipc/seam_synchronizer.hpp`, `comm/ipc/latest_time_synchronizer.hpp` | `impl/comm/blackboard_impl.hpp`, `impl/comm/tf_impl.hpp`, `impl/comm/ipc/*_impl.hpp`, `tools/fbs_traits_gen.cpp` | Implemented | [comm-ipc.md](comm-ipc.md), [comm-synchronizer.md](comm-synchronizer.md) |
| `miniawarch-comm-ipc` (Bridge) | `comm/ipc/bridge.hpp` | — | Planned (Phase 1) | [comm-ipc.md](comm-ipc.md) |
| `miniawarch-comm-web` | `comm/web/zenoh_session.hpp`, `comm/web/zenoh_publisher.hpp`, `comm/web/zenoh_subscriber.hpp` | `impl/comm/web/*_impl.hpp` | Implemented | [comm-ipc.md](comm-ipc.md) |
| `miniawarch-comm-amp` | `comm/amp/wire.hpp`, `comm/amp/transport.hpp`, `comm/amp/publisher.hpp`, `comm/amp/subscriber.hpp` | `impl/comm/amp/*_impl.hpp` | Planned (Phase 4) | — |
| `miniawarch-comm-msgs` | `comm/msg/header.fbs`, `imu.fbs`, `servo.fbs`, `log.fbs`, `tf.fbs` | Generated `*_generated.h`, `*_traits.hpp` | Implemented | [comm-ipc.md](comm-ipc.md) |
| `miniawarch-core` | `miniawarch.hpp`, `core/lifecycle.hpp`, `core/node.hpp`, `core/executor.hpp`, `core/rt_node.hpp` | `impl/core/lifecycle_impl.hpp`, `impl/core/node_impl.hpp`, `impl/core/executor_impl.hpp`, `impl/core/rt_node_impl.hpp` | Implemented | [core.md](core.md) |

## Cross-layer invariants

Every implemented module upholds five shared engineering contracts:

- **Real-time hot paths stay lock-free, heap-free, and `noexcept`**: publishing, borrowing, blackboard and transform reads, `Lifecycle::getSnapshot()`/`isRunning()`, `Node::step()`/`getStats()`, `Executor::requestStop()`/`getGroupStats()` and frozen worker dispatch loops, `UART`/`GPIO`/`SPI`/`PWM` data I/O, log submission, `WaitSet` polling, CRC calculation, and timer waits perform zero heap allocations and zero mutex locks. Cold-path initialization, config parsing, and contract validation fail immediately with typed exceptions.
- **64-byte cache-line isolation**: independently updated atomic counters (`head`, `tail`, `dropped`, `SlotMetaTable` entries, `Logger` counters, `Lifecycle::packed_state_`, `Node::tick_count_` and timing stats, and `Executor` per-group telemetry counters) reside on dedicated `alignas(64)` cache lines (`mar::utils::kCacheLineSize`) to prevent cross-core false sharing.
- **Kernel-backed crash boundaries**: `SHMType::Normal` topics and `Blackboard` segments use Linux Open File Description locks (`F_OFD_SETLK`) on dedicated header and `ctrl_slot_t` bytes, while `comm/ipc/service` binds Linux abstract-namespace `AF_UNIX` `SOCK_SEQPACKET` sockets, so the kernel releases locks and addresses automatically on `SIGKILL`. Always construct `Publisher`, `Subscriber`, `Blackboard`, and `ServiceServer`/`ServiceClient` handles after `fork()` or `exec()` so child processes do not inherit descriptors holding active locks or listening sockets.
- **Strict attach-time layout validation**: `TopicHeader`, `Blackboard::header_t`, `PacketBuffer`, and `MemPool` validate magic words, layout offsets, type identity, alignment, and region byte size when attaching. Rebuild and restart all processes sharing a segment together after layout changes.
- **Consistent API and header contracts**: public declarations live under root `mar::` (`mar::osal`, `mar::hal`, `mar::utils`, `mar::comm`, `mar::comm::ipc`, `mar::comm::web`, `mar::core`, `mar::tf`, and `mar::utils::urdf` aliased as `mar::urdf`) with one-hop leaf re-exports into `mar::` (and into `mar::tf` for `comm/tf.hpp`), built-in FlatBuffers schemas declare `namespace mar.msg;`, public accessors and mutators use explicit `get*` / `set*` prefixes (`osal/time.hpp` keeps `std::chrono`-style time APIs), C++20 `concept` constraints live next to the abstractions they govern, and every header compiles standalone under `-std=c++20 -pedantic-errors -Wall -Wextra -Werror`.

## Verification strategy

All implemented modules ship automated GoogleTest suites under `test/` sharing [test/utils.hpp](../../test/utils.hpp).

| Test suite | Covered behavior |
| --- | --- |
| [test_align.cpp](../../test/test_align.cpp) | `kCacheLineSize`, `isPow2()`, `isPow2Capacity()`, overflow-safe `alignUp()` and `roundUpPow2()`, `isAligned()`, queue capacity rounding, and `SPSCQueue` three-cache-line layout invariants. |
| [test_crc.cpp](../../test/test_crc.cpp) | Compile-time `static_assert` and runtime standard vectors for 8-, 16-, and 32-bit presets; byte-by-byte cross-checks across Slicing-by-8, `SSE4.2`, `PCLMULQDQ`, and `AVX-512` `VPCLMULQDQ`; `combine()`, streaming, asymmetric reflection, and bit-flip sensitivity. |
| [test_time.cpp](../../test/test_time.cpp) | `Duration` saturation and floating-point bounds, compile-time clock isolation, extreme `timespec` round-trips, `EINTR` retry, `PeriodicTimer` phase grid and overrun skip, `Stopwatch`, and multi-threaded access. |
| [test_event.cpp](../../test/test_event.cpp) | `Event` coalescing and semaphore modes, `duplicate()`, `adoptFD()`, `SCM_RIGHTS` transfer with `EventTransferHeader`, signal-safe `notify()`, monotonic timed waits, and `WaitSet<MaxEntries>` multiplexing. |
| [test_thread.cpp](../../test/test_thread.cpp) | `CPUSet` operations, `ThreadOption` validation and priority bounds, zero-heap startup handshake, move/swap and auto-joining `Thread`, forwarding with trailing `ThreadOption`, scheduling policies (`SCHED_RESET_ON_FORK`), CPU affinity, `this_thread` helpers, `PageFaultStats`, and `lockProcessMemory()`/`unlockProcessMemory()`. |
| [test_hal.cpp](../../test/test_hal.cpp) | Move-only/`noexcept`/`Ptr` traits and `toString()` for `hal/{uart,gpio,spi,pwm}`; real Linux PTY (`openpty()`) `UART` binary round-trips across all 256 byte values and arbitrary `termios2` baud rates (`921.6 kbps`, `2 Mbps`, `3 Mbps`), `WouldBlock` vs peer-hangup `Disconnected`, `WaitSet` and `Executor::addFDTrigger()` integration, and real sysfs-tree `resolveUSBTTY()`; real POSIX sysfs-file `PWM` safe-ordering updates, `setDutyRatio()`, `disable_on_close`, missing-polarity `ENOTSUP`, and concurrent `export`/`unexport`; `GPIO` v2 config/event ABI encoding and metadata/handle error paths; `SPI` `mode32`/transfer/VLA-free `SPI_IOC_MESSAGE(N)` encoding and handle error paths. |
| [test_param.cpp](../../test/test_param.cpp) | `ParamValueCpt` checks, non-default-constructible POD round-trips, validator acceptance/rejection and `getRejectedCount()`, `fromYAML()` / `tryReloadFromYAML()`, `read()`, `readIfChanged()`, `tryReadIfChanged()`, in-place `tryUpdate(mutator)`, and multi-writer/multi-reader tear-free monotonic version stress. |
| [test_logger.cpp](../../test/test_logger.cpp) | Compile-time stripping, dual-queue critical isolation, compact `sizeof(Logger) <= 512`, sync-mode zero-queue allocation, bounded POSIX worker stack (`pthread_getattr_np`), `Logger::Stats`, re-entrant deadlock guards, serialized appender removal, `fork()` PID/TID and async teardown safety, double-buffered filters, `ConsoleAppender`, rotating `FileAppender`, non-blocking loopback `TCPAppender` (`JSONLine` NDJSON escaping, `PlainText`, offline drop and auto-reconnect, async concurrent stress), `hexdump`, and `AssertHook`. |
| [test_yaml_parser.cpp](../../test/test_yaml_parser.cpp) | YAML 1.2 document forms, anchor/alias expansion, strict typed `get<T>()`/`set<T>()`, native `getRoot()` traversal, `VALNIL` overwrite clearing, auto arena compaction, YAML 1.2 quoting, atomic `save()`, value-semantic copy/move, and concurrent `const` reads. |
| [test_urdf_parser.cpp](../../test/test_urdf_parser.cpp) | URDF 1.0 version and classic-locale number parsing, `Vector3`/`Rotation` (including gimbal-lock RPY round-trips)/`Color`/`Pose`/`Twist`, full `Model::fromString()`/`fromFile()` link/joint/material/geometry/inertial/mimic wiring with weak parent back-links, fail-fast rejection of malformed XML, duplicate names, undefined references, and cycles, `parseSensor()`/`parseModelState()`, `Logger` routing under tag `"urdf"` and silent `nullptr` mode, and concurrent `const Model` reads. |
| [test_urdf_tf.cpp](../../test/test_urdf_tf.cpp) | Build-time `miniawarch.urdf_tf` (`urdf_tf_gen`) code generation, `makeStaticTreeFromURDF()` and `StaticTransform::fromURDF()`, runtime extrinsic reload without recompiling topology, oblique-axis `Continuous`/`Revolute` and `Prismatic` `JointKinematics` evaluation verified against `Eigen::Isometry3d` under `EIGEN_RUNTIME_NO_MALLOC`, `float`/`double` consistency, limit checks, `packTransformBatch()` round-trips, and fail-fast rejection of invalid topologies, axes, limits, and CLI inputs. |
| [test_shm.cpp](../../test/test_shm.cpp) | `Normal`, `Persistent`, and size-sealed `Anonymous` (`memfd_create`) mappings, `SHMOpenMode`, active-owner `EWOULDBLOCK`, `fork()` sharing, OFD byte locks, and `SIGKILL` replacement keeping old mappings alive. |
| [test_mempool.cpp](../../test/test_mempool.cpp) | 64-byte alignment, 24-byte `WriteHandle` and 32-byte `ReadHandle` lifetimes, `(offset, size)` overflow checks, `as<T>()` validation, uncommitted auto-reclaim, 48-bit generation ABA rejection, and multi-threaded stress. |
| [test_packet_buffer.cpp](../../test/test_packet_buffer.cpp) | Three-cache-line `ControlBlock`, 64-byte `ring_desc_` alignment across small depths (`slot_count < 8`), metadata mismatch checks, `tryReserve()`/`commit()`/`discard()`/`tryAcquire()`, slice bounds, drop counts, concurrent overwrites, and sequential transient borrow retries. |
| [test_blackboard.cpp](../../test/test_blackboard.cpp) | Creation-time schema registration (`add()` / `create()`), `OpenExisting` attachment, `resolve()` / `SlotHandle` zero-hash hot paths (`readIfChanged()` short-circuit, lazy clock overloads), move-only semantics, `RawPODMessageCpt` compile-time checks, non-default-constructible POD round-trips, type safety, `getCount()`, monotonic expiration, named parent-child hierarchies up to `kMaxHierarchyDepth`, pure-alias children, per-slot OFD write exclusivity and `releaseWrite()`, multi-threaded concurrent reads/writes, cross-process `fork()` sharing, `SIGKILL` detection and recovery, and double-buffered mid-write crash snapshot preservation and odd-`slot_seq` self-healing. |
| [test_tf_traits.cpp](../../test/test_tf_traits.cpp) | Contiguous POD `Translation`, Hamilton `Rotation`, `Transform`, `StampedTransform`, `BaseJoint`, and `TransformTree` layout invariants (`RawPODMessageCpt`), compile-time `LCAT` and concepts, `manif::SE3` and `Eigen::Isometry` round-trips, typed `Pose` `cast()`, mixed `float`/`double` precision promotion, `TransformTreeView` subset views, stateful/trackable joints, and debug unit-quaternion assertions. |
| [test_tf.cpp](../../test/test_tf.cpp) | Shared-memory `StaticTransform` and `DynamicTransform` creation, full and subset attachment, move stability, per-edge Linux OFD write-lock isolation and `releaseWrite()` handoff, single-clock default `setTransform()`, lazy-clock and explicit-`now` query overloads, count-short-circuit `syncEdge()`, path-selective TTL expiration, cross-tree `tryLookupSE3()`/`tryLookupTransform()`/`tryCast()`, and `fork()` multi-writer concurrency plus `SIGKILL` recovery. |
| [test_ipc_pubsub.cpp](../../test/test_ipc_pubsub.cpp) | CRTP `BasePublisher`/`BaseSubscriber` concepts, tri-channel compile-time dispatch, zero-heap `FixedSlotAllocator`, `tryView()`, error counters, `TopicHeader` validation, `fork()` zero-copy IPC, repeated publisher restart reconnection, dead and suspended subscriber cleanup, and sequential gap counts. |
| [test_ipc_service.cpp](../../test/test_ipc_service.cpp) | `ServicePayloadCpt` and `ServiceSpecCpt` concepts, compile-time `kContractHash`, single- and dual-parameter `ServiceServer` and `ServiceClient` over POD (including non-default-constructible POD and `ServiceEmpty`) and FlatBuffers (`LogT`), `SO_PEERCRED`, handler errors/exceptions/self-stop, `call()`/`callOptional()`/`callResilient()`/`callAsync()` and `PendingCall`, single-slot `WaitSet` multi-client multiplexing, `max_clients` and reconnects, wire-protocol fault injection, `fork()` multi-process IPC with `SIGKILL` recovery, and `EPIPE`/`EMSGSIZE`/`EAGAIN` transport boundaries. |
| [test_fbs_pubsub.cpp](../../test/test_fbs_pubsub.cpp) | End-to-end `miniawarch.flatbuffers` rule and `fbs_traits_gen` reflection over `test/fbs/*.fbs` and `miniawarch-comm-msgs`: cross-file includes, `channel_mode_v`, `TypeTag`, `FlatBuffersTableMeta`, `force_align: 16`, empty-field reset on unpack, `TimestampTraits` detection, and multi-process round-trips. |
| [test_seam_synchronizer.cpp](../../test/test_seam_synchronizer.cpp) | CRTP `BaseSynchronizer` concepts, custom `TimestampTraits`, exact and bounded sync, skew pruning, multi-rate matching, move-only handles, stalled inputs, pool headroom caps, two-slot release, and `pollAndSync()`. |
| [test_latest_time_synchronizer.cpp](../../test/test_latest_time_synchronizer.cpp) | Conditional `trySync()`/`syncAll()` for move-only handles, multi-rate upsampling, pivot failover after rate changes and stalls, `RateOption` validation, explicit pivot timeouts, age boundaries, and `pruneExpired()`. |
| [test_lifecycle.cpp](../../test/test_lifecycle.cpp) | Five-state `core::Lifecycle` transitions, 16-byte `LifecycleSnapshot` POD invariants, `initialized`-gated `Shutdown` and `Recover`, callback refusal and exception capture (`rethrowIfException()`), transition observers, zero-heap same-instance re-entrancy guards, cross-instance nested transitions, non-blocking `tryTransition()` `Busy` status, destructor zero-callback guarantee, and concurrent lock-free snapshot reads. |
| [test_node.cpp](../../test/test_node.cpp) | Compile-time `Node` and `LifecycleService` wire-layout contracts (`8 B` request / `24 B` response), hierarchical name validation and `resolveName()`, subclass and callback-driven lifecycles, `onInit()` and `onAfterInit()` failure gating, ordered `enterSafeState()` / `onError()` execution and exception forwarding, zero-callback destruction, `step()` gating, `NodeStats` timing and exception faulting, `YAMLConfig` and `Logger` attachment (including per-tag overrides), direct `Publisher` / `Subscriber` member ownership, local and multi-process `fork()` `LifecycleService` + `WaitSet` control, and concurrent stats/snapshot readers. |
| [test_executor.cpp](../../test/test_executor.cpp) | Compile-time `Executor` traits, `Executor::Ptr`, `Logger::Ptr`, and `toString()` formatting; cold-path option, capacity (`kMaxGroups`, `kMaxWaitEntries`), `PeriodicTimer`, `isSelfDriven()`, and runtime-mutation validation; two-phase startup ordering and rollback; reverse teardown and `Node::Ptr` destruction order; zero-extra-thread inline `spin()` (multi-rate phase grids, `priority_order`, O(1) overrun skip, `spin_tail`, inline `PeriodicTimer`); coalescing/semaphore `Event` and raw `pipe2()` fd triggers; inline and dedicated maintenance-lane `LifecycleService` + `addMaintenance()` (including `fork()` IPC); multi-group thread isolation (`getTID()`, `CPUSet`, thread names) and `Supervised` self-driven node supervision; `FaultPolicy` (`Isolate` + `Recover`, `StopGroup`, `ShutdownAll`); fast `requestStop()` wakeup (`errno` preservation and `SIGUSR1`); `ExecutorGroupStats`, `resetStats()`, concurrent readers, concurrent `stop()`, and worker self-`stop()`. |
| [test_rt_node.cpp](../../test/test_rt_node.cpp) | Self-driven `RTNode` compile-time traits (`isSelfDriven() == true`), option validation, worker lifecycle (`initialize()`/`start()`/`stop()`/`fault()`/`recover()`/`shutdown()`), pre-`onInit()` worker setup and rollback on `onInit()` failure, in-`tick()` self-`shutdown()` deferred cleanup and external join, `RTNodeStats` and `resetRTStats()`, immediate `stop()` wakeup during 10-second periods, zero-callback callback-driven destruction, rapid `stop()`/`start()` cycles, and `Executor` `ExecMode::Supervised` `FaultPolicy` enforcement. |
| [test_namespace_facade.cpp](../../test/test_namespace_facade.cpp) | Unified umbrella facade header (`miniawarch/miniawarch.hpp`), compile-time and runtime one-hop `mar::` re-exports across OSAL/HAL/utils/comm/core (including `Param`, `ParamValueCpt`, `RTNode`, `RTNodeOption`, `RTNodeStats`, `TransformEdgeSnapshot`, `UART`, `GPIO`, `SPI`, `PWM`, `resolveUSBTTY`, `queryGPIOChipInfo`, `queryGPIOLineInfo`, `findGPIOLineByName`, `ServiceServer`, `ServiceClient`, `PendingCall`, `Lifecycle`, `Node`, `NodeOption`, `NodeStats`, `LifecycleService`, `Executor`, `ExecutorOption`, `ExecGroupOption`, `NodeExecOption`, `ExecMode`, `WaitStrategy`, `FaultPolicy`, `ExecutorGroupStats`, `Logger::Ptr`, `TCPAppender`, and `TCPLogFormat`), unified `mar::tf::` local and shared-memory transforms, and `mar::urdf::` alias coexistence with `mar::tf::` (`Link`, `Joint`, `Rotation`). |
| [test_zenoh.cpp](../../test/test_zenoh.cpp) | `miniawarch/miniawarch.hpp` remote facade exports, compile-time `ZenohPayloadType` deduction and `BasePublisher`/`BaseSubscriber` concept checks, `ZenohSession` lifecycle/`loan()`/`getZID()`, dual-session loopback `RawPOD`, FlatBuffers `mar::msg::LogT` (workspace overflow, canonical encoding, corrupt wire bytes), borrowed `MemPool::ReadHandle` zero-deserialization forwarding, `RawVariable`, fragmented `ByteVector`, `UTF8String`, `Latest`/`Sequential` pull modes, wildcard push callbacks, and callback-thread deferred `close()` / subscriber / session teardown safety. |

[GitHub Actions](../../.github/workflows/ci.yml) runs `xmake build -g tests` and `xmake test -g tests -v` on `ubuntu-22.04` and `ubuntu-24.04` across GCC (`release`, `debug`, ASan + UBSan, and ThreadSanitizer), Clang 18, `aarch64` cross-compilation, standalone GCC/Clang header checks, GCC/Clang cross-compiler IPC contract interop, and CMake/`pkg-config` install consumption checks on every push and pull request to `main`.

## Next steps

- [miniAWARCH overview](../../README.md)
- [Product requirements](../PRD.md)
- [Development setup](../DEV_SETUP.md)
- [Contribute to miniAWARCH](../../CONTRIBUTING.md)
- [Changelog](../../CHANGELOG.md)
