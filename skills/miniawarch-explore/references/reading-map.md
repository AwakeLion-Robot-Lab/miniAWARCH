# miniAWARCH Reading Map

Read bottom to top along the target dependency chain defined in `xmake.lua`:
`miniawarch-al` -> `miniawarch-utils` -> `miniawarch-comm-ipc` -> `miniawarch-comm-web` / `miniawarch-comm-msgs` -> `miniawarch-core`.

## Implemented modules

| Target | Subsystem | Public header | Implementation or tool | Test or benchmark | Design doc |
| --- | --- | --- | --- | --- | --- |
| `miniawarch-al` | Shared memory | `include/miniawarch/osal/shm.hpp` | `include/miniawarch/impl/osal/shm_impl.hpp` | `test/test_shm.cpp` | `docs/design/osal.md` |
| `miniawarch-al` | Clocks and timers | `include/miniawarch/osal/time.hpp` | `include/miniawarch/impl/osal/time_impl.hpp` | `test/test_time.cpp` | `docs/design/osal.md` |
| `miniawarch-al` | Events and wait sets | `include/miniawarch/osal/event.hpp` | `include/miniawarch/impl/osal/event_impl.hpp` | `test/test_event.cpp` | `docs/design/osal.md` |
| `miniawarch-al` | Real-time threads | `include/miniawarch/osal/thread.hpp` | `include/miniawarch/impl/osal/thread_impl.hpp` | `test/test_thread.cpp` | `docs/design/osal.md` |
| `miniawarch-al` | Generic Linux HAL (`mar::hal`) | `include/miniawarch/hal/{uart,gpio,spi,pwm}.hpp` | `include/miniawarch/impl/hal/{uart,gpio,spi,pwm}_impl.hpp` | `test/test_hal.cpp`, `test/test_namespace_facade.cpp` | `docs/design/osal.md` |
| `miniawarch-utils` | Alignment and pow2 | `include/miniawarch/utils/align.hpp` | inline in header | `test/test_align.cpp` | `docs/design/utils.md` |
| `miniawarch-utils` | Hardware CRC | `include/miniawarch/utils/crc.hpp` | `include/miniawarch/impl/utils/crc_impl.hpp` | `test/test_crc.cpp` | `docs/design/utils.md` |
| `miniawarch-utils` | Lock-free queues | `include/miniawarch/utils/spsc_queue.hpp`, `mpmc_queue.hpp` | `include/miniawarch/impl/utils/spsc_queue_impl.hpp`, `mpmc_queue_impl.hpp` | `test/test_align.cpp` | `docs/design/utils.md` |
| `miniawarch-utils` | Seqlock primitives | `include/miniawarch/utils/seqlock.hpp` | inline in header | `test/test_ipc_pubsub.cpp`, `test/test_blackboard.cpp` | `docs/design/utils.md` |
| `miniawarch-utils` | Shared memory pool | `include/miniawarch/utils/mempool.hpp` | `include/miniawarch/impl/utils/mempool_impl.hpp` | `test/test_mempool.cpp` | `docs/design/utils.md` |
| `miniawarch-utils` | Packet buffer | `include/miniawarch/utils/packet_buffer.hpp` | `include/miniawarch/impl/utils/packet_buffer_impl.hpp` | `test/test_packet_buffer.cpp` | `docs/design/utils.md` |
| `miniawarch-utils` | Validated parameter snapshot (`mar::Param`) | `include/miniawarch/utils/param.hpp` | `include/miniawarch/impl/utils/param_impl.hpp` | `test/test_param.cpp`, `test/test_namespace_facade.cpp` | `docs/design/utils.md` |
| `miniawarch-utils` | Async logger | `include/miniawarch/utils/logger.hpp` | `include/miniawarch/impl/utils/logger_impl.hpp` | `test/test_logger.cpp` | `docs/design/utils.md` |
| `miniawarch-utils` | YAML 1.2 config | `include/miniawarch/utils/yaml_parser.hpp` | `include/miniawarch/impl/utils/yaml_parser_impl.hpp` | `test/test_yaml_parser.cpp` | `docs/design/utils.md` |
| `miniawarch-utils` | URDF 1.0 parser (`mar::urdf`) | `include/miniawarch/utils/urdf_parser.hpp` | `include/miniawarch/impl/utils/urdf_parser_impl.hpp` | `test/test_urdf_parser.cpp` | `docs/design/utils.md` |
| `miniawarch-utils` | Coordinate transforms (`mar::tf`) | `include/miniawarch/utils/tf_traits.hpp` | `include/miniawarch/impl/utils/tf_traits_impl.hpp` | `test/test_tf_traits.cpp` | `docs/design/utils.md` |
| `miniawarch-comm-ipc` | Wire layout and concepts | `include/miniawarch/comm/layout.hpp` | inline in header | `test/test_ipc_pubsub.cpp`, `test/test_fbs_pubsub.cpp` | `docs/design/comm-ipc.md` |
| `miniawarch-comm-ipc` | FlatBuffers slot codec | `include/miniawarch/comm/serializer.hpp` | inline in header + `tools/fbs_traits_gen.cpp` | `test/test_fbs_pubsub.cpp` | `docs/design/comm-ipc.md` |
| `miniawarch-comm-ipc` | CRTP pub/sub bases | `include/miniawarch/comm/base_publisher.hpp`, `base_subscriber.hpp` | inline in headers | `test/test_ipc_pubsub.cpp` | `docs/design/comm-ipc.md` |
| `miniawarch-comm-ipc` | Local IPC pub/sub | `include/miniawarch/comm/ipc/publisher.hpp`, `subscriber.hpp` | `include/miniawarch/impl/comm/ipc/publisher_impl.hpp`, `subscriber_impl.hpp`, `subscriber_registry_impl.hpp` | `test/test_ipc_pubsub.cpp` | `docs/design/comm-ipc.md` |
| `miniawarch-comm-ipc` | Local IPC service | `include/miniawarch/comm/ipc/service.hpp` | `include/miniawarch/impl/comm/ipc/service_impl.hpp` | `test/test_ipc_service.cpp`, `test/test_namespace_facade.cpp` | `docs/design/comm-ipc.md` |
| `miniawarch-comm-ipc` | Shared blackboard | `include/miniawarch/comm/blackboard.hpp` | `include/miniawarch/impl/comm/blackboard_impl.hpp` | `test/test_blackboard.cpp` | `docs/design/comm-ipc.md` |
| `miniawarch-comm-ipc` | Shared-memory transforms (`mar::comm`, `mar::tf`) | `include/miniawarch/comm/tf.hpp` | `include/miniawarch/impl/comm/tf_impl.hpp` | `test/test_tf.cpp` | `docs/design/comm-ipc.md` |
| `miniawarch-comm-ipc` | Multi-sensor sync | `include/miniawarch/comm/base_synchronizer.hpp`, `comm/ipc/seam_synchronizer.hpp`, `latest_time_synchronizer.hpp` | `include/miniawarch/impl/comm/ipc/seam_synchronizer_impl.hpp`, `latest_time_synchronizer_impl.hpp` | `test/test_seam_synchronizer.cpp`, `test/test_latest_time_synchronizer.cpp` | `docs/design/comm-synchronizer.md` |
| `miniawarch-comm-ipc` | Cross-domain clock sync (`mar::comm`) | `include/miniawarch/comm/ticsync.hpp` | `include/miniawarch/impl/comm/ticsync_impl.hpp` | `test/test_ticsync.cpp`, `test/test_namespace_facade.cpp` | `docs/design/comm-synchronizer.md` |
| `miniawarch-comm-web` | Remote Zenoh pub/sub (`mar::comm::web`) | `include/miniawarch/comm/web/zenoh_{session,publisher,subscriber}.hpp` | `include/miniawarch/impl/comm/web/zenoh_{session,publisher,subscriber}_impl.hpp` | `test/test_zenoh.cpp` | `docs/design/comm-ipc.md` |
| `miniawarch-core` | Unified umbrella facade (`mar::`) | `include/miniawarch/miniawarch.hpp` | re-exports in each leaf header | `test/test_namespace_facade.cpp` | `docs/design/README.md` |
| `miniawarch-comm-msgs` | Built-in schemas (`mar.msg`) | `include/miniawarch/comm/msg/{header,imu,servo,log,tf}.fbs` | `xmake/rules/flatbuffers.lua` (`rule("miniawarch.flatbuffers")`) + `tools/fbs_traits_gen.cpp` | `test/test_fbs_pubsub.cpp`, `test/test_tf.cpp` | `docs/design/comm-ipc.md` |
| `miniawarch-core` | Node lifecycle (`mar::core`) | `include/miniawarch/core/lifecycle.hpp` | `include/miniawarch/impl/core/lifecycle_impl.hpp` | `test/test_lifecycle.cpp`, `test/test_namespace_facade.cpp` | `docs/design/core.md` |
| `miniawarch-core` | Composable base node (`mar::core`) | `include/miniawarch/core/node.hpp` | `include/miniawarch/impl/core/node_impl.hpp` | `test/test_node.cpp`, `test/test_namespace_facade.cpp` | `docs/design/core.md` |
| `miniawarch-core` | Multi-group executor (`mar::core`) | `include/miniawarch/core/executor.hpp` | `include/miniawarch/impl/core/executor_impl.hpp` | `test/test_executor.cpp`, `test/test_namespace_facade.cpp` | `docs/design/core.md` |
| `miniawarch-core` | Self-driven real-time node (`mar::core`) | `include/miniawarch/core/rt_node.hpp` | `include/miniawarch/impl/core/rt_node_impl.hpp` | `test/test_rt_node.cpp`, `test/test_namespace_facade.cpp` | `docs/design/core.md` |
| Benchmarks | S1-S5 & M0-M5 multi-framework IPC suites | `benchmark/README.md` | `benchmark/src/bench_s1..s5*.cpp`, `benchmark/src/bench_m*.cpp`, `benchmark/{iceoryx2_bench,horus_bench,ros2_bench}/` | `benchmark/run_benchmarks.sh`, `benchmark/run_memory_benchmarks.sh` | `README.md` |

## Non-obvious repository facts

- **Namespaces and umbrella facade**: Root C++ namespace is `mar::` (`mar::osal`, `mar::hal`, `mar::utils`, `mar::comm`, `mar::comm::ipc`, `mar::comm::web`, `mar::core`, `mar::tf` for `utils/tf_traits.hpp` plus `comm/tf.hpp` re-exports, and `mar::utils::urdf` aliased as `mar::urdf`), and built-in FlatBuffers schemas declare `namespace mar.msg;`. Each leaf header re-exports public symbols one hop into `mar::`, and the unified umbrella facade header lives at `include/miniawarch/miniawarch.hpp`.
- **1 zero-byte planned header**: `comm/ipc/bridge.hpp` (excluded from `xmake install` via `remove_headerfiles`).
- **Shared pool registry**: `include/miniawarch/impl/comm/ipc/subscriber_registry_impl.hpp` implements the 62-subscriber OFD byte-lock protocol (`TopicHeader` bytes `192..253`) shared by `Publisher` and `Subscriber`.
- **Three local IPC namespaces**: pub/sub topics map to `/dev/shm/aw_<sanitized>_<16hex>` via `layout::encodeTopicSHMName()`, blackboards map to `/dev/shm/aw_bb_<sanitized>_<16hex>` via `"bb_" + layout::encodeTopicSHMName()`, and local services bind Linux abstract `AF_UNIX` `SOCK_SEQPACKET` sockets at `\0aw_svc_<prefix<=64>_<16hex>` via `buildAbstractServiceAddress()`.
- **Build and CI truth**: `xmake.lua` owns options, dependencies, targets, `EIGEN_DONT_PARALLELIZE` and debug `EIGEN_RUNTIME_NO_MALLOC` defines, and automatic `test/*.cpp` registration (`test_fbs_pubsub` links `miniawarch-comm-msgs` + `miniawarch.flatbuffers`; `test_ipc_service` and `test_tf` link `miniawarch-comm-msgs`; `test_zenoh*` links `miniawarch-comm-web` and `miniawarch-comm-msgs`). Custom rules live under `xmake/rules/` (`flatbuffers.lua` and `install_export.lua`). `.github/workflows/ci.yml` owns the compiler and sanitizer matrix.
