# miniAWARCH Reading Map

Read from bottom to top along the dependency chain (`miniawarch-al` -> `miniawarch-utils` -> `miniawarch-comm` -> `miniawarch-comm-msgs`).

## Implemented modules

| Layer / target | Subsystem | Public header | Implementation / tool | Test suite | Design doc |
| --- | --- | --- | --- | --- | --- |
| `miniawarch-al` | Shared memory | `include/miniawarch/osal/shm.hpp` | `include/miniawarch/impl/osal/shm_impl.hpp` | `test/test_shm.cpp` | `docs/design/osal.md` |
| `miniawarch-al` | Clocks & timers | `include/miniawarch/osal/time.hpp` | `include/miniawarch/impl/osal/time_impl.hpp` | `test/test_time.cpp` | `docs/design/osal.md` |
| `miniawarch-al` | Events & wait sets | `include/miniawarch/osal/event.hpp` | `include/miniawarch/impl/osal/event_impl.hpp` | `test/test_event.cpp` | `docs/design/osal.md` |
| `miniawarch-al` | Real-time threads | `include/miniawarch/osal/thread.hpp` | `include/miniawarch/impl/osal/thread_impl.hpp` | `test/test_thread.cpp` | `docs/design/osal.md` |
| `miniawarch-utils` | Alignment & pow2 | `include/miniawarch/utils/align.hpp` | inline in header | `test/test_align.cpp` | `docs/design/utils.md` |
| `miniawarch-utils` | Hardware CRC | `include/miniawarch/utils/crc.hpp` | `include/miniawarch/impl/utils/crc_impl.hpp` | `test/test_crc.cpp` | `docs/design/utils.md` |
| `miniawarch-utils` | Lock-free queues | `include/miniawarch/utils/spsc_queue.hpp`, `mpmc_queue.hpp` | `include/miniawarch/impl/utils/spsc_queue_impl.hpp`, `mpmc_queue_impl.hpp` | `test/test_align.cpp` | `docs/design/utils.md` |
| `miniawarch-utils` | Seqlock primitives | `include/miniawarch/utils/seqlock.hpp` | inline in header | `test/test_ipc_pubsub.cpp`, `test/test_blackboard.cpp` | `docs/design/utils.md` |
| `miniawarch-utils` | Shared memory pool | `include/miniawarch/utils/mempool.hpp` | `include/miniawarch/impl/utils/mempool_impl.hpp` | `test/test_mempool.cpp` | `docs/design/utils.md` |
| `miniawarch-utils` | Packet buffer | `include/miniawarch/utils/packet_buffer.hpp` | `include/miniawarch/impl/utils/packet_buffer_impl.hpp` | `test/test_packet_buffer.cpp` | `docs/design/utils.md` |
| `miniawarch-utils` | Async logger | `include/miniawarch/utils/logger.hpp` | `include/miniawarch/impl/utils/logger_impl.hpp` | `test/test_logger.cpp` | `docs/design/utils.md` |
| `miniawarch-utils` | YAML 1.2 config | `include/miniawarch/utils/yaml_parser.hpp` | `include/miniawarch/impl/utils/yaml_parser_impl.hpp` | `test/test_yaml_parser.cpp` | `docs/design/utils.md` |
| `miniawarch-comm` | Wire layout & concepts | `include/miniawarch/comm/layout.hpp` | inline in header | `test/test_ipc_pubsub.cpp`, `test/test_fbs_pubsub.cpp` | `docs/design/comm-ipc.md` |
| `miniawarch-comm` | FlatBuffers slot codec | `include/miniawarch/comm/serializer.hpp` | inline in header + `tools/fbs_traits_gen.cpp` | `test/test_fbs_pubsub.cpp` | `docs/design/comm-ipc.md` |
| `miniawarch-comm` | CRTP pub/sub bases | `include/miniawarch/comm/base_publisher.hpp`, `base_subscriber.hpp` | inline in headers | `test/test_ipc_pubsub.cpp` | `docs/design/comm-ipc.md` |
| `miniawarch-comm` | Local IPC pub/sub | `include/miniawarch/comm/ipc/publisher.hpp`, `subscriber.hpp` | `include/miniawarch/impl/comm/ipc/publisher_impl.hpp`, `subscriber_impl.hpp`, `subscriber_registry_impl.hpp` | `test/test_ipc_pubsub.cpp` | `docs/design/comm-ipc.md` |
| `miniawarch-comm` | Shared blackboard | `include/miniawarch/comm/blackboard.hpp` | `include/miniawarch/impl/comm/blackboard_impl.hpp` | `test/test_blackboard.cpp` | `docs/design/comm-ipc.md` |
| `miniawarch-comm` | Multi-sensor sync | `include/miniawarch/comm/base_synchronizer.hpp`, `comm/ipc/seam_synchronizer.hpp`, `latest_time_synchronizer.hpp` | `include/miniawarch/impl/comm/ipc/seam_synchronizer_impl.hpp`, `latest_time_synchronizer_impl.hpp` | `test/test_seam_synchronizer.cpp`, `test/test_latest_time_synchronizer.cpp` | `docs/design/comm-synchronizer.md` |
| `miniawarch-comm-msgs` | Built-in schemas | `include/miniawarch/comm/msg/{header,imu,servo,log}.fbs` | `xmake.lua` (`rule("miniawarch.flatbuffers")`) + `tools/fbs_traits_gen.cpp` | `test/test_fbs_pubsub.cpp` | `docs/design/comm-ipc.md` |

## Non-obvious repository facts

- **0-byte planned placeholders**: `comm/ipc/bridge.hpp`, `comm/ipc/rt_publisher.hpp`, `comm/ipc/rt_subscriber.hpp`, `comm/web/zenoh_*.hpp`, `core/*.hpp`, `hal/*.hpp`, `utils/eigen.hpp`, and `utils/tf.hpp` are currently empty placeholders reserved for Phases 1–3 (`docs/PRD.md`).
- **Shared registry helper**: `include/miniawarch/impl/comm/ipc/subscriber_registry_impl.hpp` implements the 62-subscriber OFD byte-lock (`TopicHeader` bytes `192..253`) protocol shared by `Publisher` and `Subscriber`.
- **Two shared-memory namespaces under `/dev/shm`**: Pub/Sub topics map to `/dev/shm/aw_<sanitized>_<16hex>` via `layout::encodeTopicShmName()`; blackboards map to `/dev/shm/aw_bb_<sanitized>_<16hex>` via `"bb_" + layout::encodeTopicShmName()`.
- **Build & CI single source of truth**: `xmake.lua` defines all header-only targets, `rule("miniawarch.flatbuffers")`, `rule("miniawarch.install_export")`, and automatic `test/*.cpp` discovery; `.github/workflows/ci.yml` defines the verified compiler and sanitizer matrix.
