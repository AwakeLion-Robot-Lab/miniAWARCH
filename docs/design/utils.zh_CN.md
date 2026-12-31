# 基础工具层设计文档（`miniawarch-utils`）

[English](utils.md) | 简体中文 | [设计文档总览](README.zh_CN.md)

## 术语表

- **伪共享（False Sharing）**：多核处理器同时高频修改位于同一条 64 字节缓存行上的无关变量，导致各核心缓存副本反复失效的性能退化现象。
- **顺序锁（Seqlock）**：单写入端、多读取端乐观并发原语；读取端在复制数据前后核对偶数序号，若中途被写入覆盖则重试。
- **槽位代次（Slot Generation）**：`MemPool` 每个槽位保存的单调递增 48 位标签，用于在读取端校验描述符时拒绝 ABA 复用。
- **双缓冲配置**：维护两份配置槽位并通过原子引用计数切换，让实时生产者无锁读取生效规则，低频修改者在互斥锁下更新非活跃槽位。
- **Slicing-by-8**：每次循环按 8 字节查 `8 x 256` 编译期表计算校验和的软件 CRC 算法。
- **Hamilton 四元数**：遵循 Hamilton 代数（`i^2 = j^2 = k^2 = ijk = -1`）与 ROS REP-0103 右手旋转规则、按标量在前的 `(w, x, y, z)` 布局存储的单位四元数。
- **最近公共祖先（LCA）**：单父节点 ROS REP-0105 坐标树中两个坐标系的最深公共祖先帧，通过 `LCAT<FromT, ToT>` 在编译期求值。

## 概览与问题背景

`miniawarch-utils` 为 `miniawarch-comm-ipc` 及下游机器人应用提供核心无锁并发基础件、跨进程共享内存存储、异步日志、YAML 1.2 配置管理、URDF 1.0 解析、硬件加速校验和与编译期坐标变换，由统一聚合门面头文件 [miniawarch.hpp](../../include/miniawarch/miniawarch.hpp) 引入。通用工具声明于 `mar::utils` 并一跳导出至 `mar::`，URDF 1.0 数据结构位于 `mar::utils::urdf`（别名为 `mar::urdf`），`utils/tf_traits.hpp` 中的坐标变换直接声明于 `mar::tf`：

- **对齐与无锁并发基础件**：[align.hpp](../../include/miniawarch/utils/align.hpp)、[spsc_queue.hpp](../../include/miniawarch/utils/spsc_queue.hpp)、[mpmc_queue.hpp](../../include/miniawarch/utils/mpmc_queue.hpp)、[seqlock.hpp](../../include/miniawarch/utils/seqlock.hpp)。
- **共享内存存储**：[mempool.hpp](../../include/miniawarch/utils/mempool.hpp)、[packet_buffer.hpp](../../include/miniawarch/utils/packet_buffer.hpp)。
- **日志、配置管理、实时参数快照、URDF 1.0 解析、URDF-TF 桥接与 CRC**：[param.hpp](../../include/miniawarch/utils/param.hpp)、[logger.hpp](../../include/miniawarch/utils/logger.hpp)、[yaml_parser.hpp](../../include/miniawarch/utils/yaml_parser.hpp)、[urdf_parser.hpp](../../include/miniawarch/utils/urdf_parser.hpp)、[urdf_tf.hpp](../../include/miniawarch/utils/urdf_tf.hpp)、[crc.hpp](../../include/miniawarch/utils/crc.hpp)。
- **坐标变换**：[tf_traits.hpp](../../include/miniawarch/utils/tf_traits.hpp)（基于 `eigen 5.0.1` 与 `manif 0.0.5` 的编译期连续内存 POD 坐标变换树，配合跨进程共享内存封装 [comm/tf.hpp](../../include/miniawarch/comm/tf.hpp)，构建时启用 `EIGEN_DONT_PARALLELIZE`，调试模式启用 `EIGEN_RUNTIME_NO_MALLOC`）。

## 设计思考

### 无锁环形队列与 `Seqlock`：消除伪共享与 C++ 数据竞争

在 ARM64 和 x86_64 上实现高频环形队列与顺序锁，常见三类问题：读写索引紧挨着放会引发多核缓存行反复失效；把容量向上取 2 的幂在接近 `std::size_t` 上界时会发生无符号溢出；顺序锁里直接调用普通 `std::memcpy` 会在并发覆写时构成 C++20 数据竞争并被 ThreadSanitizer 报错。

`utils/align.hpp` 统一提供 `kCacheLineSize = 64` 及带溢出检查的 `isPow2()`、`isPow2Capacity()`、`alignUp()`、`roundUpPow2()` 与 `isAligned()`。`SPSCQueue` 将不变的缓冲区指针与 `mask_` 归组在首条缓存行并置于 `alignas(64)` 的 `wIdx_` 与 `rIdx_` 之前（共占 3 条缓存行），`MPMCQueue` 将读写索引隔离在各自 `alignas(64)` 缓存行上；两者均通过 `static_assert` 强制核对 `is_always_lock_free` 与 `is_nothrow_assignable_v`。`Seqlock` 采用 C++20 `std::atomic_ref` 原子复制内联字节，并将单次读取重试上限设为 16 次。

### 共享内存池（`utils/mempool`）与报文缓冲（`utils/packet_buffer`）：保持底层协议无关并支持崩溃回收

`MemPool` 与 `PacketBuffer` 统一承载定长大 POD、变长 POD 和 FlatBuffers 载荷，只管理原始字节切片 `(offset, size)`、48 位槽位代次和 64 位所有权位图，不耦合任何消息协议细节。用按持有者分位的 `owners` 位图与本地无锁 `local_handles_` 替代汇总引用计数与空闲队列，使 `SIGKILL` 清理保持幂等；把描述符环放到 `MemPool` 之后，则在任意深度下都保持 448 字节的固定池起始偏移（完整推演见[共享内存 IPC 设计文档](comm-ipc.zh_CN.md#设计思考三从实验室跑通到真机长期运行)）。

### 异步日志（`utils/logger`）：隔离关键告警、闪存磨损与 `mlockall` 占用

在嵌入式开发板上，如果在 1 kHz 控制线程里直接往串口或 SD/eMMC 写日志，单次写入就可能造成数毫秒卡顿。把 I/O 挪到后台线程能解耦热路径，但紧接着会出现四个现实问题：

1. **常规日志洪峰淹没崩溃告警**：共用同一条队列时，高频 `DEBUG`/`INFO` 输出会塞满队列，把崩溃前最关键的 `ERROR`/`FATAL` 挤掉。
2. **热路径动态内存分配**：每次记录日志都拼接 `std::string` 会破坏实时确定性。
3. **`mlockall` 下的内存膨胀**：内联双配置表会拉大 `sizeof(Logger)`，同步日志器分配未使用的 MPMC 队列会白占内存，而 glibc 默认 8 MB 线程内存会在 `mlockall` 下把每条日志线程都锁定 8 MB 物理内存。
4. **运行期过滤规则加锁竞争**：如果每条日志提交都要加互斥锁读取标签过滤表，实时线程之间会互相阻塞。

`utils/logger` 逐项给出对应机制：

- 定长内联 `LogEvent` 直接构造在队列槽位中，零堆内存分配。
- `VERBOSE..WARN` 进入 `normal_queue`，`ERROR` 与 `FATAL` 进入 `critical_queue`，后台每批优先清空关键队列。
- 异步队列、缓存行隔离计数器和 POSIX 工作线程状态集中在 `async_state_` 中，仅在 `Option::async == true` 时分配；外置双缓冲 `config_slots_[2]` 把内联 `sizeof(Logger)` 压在 512 字节以内并让生产者无锁读取过滤规则。
- 后台线程通过 `pthread_create` 搭配按页对齐的 `Option::worker_stack_size`（默认 `kDefaultWorkerStackSize = 256 KiB`，对照 `getMinWorkerStackSize()` 校验）启动；`FileAppender` 用定长缓冲聚合写入、按体积轮转并在 `flush()` 或关键级别调用 `fsync()`；`TCPAppender` 通过非阻塞 POSIX TCP 套接字（`TCP_NODELAY`、`MSG_NOSIGNAL`）以零堆分配 RFC 8259 NDJSON（`TCPLogFormat::JSONLine`）或纯文本（`TCPLogFormat::PlainText`）推送日志，在构造期预解析多地址端点，通过有界连接/发送超时与限频自动重连确保离线接收端不会拖慢工作线程。

### YAML 配置管理（`utils/yaml_parser`）：启动配置清晰性与防断电原子保存

文本解析和磁盘写入属于启动、工具和维护路径。`YAMLConfig` 基于 `rapidyaml 0.16.0` 提供值语义文档对象，支持深拷贝、`noexcept` 移动与 `const YAMLConfig` 多线程无锁并发只读。点分路径（如 `sensors.imu.0.rate_hz`）通过 `std::string_view` 切片零堆分配遍历，仅在报错时沿父链接惰性拼装完整路径。接口提供严格 YAML 1.2 强类型 `get<T>()`/`set<T>()`、原生只读 `getRoot()`（`ryml::ConstNodeRef`），并在 `set()`/`erase()` 超过死区阈值时于内部自动整理内存区。

嵌入式板卡经常在写配置中途意外断电，原地截断覆写容易留下空文件。`save()` 采用同目录临时文件写入、`fsync()`（自动重试 `EINTR`）、POSIX `rename()` 原子替换以及父目录 `fsync()`，确保断电后要么保留完整旧配置，要么生效完整新配置。内部内存区整理与 `---` 文档解包在克隆子树时保留 `ryml::KEY_STYLE` 与 `ryml::VAL_STYLE` 标志，保证 `|` 与 `>` 多行块标量在写回后保持原样。

### 实时参数快照（`utils/param`）：无锁双缓冲读取与串行校验写入

控制循环通常以 1 kHz 读取调参快照，而参数更新仅在配置重载或 IPC 调参时偶发到达。若在非实时写者与 `SCHED_FIFO` 读者之间共用互斥锁，就会引入优先级反转；若原地覆盖单一槽位，写者在复制中途被抢占又会迫使实时读者停滞。

`Param<T>`（`utils/param.hpp`、`impl/utils/param_impl.hpp`）以 `ParamValueCpt<T>` 约束无修饰、可平凡复制且标准布局的结构体（兼容无默认构造函数的类型，经 `std::bit_cast<T>` 还原），将 `version_`、`rejected_count_`、`slots_[0..1]`、`slot_t::seq`/`slot_t::version` 与 `slot_t::bytes` 隔离在独立 64 字节缓存行上；冷路径多写者在 `write_mtx_` 下串行校验候选快照，仅写入空闲槽位 `(version_ + 1) & 1`，并通过 `details::seqlockAtomicStoreBytes()` / `seqlockAtomicLoadBytes()` 完成无数据竞争拷贝。因为每个槽位自带 `seq` 与 `version`，正在读取活跃槽位的实时读者在并发更新另一槽位时可直接返回无撕裂快照，并通过 `fromYAML()` / `tryReloadFromYAML()` 直接衔接 `YAMLConfig`。

### URDF 1.0 解析器（`utils/urdf_parser`）：单一 XML 依赖、日志复用与严格树拓扑校验

在嵌入式 Linux 开发板上加载标准机器人描述文件，需要在独立于 ROS 运行时、`console_bridge` 与动力学求解器的前提下完成 XML 解析。上游 `urdfdomcpp` 已剥离 ROS 依赖并迁移至 `tinyxml2`，但仍直接向 `std::cout`/`std::cerr` 输出诊断文本，且存在 `parseURDF` 忽略 `parseLink`/`parseMaterial` 布尔返回值以及 `parseRay`/`parseModelState` 恒返回 `false` 的缺陷。

`utils/urdf_parser` 基于 `ros/urdfdom` 与 `BenjaminNavarro/urdfdomcpp`（BSD-3-Clause）适配为仅头文件实现，置于 `mar::utils::urdf` 命名空间下（别名为 `mar::urdf`，与 `utils/tf_traits.hpp` 中 `mar::tf` 命名空间的 `Link`、`Joint`、`Rotation` 隔离），仅依赖 `tinyxml2 11.0.0` 与 `utils/logger.hpp`：

- **结构化日志复用**：全部告警、默认值提示与解析错误统一路由至调用方传入的 `mar::utils::Logger*`（默认 `nullptr` 静默解析，避免隐式拉起全局异步日志线程；传入有效指针时以标签 `"urdf"` 输出），不触碰 `stdout` 或 `stderr`。同时提供显式 `Rotation::fromXYZW()`/`fromWXYZ()` 与 `toTFRotation()`/`fromTFRotation()`/`toTFTransform()`/`fromTFTransform()`，在 URDF `(x, y, z, w)` 与 `mar::tf` Hamilton `(w, x, y, z)` 之间显式转换。
- **快速失败解析与拓扑校验**：`Model::fromString()` 与 `Model::fromFile()` 拦截内嵌空字节、通过尾部注释标记拦截 TinyXML2 顶层多余闭合标签提前截断问题，允许跨连杆重复出现内容一致的内联 `<visual><material>` 并共享同一材质实例，并对非法版本、顶层重复名称、同名冲突内联材质、未定义材质或联动关节、自联动与循环联动、缺失关节限位、多父节点、多根节点及环路连杆图抛出 `ParseError`。
- **无环所有权管理**：`Model` 以 `std::shared_ptr` 持有 `links_`、`joints_`、`materials_` 与 `root_link_`，各 `Link` 通过 `std::weak_ptr<Link>` 保存父连杆回指（`getParent()`/`setParent()`），释放时无循环引用泄漏。

### URDF 到 TF 桥接（`utils/urdf_tf` 与 `tools/urdf_tf_gen.cpp`）

头文件：[urdf_tf.hpp](../../include/miniawarch/utils/urdf_tf.hpp) 与 [urdf_tf_impl.hpp](../../include/miniawarch/impl/utils/urdf_tf_impl.hpp)；构建期生成工具：[urdf_tf_gen.cpp](../../tools/urdf_tf_gen.cpp) 及 XMake 规则 [urdf_tf.lua](../../xmake/rules/urdf_tf.lua)。

- **构建期拓扑生成（`urdf_tf_gen` / `miniawarch.urdf_tf`）**：复用 `urdf_parser.hpp` 解析 `.urdf` 文件，生成包含 CRTP `Link` 标签类型（带 `kName`）、`mar::tf::Joint<ChildT>` 特化（`fixed` 映射为 `FixedJoint`，`continuous`/`revolute`/`prismatic` 映射为 `DynamicJoint`）以及 `RootLink`、`StaticTree`、`StaticTf`、`DynamicTree`、`DynamicTf` 别名的精简头文件。非法转轴、非法限位、不支持的关节类型（`floating`/`planar`）与标识符冲突均在构建期立即报错。
- **运行期数值加载与关节运动学（`mar::urdf` 与 `mar::tf`）**：`makeStaticTreeFromURDF<ChildTs...>(model)` 与 `StaticTransform::fromURDF()` 从运行期 `mar::urdf::Model` 校验并填充全部固定外参，修改标定数值时免重编译即可生效。`JointKinematics<ScalarT>` 将校验后的初始位姿、单位化转轴、关节类型与限位保存为可平凡复制 POD，支持在实时循环中零堆分配调用 `evaluate(position)` 与 `isWithinLimits(position)`，并提供单次求值接口 `computeJointTransform()`。

### 硬件加速 CRC（`utils/crc`）：免全局指令集参数的便携加速

硬件 CRC 指令（x86_64 的 `SSE4.2`、`PCLMULQDQ`、`AVX-512 VPCLMULQDQ` 与 AArch64 的 ARMv8 `+crc`）速度远超逐字节计算，但在编译参数里全局打开 `-mavx512f` 或 `-march=armv8-a+crc` 会让二进制无法在老硬件上运行。

`utils/crc` 将各硬件内核放在独立的函数级 `target` 属性下，首次调用时探测处理器能力并缓存到松弛原子变量（x86_64 用 `__builtin_cpu_supports`，Linux AArch64 用 `getauxval(AT_HWCAP)`）。不支持对应指令集的平台自动执行按 `(WidthT, Poly, RefIn)` 去重的编译期 `8 x 256` `Slicing-by-8` 查表实现；同时通过 `std::is_constant_evaluated()` 支持编译期 `constexpr` 求值，并提供 `combine()` 在不重读载荷的前提下拼接分片校验和。

### 坐标变换（`utils/tf_traits`）：连续内存 POD 存储与编译期拓扑

嵌入式 Linux 开发板上的机器人管线既需要高速进程内刚体数学运算，也需要跨进程共享内存直接传输。`BaseJoint` 以普通字段存放 `Translation<Scalar>`（米制 `x, y, z`）与 Hamilton `Rotation<Scalar>`（`w, x, y, z`），并通过基于组合的 `details::contiguous_pack_t` 依次排列唯一边，使 `Transform<double>`（`56 B`）、`Transform<float>`（`28 B`）、`StampedTransform<double>`（`64 B`）、`StampedTransform<float>`（`40 B`，含显式零初始化的 4 字节 `reserved` 字段）、`BaseJoint` 以及整棵 `TransformTree<ChildTs...>` 均保持可平凡复制与标准布局（满足 `RawPODMessageCpt`）。`ScalarCpt` 将标量约束为无修饰的 `float` 与 `double`，确保全部带时间戳载荷无隐式填充字节。

模块遵循 ROS REP-0103（右手坐标系与国际单位制）、ROS REP-0105（单父节点坐标树及 `p_parent = R * p_child + t` 规范边方向），并参考 [FastTF](https://github.com/qzhhhi/FastTF) 的编译期拓扑建模方式：每个坐标系继承 CRTP `Link<Derived, Scalar>`，通过特化 `Joint<ChildT>`（继承 `FixedJoint<Parent, Child>` 或 `DynamicJoint<Parent, Child>`，根节点默认 `Parent = NullLink`）绑定唯一父节点。`LCAT<FromT, ToT>` 在编译期完成最近公共祖先求值（最大深度受 `details::kMaxTreeDepth = 64` 保护），免去运行期字符串哈希与图遍历。多跳 `lookupTransform()`、`lookupSE3()` 与 `cast()` 直接在 POD 四元数与向量运算层完成整条路径累乘（`Rotation::rotate()`、`Rotation::operator*`、`Transform::inverse()`、`Transform::operator*`），经 `details::promoteTransform()` 在混合 `float`/`double` 拓宽时执行单边归一化，并在多跳输出末尾按 `details::kPathNeedsNormalize` 统一归一化一次，仅在请求 `manif::SE3<Scalar>` 时通过直接系数填充（`details::toSE3Unchecked()`）按需构造。关于几何约定、紧凑 POD 布局以及 `utils/tf_traits` 与 `comm/tf` 的跳边性能权衡推演，见[共享内存 IPC 设计文档](comm-ipc.zh_CN.md#设计思考五跨进程坐标变换tf的几何约定紧凑-pod-与跳边权衡)。

## 需求与实时边界

关联 [PRD.zh_CN.md](../PRD.zh_CN.md)：`R-RT-01`、`R-RT-05`、`R-RT-06`、`R-RT-07`、`R-UTILS-01` 至 `R-UTILS-09`。

- **热路径（无锁、零堆内存分配、`noexcept`）**：`utils/align` 辅助函数、`SPSCQueue` 与 `MPMCQueue` 入队出队、`Seqlock` 读写、`MemPool` 的 `tryAlloc()`/`tryAcquire()` 与句柄析构、`PacketBuffer` 的 `tryReserve()`/`commit()`/`discard()`/`tryAcquire()`、`Param<T>` 的 `getVersion()`/`getRejectedCount()`/`read()`/`readIfChanged()`/`tryReadIfChanged()`、`Logger` 日志提交与 `getStats()`、`const YAMLConfig` 点分路径 `has()`/`isNull()` 与标量 `get<T>()`、`CRC` 的全部 `compute()`/`init()`/`update()`/`finalize()`/`combine()` 接口、`utils/urdf_tf` 中的 `JointKinematics::evaluate()`/`isWithinLimits()`，以及 `utils/tf_traits` 的 POD 读接口与条件 `noexcept` 写接口（`getTransform()`、`getTranslation()`、`getRotation()`、`setTransform()`、`setState()`、`getRawData()`），以及零堆内存分配的 `lookupSE3()`、`lookupTransform()` 与 `cast()`（在 `NDEBUG` 或 `MANIF_NO_DEBUG` 下为 `noexcept`，并在 `EIGEN_RUNTIME_NO_MALLOC` 调试构建中通过 `Eigen::internal::set_is_malloc_allowed(false)` 核验）。
- **冷路径（出错即抛出异常）**：队列/内存池/日志器初始化、`Param<T>` 构造（`fromYAML()`）与互斥串行更新（`tryUpdate()`、`tryReloadFromYAML()`）、`YAMLConfig::fromFile()`/`fromString()`/`set()`/`save()`、`urdf::Model::fromFile()`/`fromString()`、`parseDouble()`、`extractJointKinematics()`、`computeJointTransform()` 与 `makeStaticTreeFromURDF()`（构造完成后的 `const urdf::Model` 支持多线程并发只读），以及非法容量或内存对齐配置在入口立即抛出类型化异常。

## 使用场景

| 场景 | 前置配置 | 触发动作 | 预期行为 |
| --- | --- | --- | --- |
| 锁定内存控制进程中的双队列异步日志 | 在启用 `mlockall` 的开发板上配置 `Option::async = true`、`worker_stack_size = 256 KiB` 与轮转 `FileAppender` 的 `Logger`。 | 高频 `INFO` 日志塞满 `normal_queue`，同时实时线程发出 `LOG_ERROR`。 | `critical_queue` 零堆分配送达并 `fsync()` 错误日志，`getStats()` 准确报告常规队列丢弃数量。 |
| 防断电损坏的机器人标定参数持久化 | 通过 `YAMLConfig::fromFile("calib.yaml")` 打开标定配置文件。 | 调用 `set()` 修改 `sensors.imu.0.bias` 并执行 `save()`。 | 严格 YAML 1.2 强类型检查在加载阶段拦截错误类型，`save()` 经临时文件、`fsync()`、`rename()` 与父目录 `fsync()` 完成原子更新。 |

## 接口与用法

包含统一聚合门面头文件 [miniawarch.hpp](../../include/miniawarch/miniawarch.hpp) 可一次性引入全部模块，也可按需包含单个叶头文件。通用工具符号已一跳导出至 `mar::`，坐标变换位于 `mar::tf::`，URDF 1.0 类型位于 `mar::urdf::`（`mar::utils::urdf`）。

```cpp
#include "miniawarch/utils/crc.hpp"
#include "miniawarch/utils/logger.hpp"
#include "miniawarch/utils/yaml_parser.hpp"

// 1. YAML 1.2 配置加载、强类型读取与修改
auto cfg = mar::YAMLConfig::fromString("sensors:\n  imu:\n    rate_hz: 800\n");
const int rate = cfg.get<int>("sensors.imu.rate_hz");
cfg.set("sensors.imu.rate_hz", 1000);

// 2. 运行期硬件加速单次 CRC-32C 计算
const char payload[] = "123456789";
const auto sum = mar::crc32c(payload, 9);

// 3. 异步日志诊断计数读取
mar::Logger::Option opts {};
opts.async = true;
mar::Logger logger("app", mar::LogLevel::level::INFO, opts);
const auto stats = logger.getStats();
(void)rate;
(void)sum;
(void)stats;
```

## 实现细节

### 内存对齐、无锁队列与顺序锁（`utils/seqlock`）

![miniAWARCH 无锁队列与顺序锁同步机制](../assets/diagrams/utils-lockfree-primitives.zh_CN.svg)

- **`utils/align`**：64 字节缓存行常量 `kCacheLineSize`、受 `UnsignedIntegerCpt` 约束的 `isPow2()` 与 `isPow2Capacity()`、带溢出检查的 `alignUp()` 与 `roundUpPow2()` 以及 `isAligned()`。
- **`MPMCQueue<DataT, Allocator>`**：2 的幂有界多生产者多消费者无锁环，每槽带原子序号，读写索引按 64 字节隔离，提供 `getSize()` 与支持刷新屏障的单调 `getWritePosition()`。
- **`SPSCQueue<DataT>`**：2 的幂单生产者单消费者无锁环，将不变的 `buffer_`/`mask_` 置于首条缓存行并隔离 `alignas(64)` 的 `wIdx_` 与 `rIdx_`（`sizeof == 3 * kCacheLineSize`），使用 `std::launder` 保护对齐原始存储，支持移动出队（兼容仅可移动类型）并提供 `getSize()`。
- **顺序锁 `utils/seqlock`**：`seqlockWrite()`、`seqlockReadSequential()` 与 `seqlockReadLatest()`，通过 `std::atomic_ref` 复制内联数据，单次读取最多重试 16 次。

### 共享内存池（`utils/mempool`）与报文缓冲（`utils/packet_buffer`）

- **`MemPool`**：将 64 字节对齐区域依次划分为 `PoolHeader`、`FreeAllocRing`（轮转起点 `idx`）、`SlotMetaTable`（每槽 64 字节：48 位 `generation` + 64 位 `owners` 位图）与 `SlotData`。提供 24 字节 `WriteHandle`（`getData()`、`getCapacity()`、`getSlot()`、`getGeneration()`、`as<T>()`）与 32 字节 `ReadHandle`（`getData()`、`getSize()`、`getOffset()`、`getSlot()`、`getGeneration()`、`getPoolSlotCount()`、`as<T>()`）。池元信息读取：`getSlotCount()`、`getSlotSize()`、`getSlotStride()`、`getTotalSize()`、`getAlignedSlotStride()`。
- **`PacketBuffer`**：三条 64 字节缓存行组成 `ControlBlock`（配置、`head`、`dropped`），紧接 `MemPool` 与尾部 `ring_seq_` / `ring_desc_` 数组（`descDataOffset()` 确保在 `slot_count < 8` 时 `ring_desc_` 仍按 `kCacheLineSize` 边界对齐）。提供 `tryReserve()`、`commit()`、`discard()`、`tryAcquire()`、`getHistoryCapacity()`、`getDroppedCount()`、`getPosition()`、`getSlotSize()`、`getSlotCount()`、`getSlotStride()` 与 `getRegionSize()`。

### 异步日志（`utils/logger`）

![miniAWARCH 双队列异步日志流水线](../assets/diagrams/utils-logger-pipeline.zh_CN.svg)

- 定长内联 `LogEvent`（单调与墙上微秒时间戳、缓存 PID/TID、源码位置、序号、内联 `host_`/`tag_`/`msg_`、`isTruncated()`）。
- 按需分配 `async_state_`（`Option::async == false` 时跳过队列分配）、`sizeof(Logger) <= 512`、`config_slot_t::data` / `async_state_t::running` / `appender_list_mtx_` 按 64 字节缓存行隔离、`work_seq`/`flush_seq` 采用 `Acquire-Release` 唤醒同步（`active_config_slot_`/`readers` 保留 Dekker `seq_cst` 语义，且 `flush()` 先读取 `flush_seq` 再检查 `worker_active`）、严格遵守 `lifecycle_mtx -> appender_call_mtx_ -> appender_list_mtx_` 锁序防止 `drainBatch()` 期间移除输出端引发悬空访问、经 `pthread_atfork` 子进程 `fork_epoch` 与 `invalidateIfForked()`（基于原子 `owner_fork_epoch` 与 `worker_joinable`）刷新缓存 PID/TID，拒绝子进程重启继承异步日志（`start()` 抛出 `std::runtime_error`）并防止 `fork()` 后 `flush()`/`stop()` 挂起、按页对齐的 `worker_stack_size`（默认 `kDefaultWorkerStackSize = 256 KiB`、`getMinWorkerStackSize()`）、`getStats()` 返回 `Logger::Stats`、无锁双缓冲运行期过滤、线程局部重入防死锁守卫、`ConsoleAppender`（`setColorEnabled()`）、按体积轮转 `FileAppender`、非阻塞 POSIX `TCPAppender`（`Option`、`TCPLogFormat::JSONLine` / `PlainText`、预解析多地址连接、有界超时、限频重连与 `getDroppedCount()` / `getWriteErrors()` / `getReconnectCount()` / `isConnected()`）、`hexdump()` 与 `AssertHook`。

### 经校验实时参数快照（`utils/param`）

头文件：[param.hpp](../../include/miniawarch/utils/param.hpp) 与 [param_impl.hpp](../../include/miniawarch/impl/utils/param_impl.hpp)，重导出为 `mar::Param` 与 `mar::ParamValueCpt`。

- `ParamValueCpt<T>`：约束无修饰、非数组、可平凡复制且标准布局的参数结构体。
- `Param<T>`（`using ValueType = T;`、`using Ptr = std::unique_ptr<Param<T>>;`、`using Validator = std::function<bool(const T&)>;`，不可复制、不可移动）：
  - 构造：`Param(initial, validator)` 与 `Param::fromYAML(config, parser, validator)`，当校验器拒绝初始值时抛出 `std::invalid_argument`。
  - 无锁读取（`noexcept`）：`getVersion()`、`getRejectedCount()`、`read()`、`read(out_version)`、`readIfChanged(last_version, out)`（`requires std::is_copy_assignable_v<T>`）与 `tryReadIfChanged(last_version)`。
  - 冷路径串行更新：`tryUpdate(candidate)`、`tryUpdate(mutator)` 与 `tryReloadFromYAML(config, parser)`，校验失败时递增 `rejected_count_` 且不修改当前生效槽位。

### YAML 配置（`utils/yaml_parser`）

![miniAWARCH YAML 配置流水线](../assets/diagrams/utils-yaml-pipeline.zh_CN.svg)

- `YAMLConfig`：`fromFile()`、`fromString()`、`getRoot()`、`getFilePath()`、`getKeys()`、`has()`、`isNull()`、`empty()`、强类型 `get<T>()` / `set<T>()`（标量、`.inf`/`-.inf`/`.nan`、`std::string`、`std::vector<T>`、`std::array<T, N>`、`std::optional<T>`、`std::nullopt_t`）、`erase()`、`clear()`、`save()` 与 `toString()`。

### URDF 1.0 解析器（`utils/urdf_parser`）

头文件：[urdf_parser.hpp](../../include/miniawarch/utils/urdf_parser.hpp) 与 [urdf_parser_impl.hpp](../../include/miniawarch/impl/utils/urdf_parser_impl.hpp)。

- **模型与数据结构（`mar::utils::urdf`，别名为 `mar::urdf`）**：`ParseError`、`Version`、`Vector3`、`Rotation`（`x, y, z, w`，带万向锁处理的 `getRPY()`/`setFromRPY()`、`getInverse()` 与四元数/向量乘法）、`Pose`、`Color`、`Twist`、`Geometry`（`Sphere`、`Box`、`Cylinder`、`Mesh`）、`Material`、`Inertial`、`Visual`、`Collision`、`JointDynamics`、`JointLimits`、`JointSafety`、`JointCalibration`、`JointMimic`、`Joint`（`Revolute`、`Continuous`、`Prismatic`、`Floating`、`Planar`、`Fixed`）、`Link`、`Model`（`fromString()`、`fromFile()`、`getName()`、`getFilePath()`、`getRoot()`、`getLink()`、`getLinks()`、`getJoint()`、`getJoints()`、`getMaterial()`、`getMaterials()`、`initTree()`、`initRoot()`、`clear()`）、`VisualSensor`（`Camera`、`Ray`）、`Sensor`、`Time`、`JointState` 与 `ModelState`。
- **独立辅助解析**：`parsePose()`、`parseTwist()`、`parseSensor()`、`parseModelState()`（解析失败经 `Logger*` 记录错误并保持输出对象不变），以及经典区域设置 `parseDouble()`。

### URDF 到 TF 桥接（`utils/urdf_tf` 与 `tools/urdf_tf_gen.cpp`）

头文件：[urdf_tf.hpp](../../include/miniawarch/utils/urdf_tf.hpp) 与 [urdf_tf_impl.hpp](../../include/miniawarch/impl/utils/urdf_tf_impl.hpp)；构建期生成工具：[urdf_tf_gen.cpp](../../tools/urdf_tf_gen.cpp) 及 XMake 规则 [urdf_tf.lua](../../xmake/rules/urdf_tf.lua)。

- **构建期拓扑生成（`urdf_tf_gen` / `miniawarch.urdf_tf`）**：复用 `urdf_parser.hpp` 解析 `.urdf` 文件，生成包含 CRTP `Link` 标签类型（带 `kName`）、`mar::tf::Joint<ChildT>` 特化（`fixed` 映射为 `FixedJoint`，`continuous`/`revolute`/`prismatic` 映射为 `DynamicJoint`）以及 `RootLink`、`StaticTree`、`StaticTf`、`DynamicTree`、`DynamicTf` 别名的精简头文件。非法转轴、非法限位、不支持的关节类型（`floating`/`planar`）与标识符冲突均在构建期立即报错。
- **运行期数值加载与关节运动学（`mar::urdf` 与 `mar::tf`）**：`makeStaticTreeFromURDF<ChildTs...>(model)` 与 `StaticTransform::fromURDF()` 从运行期 `mar::urdf::Model` 校验并填充全部固定外参，修改标定数值时免重编译即可生效。`JointKinematics<ScalarT>` 将校验后的初始位姿、单位化转轴、关节类型与限位保存为可平凡复制 POD，支持在实时循环中零堆分配调用 `evaluate(position)` 与 `isWithinLimits(position)`，并提供单次求值接口 `computeJointTransform()`。

### 硬件加速 CRC（`utils/crc`）

- 覆盖 8/16/32 位宽（`CRCWidthCpt`）的 `CRC<WidthT, Poly, Init, RefIn, RefOut, XorOut>`：内置 `CRC8`、`CRC8Maxim`、`CRC16CCITT`、`CRC16Modbus`、`CRC32`、`CRC32C`；x86_64 AVX-512 `VPCLMULQDQ`（采用 `_mm512_zextsi128_si512` 显式零扩展初始状态）/`PCLMULQDQ`/`SSE4.2` 与 AArch64 ARMv8 `+crc` 运行期自动分派；编译期 `constexpr` `Slicing-by-8` 软件路径；`compute()`、流式 `init()`/`update()`/`finalize()` 及 `combine()`（`crc32Combine()`、`crc32cCombine()`）。

### 坐标变换（`utils/tf_traits`）

头文件：[tf_traits.hpp](../../include/miniawarch/utils/tf_traits.hpp) 与 [tf_traits_impl.hpp](../../include/miniawarch/impl/utils/tf_traits_impl.hpp)。以下符号均直接定义在 `mar::tf` 命名空间下。

- **基础原语**：`ScalarCpt`（`float`、`double`）、`Translation<Scalar>`（`24 B` / `12 B`）、Hamilton `Rotation<Scalar>`（`32 B` / `16 B`，提供 `norm()`、防溢出 `normalized()`、`inverse()`、`rotate()`、`operator*`、`fromEigen()`、`fromSO3()`、`toEigen()`、`toSO3()`）、`Transform<Scalar>`（`56 B` / `28 B`，提供 `normalized()`、`inverse()`、`operator*`、`fromSE3()`、`fromIsometry()`、`toSE3()`、`toSO3()`、`toIsometry()`）与无隐式填充的 `StampedTransform<Scalar>`（`double` 占 `64 B`，`float` 含显式 `reserved` 字段占 `40 B`），全部通过 `static_assert` 锁定 `std::is_trivially_copyable_v`、`std::is_standard_layout_v` 与精确字节尺寸。
- **坐标系与强类型位姿**：根节点标记 `NullLink` 与 CRTP `Link<LinkT, ScalarT>`，内嵌携带所属坐标系类型的 `Pose`，受 `LinkCpt` 与 `PoseCpt` 约束。
- **关节边定义**：`JointType`（`Fixed`、`Dynamic`）、`BaseJoint<ParentT, ChildT, Type>`（通过 `requires(kIsDynamic)` 在编译期裁剪写接口）、`FixedJoint<ParentT, ChildT>`、`DynamicJoint<ParentT, ChildT>`、默认 `Parent = NullLink` 的主模板 `Joint<ChildT>`，以及 `RootLinkCpt`、`ChildLinkCpt`、`JointEdgeCpt`、`FixedJointCpt`、`DynamicJointCpt`、`WritableJointCpt`、`StatefulJointCpt`、`TrackableJointCpt`。
- **坐标变换树、子树视图与组合操作**：基于 `details::contiguous_pack_t` 存储的 `TransformTree<ChildTs...>`（暴露 `kJointCount`、`kIsContiguousPOD`、`kContainsJoint`、`kJointIndex`、`getRawData()`、`getRawByteSize()`、`getJoint()`、`getTransform()`、`getSE3()`、`getTranslation()`、`getRotation()`、`setTransform()`、`setState()`、`forEach()`、`forEachModified()`、`clearModified()`、`lookupSE3()`、`lookupTransform()`、`cast()` 与 `asView<SubTreeT>()`）、非持有视图 `TransformTreeView<SourceTreeT, SubTreeT>`，以及受 `ConnectedLinksCpt`、`TransformTreeCpt`、`TreeSubsetCpt`、`TreesContainUniqueEdgeCpt`、`TreesContainPathCpt` 约束的多树自由函数 `getTransform()`、`getSE3()`、`lookupSE3()`、`lookupTransform()` 与 `cast()`。

## 验证方案

由 [test_align.cpp](../../test/test_align.cpp)、[test_mempool.cpp](../../test/test_mempool.cpp)、[test_packet_buffer.cpp](../../test/test_packet_buffer.cpp)、[test_param.cpp](../../test/test_param.cpp)、[test_logger.cpp](../../test/test_logger.cpp)、[test_yaml_parser.cpp](../../test/test_yaml_parser.cpp)、[test_urdf_parser.cpp](../../test/test_urdf_parser.cpp)、[test_urdf_tf.cpp](../../test/test_urdf_tf.cpp)、[test_crc.cpp](../../test/test_crc.cpp) 与 [test_tf_traits.cpp](../../test/test_tf_traits.cpp) 覆盖：

- 对齐与溢出边界、`SPSCQueue` 三缓存行 `static_assert` 布局与仅可移动 `pop()`、队列并发、48 位代次防 ABA 与零泄漏多线程内存池压力测试。
- `Param<T>` 编译期 `ParamValueCpt` 与 `noexcept` 特征、无默认构造函数 POD 读写、校验器接受/拒绝与 `getRejectedCount()`、`fromYAML()` / `tryReloadFromYAML()`、`readIfChanged()` / `tryReadIfChanged()`、原地修改器更新及多写多读无撕裂单调版本压测。
- `PacketBuffer` 缓存行布局、小深度（`slot_count < 8`）`ring_desc_` 64 字节对齐、控制块元数据校验、并发覆写重试与丢弃计数。
- 日志编译期裁剪、关键队列隔离、`sizeof(Logger) <= 512`、同步模式零队列分配、`pthread_getattr_np` 线程内存核验、重入防死锁守卫、文件轮转以及回环 `TCPAppender`（`JSONLine` NDJSON 转义、`PlainText`、离线丢弃统计、服务端延迟启动与自动重连、异步并发压测）。
- YAML 1.2 锚点别名展开、`VALNIL` 覆写清除、自动内存区整理、原子 `save()` 与多线程 `const` 无锁并发只读。
- URDF 1.0 版本号与经典区域设置去空白数值校验、`Rotation` 万向锁 RPY 往返与非有限/次正规数防护、`Model::fromString()`/`fromFile()` 完整连杆/关节/材质/几何/惯性/联动解析、重复内联材质复用与冲突拦截、弱引用父连杆释放、畸形 XML/重复名称/未定义引用/自联动与循环联动/环路连杆拓扑快速失败、`parseSensor()`/`parseModelState()`、`Logger` `"urdf"` 标签路由与 `nullptr` 静默以及多线程 `const Model` 并发只读。
- URDF 到 TF 代码生成（经 `miniawarch.urdf_tf` 调用 `urdf_tf_gen`）、`makeStaticTreeFromURDF()` 与 `StaticTransform::fromURDF()`、拓扑不变时的运行期外参热更新、斜轴 `Continuous`/`Revolute` 与 `Prismatic` 运动学与 `Eigen::Isometry3d` 精度比对、`float`/`double` 精度一致性、限位校验、`packTransformBatch()` 打包往返，以及拓扑失配、零转轴、反向限位、非有限坐标和不支持关节类型的快速失败拦截。
- 全长度与非对齐偏移下的 CRC 多后端逐字节交叉核对、`constexpr` 标准向量、非对称反射与 `combine()`。
- `Translation`、`Rotation`、`Transform`、`StampedTransform`、`Joint` 与 `TransformTree` 的连续内存 POD 布局及 `RawPODMessageCpt` 验证；直接存入 `Blackboard` 槽位往返；编译期 `LCAT` 与空参数包概念约束；POD 四元数向量旋转/求逆/乘法与防溢出 `Rotation::normalized()`；`manif::SE3` 与 `Eigen::Isometry` 双向往返；强类型 `Pose` `cast()`；`float`/`double` 混合精度提升；`TransformTreeView` 子树视图；状态与脏标记关节；调试模式单位四元数断言；以及在 `EIGEN_RUNTIME_NO_MALLOC` 下启用 `Eigen::internal::set_is_malloc_allowed(false)` 的零堆分配核验。
