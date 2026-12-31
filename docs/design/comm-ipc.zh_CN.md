# 共享内存 IPC 设计文档（`miniawarch-comm-ipc`）

[English](comm-ipc.md) | 简体中文 | [设计文档总览](README.zh_CN.md)

## 术语表

| 术语                        | 含义                                                                                                                                                                                                               |
| --------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| **SMP 与弱内存序**          | 多核心共享同一片主存的架构（SMP）。ARM64 等弱内存序处理器允许核心与编译器重排访存顺序，跨核心共享数据必须通过原子内存序建立可见顺序。                                                                              |
| **缓存行与伪共享**          | 处理器缓存与主存交换数据的最小单位（通常为 64 字节）。多个核心高频改写同一缓存行内的不同变量，会反复使对方缓存失效，形成伪共享。                                                                                   |
| **顺序锁（Seqlock）**       | 单写多读的无锁同步机制。写者写入前将版本号置为奇数、写完置为偶数；读者前后核对版本号一致且为偶数，以此确认读取期间没有发生并发覆写。                                                                               |
| **话题（Topic）与通道模式** | 按层级命名（如 `imu`、`robot/sensors/imu`）的单写多读共享内存通道。框架在编译期按消息形态自动分派到 `Inline`（不超过 64 字节小定长 POD）、`RawPool`（大定长或变长 POD）或 `SerializedPool`（FlatBuffers 非 POD）。 |
| **借出与借用句柄**          | `WriteHandle` 与 `ReadHandle`，进程本地、仅可移动的 RAII 句柄。负责把共享槽位编号换算为当前进程合法的虚拟地址，离开作用域时自动归还所有权。                                                                        |
| **OFD 字节锁**              | 绑定到单个打开文件描述的 Linux 字节范围锁。进程被 `SIGKILL` 强制终止时由内核立刻释放，用于判定对端存活与回收残留槽位。                                                                                             |
| **会话（`session_t`）**     | 订阅者内部带引用计数的映射封装。发布者重启切换新共享内存段后，已借出的旧 `ReadHandle` 依靠旧 `session_t` 继续安全访问旧数据，直到最后一个旧句柄释放。                                                              |
| **黑板（`Blackboard`）**    | 按名称隔离的共享内存键值段，面向参数、运行状态与坐标变换（TF）等按名随机读取最新值的场景，支持无锁读取、单调时钟有效期、单槽多写隔离与父子层级别名。                                                               |
| **本地 IPC 服务（`ServiceServer` / `ServiceClient`）** | 绑定至 Linux 抽象命名空间 `AF_UNIX` `SOCK_SEQPACKET` 地址（`\0aw_svc_<encoded>`）的无中心代理进程请求应答端点，支持 POD 与 FlatBuffers 载荷、编译期契约校验、单描述符等待集集成与内核级崩溃回收。 |

## 概览与问题背景

机器人运行在多核心 ARM64 Linux 板卡上时，进程之间主要交换三类数据：一类是持续到达的数据流（如 IMU 采样、相机图像、激光点云与执行器指令），一类是按名字随时读取最新值的共享状态（如 PID 增益、运行模式标志与坐标变换 TF），另一类是控制面的请求应答调用（如生命周期切换、传感器标定触发与结构化诊断查询）。如果把高频数据流与共享状态交给内核套接字，数据会在用户态与内核态之间反复拷贝；如果引入中心代理进程或跨进程互斥锁，又会抬高尾延迟并在进程异常终止后留下难以清理的锁状态。

`miniawarch-comm-ipc` 基于 [osal/shm](osal.zh_CN.md#共享内存osalshm)、[utils/seqlock](utils.zh_CN.md#内存对齐无锁队列与顺序锁utilsseqlock) 与 [utils/mempool + utils/packet_buffer](utils.zh_CN.md#共享内存池utilsmempool与报文缓冲utilspacket_buffer)，提供无中心代理进程的本地通信层。数据流通过统一的 `Publisher<MsgT>` 与 `Subscriber<MsgT>` 收发，编译期按消息体积与内存布局自动进入内联环、零拷贝内存池或 FlatBuffers 序列化池，并与 `miniawarch-comm-web` 共用同一份线格式，让板端外发跳过二次转码；随机最新值由层级共享内存 `Blackboard` 承载，并在其上构建跨进程静态与动态坐标变换（`comm/tf`）；控制面请求应答通过 `ServiceServer` 与 `ServiceClient`（`comm/ipc/service`）经由 Linux 抽象命名空间 `AF_UNIX` `SOCK_SEQPACKET` 套接字完成，零后台线程且以单个描述符接入等待集。

框架接管共享内存映射、无锁读写、崩溃槽位回收、重连会话与游标遗漏统计；业务侧按峰值频率和内存预算决定缓冲深度，按控制需求处理丢帧，并将重连、清理和探活安排在实时循环之外。

## 设计思考

### 设计思考（零）：弱内存序模型下的 SMP 通信设计思路

在 x86 开发机上压测稳定的无锁共享内存代码，放到 Jetson、树莓派这类多核心 ARM64 板卡上运行，常常会偶发载荷读串、状态读旧甚至难以复现的异常。在设计具体的话题通道与黑板结构之前，必须先把编译器优化、多核心弱内存序硬件与操作系统边界想透，这四个判断决定了整套通信架构的形态：

1. **编译器与硬件都会乱序：x86 的直觉在 ARM64 上靠不住**

   - **是什么**：代码的书写顺序不等于最终的访存顺序。编译器开启 `-O2` / `-O3` 优化时，只要单线程结果不变，就可能调换相邻读写指令；在多核心共享内存（SMP）处理器里，各核心除了多级私有缓存和乱序执行流水线外，为了避免写未命中或等待失效确认时干等，还在 MESI 缓存一致性之外引入了 **Store Buffer（写缓冲）** 与 **Invalidate Queue（失效队列）**（原理参考[《Memory Barrier 原理科普》](https://zhuanlan.zhihu.com/p/94421667)），让“本核心已写完、其他核心仍读旧”成为常态。**x86 硬件替软件保证了大部分读写顺序，也就是强内存序模型（TSO），但 ARM64 采用弱内存序模型，处理器执行单元和编译器都可以重排前后没有依赖的读写指令。**
   - **为什么这样考虑**：**弱内存序模型下，单凭代码书写的先后顺序，无法保证“先写完消息、再更新标志位”在另一个核心上按同样顺序被看到**：读取端很可能先看到更新后的标志位，读到的却是旧数据。C++ 内存序约束的是**单线程内部**的访存重排边界，再通过跨线程配对建立 `synchronizes-with` 与 `happens-before` 可见性（概念梳理参考[《聊聊 内存模型与内存序》](https://www.cnblogs.com/gaoxingnjiagoutansuo/p/16383137.html)）。在 `Relax`（仅保原子性、适合纯计数）、`Acquire-Release`（写前不后移、读后不前移，配对建立跨核心可见性）与 `Sequential consistency`（全局严格顺序、代价最高）三档模型中，整套通信把所有跨核心交接严格建立在 `Acquire-Release` 配对上：写入端写完有效载荷再 `release` 发布状态或版本号，读取端先 `acquire` 获取状态或版本号再读数据，既摆脱对 x86 强内存序的隐性依赖，也避开互斥锁的内核态切换开销与全系统内存屏障对吞吐的拖累。
2. **无锁并发下，读取端必然会撞上正在改写的内存**

   - **是什么**：高频实时链路要求读取端不能阻塞写入端，这意味着读取端在搬运数据时，写入端随时可能覆盖同一块区域。即使读取端事后发现版本号变了并丢弃本次结果，**在现代 C++ 并发模型和弱内存序硬件上，未经约束的普通内存读取仍可能被编译器误优化，或被处理器重排到版本号核对之外。**
   - **为什么这样考虑**：要做到无锁且绝不读出拼凑的半截数据，一方面必须把共享载荷的读写和版本号核对严格约束在成对的内存序屏障之内（写入端在标记开始写入后立起写屏障，读取端在拷贝完载荷与二次校验版本号之间立起读屏障）；另一方面必须正视拷贝时长与并发冲突的概率：几十字节的小消息可以在原地靠版本号快速重读，几兆字节的图像则会把写入窗口拉得很长，必须把“大块载荷存储”与“轻量索引发布”拆开。这个取舍直接决定了后面以 64 字节为界划分通道的方案。
3. **多核心高频通信里，缓存一致性争用比算力本身更伤延迟**

   - **是什么**：**SMP 芯片按 64 字节一条缓存行同步数据。**只要两个高频访问的变量落在同一条缓存行里，一个核心改写就会把其他核心的整条缓存副本打失效，导致缓存行在核心间反复迁移（伪共享）。此外，高频轮询中每多访问一条无关元数据缓存行、每多读一次系统时钟，在弱内存序硬件上都会叠加可观的同步与停顿开销。
   - **为什么这样考虑**：排布共享内存布局时，需要按“写入频率、读写角色和可变性”划分边界：高频原子写热点各自独占缓存行，创建后不变的元信息与写热点物理隔离，让所有读取核心长期稳定命中本地只读缓存；针对高频轮询但极少变化的状态，优先通过单次版本号加载判断是否变更，同时跳过永不过期数据的时钟查询，把热路径触碰的缓存行和同步指令压到最少。
4. **共享内存管不了进程突然终止，冷热路径必须一刀切**

   - **是什么**：共享内存本质上只是多进程共同映射的一段物理 RAM。如果进程占着写权或槽位时被 `SIGKILL` 强制终止，析构函数没有机会执行，内存里的状态会永远停在终止前一刻。**反过来，如果在每次收发时都通过操作系统内核检查对端是否存活，频繁的系统调用和内核路径查找会直接破坏实时周期与延迟抖动。**
   - **为什么这样考虑**：通信层从设计起点就把两类职责彻底分开。高频数据收发作为热路径，全程留在纯用户态映射内存中运行，零系统调用、零互斥锁、零堆内存分配；所有涉及进程生死判定、异常槽位回收、共享内存重建和连接探活的工作作为冷路径，交由 Linux 内核机制托管，统一安排在初始化、退出或低频维护周期里执行。

### 设计思考（一）：定长 POD 的双通道、共享货架与本地视图

通信模块承载着最严格的实时约束。最初设计 `comm/ipc` 时，只面向传感器采样、执行器指令与相机图像这类定长 POD 消息，参考了 Intel DPDK `mbuf` 内存池与共享内存传递坐标的思路，先确立了整套通信框架的四个基础边界：

1. **三层底层角色分工：`SHM`、`MemPool` 与 `PacketBuffer`**

   - **`osal::SHM`（原始共享字节区）**：向 Linux 申请一段无结构连续物理内存（`/dev/shm`），多个进程各自调用 `mmap(MAP_SHARED)` 建立页表映射。普通读写请求直接经由处理器 MMU 与页表命中同一组物理 RAM 内存页，全程在用户态完成，无需经过内核态缓冲区二次拷贝。
   - **`utils::MemPool`（共享货架）**：把无结构字节区规范为固定数量、按 64 字节边界对齐的定长槽位区 `SlotData`，并配齐每个槽位的状态表 `SlotMetaTable`，统一记录槽位代次 `generation` 与使用状态。
   - **`utils::PacketBuffer`（到货公告栏）**：架在内存池之上，通过顺序锁向外公布 24 字节纯整数描述符，告知所有订阅进程当前可用帧位于哪个槽位、属于哪个代次以及有效字节长度。
2. **为什么以 64 字节为界划分编译期双通道**

   - 处理器在主存与核心私有缓存之间搬运数据的最小单位是一条 64 字节缓存行；不同核心高频修改同一缓存行内的独立变量会反复使对方缓存失效（伪共享）。因此通信层既要求高频原子字段按 `alignas(64)` 独占缓存行，也直接以 64 字节作为编译期双通道分界线：
     - **不超过 64 字节的小定长 POD（`ChannelMode::Inline`）**：以 800 Hz、每帧 40 字节的 `Imu` 为例，单帧刚好落入一条缓存行，直接在 `/dev/shm` 的内联顺序锁环形数组（默认 64 槽，覆盖 80 毫秒）中通过 `std::atomic_ref` 完成原子读写。如果将这类小消息放入 `MemPool` + `PacketBuffer`，每 1.25 毫秒都要执行槽位分配、代次更新、状态表修改与描述符发布，多个高频订阅者还会聚集在最新槽位的同一条元数据缓存行上互相触发缓存失效，单槽占用体积增加，默认 8 槽容错窗口也会缩窄至 8.75 毫秒。
     - **超过 64 字节的大定长 POD（`ChannelMode::RawPool`）**：以 2 MB 相机图像为例，如果允许退回内联顺序锁环，每帧整块拷贝会显著拉长顺序锁写入区间，导致订阅者反复校验失败并丢帧。因此编译期按 `sizeof(MsgT) > 64` 严格分流，取消大载荷降级内联路径，非法 `depth`（非 2 的幂或小于 2）在构造函数入口立即抛出 `std::invalid_argument`。
3. **共享物理内存、进程本地视图与进程私有句柄的边界**

   - **载荷在 `/dev/shm` 物理内存中始终只有一份**：对于 8 个槽位、每帧 2 MB 的图像话题，即使同时连接 10 个订阅进程，物理内存中也只占用 1 份 16 MB 载荷。
   - **各进程中的 `Publisher` / `Subscriber`、`PacketBuffer` 与 `MemPool` 都是轻量本地视图**：Linux 开启地址空间布局随机化（ASLR）后，同一段 `/dev/shm` 映射到进程 A 的虚拟基址可能是 `0x7f1a0000`，映射到进程 B 可能是 `0x7f820000`。每个进程必须在私有内存中保存几十至两百字节的指针视图对象（类似 `std::span`），才能将槽位编号换算为当前进程合法的虚拟地址。
   - **跨进程只交换 24 字节整数描述符，`WriteHandle` 与 `ReadHandle` 属于进程私有句柄**：裸指针与句柄对象本身无法跨进程传递。参照 ROS 2 `rclcpp::LoanedMessage` 的所有权转移语义，发布者调用 `tryLoan()` 获取本进程构造的可写 `WriteHandle`，原地写入物理槽位后通过 `publish(std::move(handle))` 移交所有权（未移交的句柄析构时自动归还槽位）；订阅者读取整数描述符后，由本进程 `MemPool` 视图按自身映射基址重建只读 `ReadHandle`，离开作用域自动释放。将可写与只读句柄拆为两个独立类型，可在编译期阻断订阅者误写共享内存。
4. **共享内存介质选择、模块拆分与 CRTP 静态基类**

   - `memfd_create(2)` 具备进程退出自动回收与尺寸封存优势，但内核不建立全局名称表，独立进程之间必须引入中心代理进程或额外的 `AF_UNIX` + `SCM_RIGHTS` 监听线程传递文件描述符。为了保持无中心代理进程与零额外后台线程，`SHMType::Normal` 继续采用 `shm_open()` 搭配 `SHMOpenMode` 三元打开模式（`CreateExclusive`、`CreateOrRecover`、`OpenExisting`）与发布者独占 `flock` 实现异常退出后自动清理重建（订阅者不持有 `flock`，避免阻断发布者重启恢复）；`SHMType::Anonymous` 采用 `memfd_create()` 加尺寸封存服务父子进程共享；`SHMType::Persistent` 依托磁盘文件持久化。
   - 线格式契约与 `<namespace>/<topic>` 编码拆分至 [layout.hpp](../../include/miniawarch/comm/layout.hpp)，通用 `PacketBuffer` 放在 [packet_buffer.hpp](../../include/miniawarch/utils/packet_buffer.hpp)，发布者与订阅者建立 CRTP 静态基类 `BasePublisher` 与 `BaseSubscriber`，在零虚函数表开销下支撑本地 IPC、实时通道与未来远程桥接复用，并在编译期按通道类型裁剪不适用接口。

### 设计思考（二）：从定长 POD 到变长 POD、非 POD 与编译期特征生成

定长 POD 双通道定型之后，把场景往感知、规划方向延伸，马上遇到两个绕不开的现实问题：一是实际数据经常是变长的（例如点云点数或图像特征点数逐帧变化），二是很多上层算法直接使用 `pcl::PointCloud` 这类包含 `std::vector`、`std::string` 的非 POD 对象，不可能要求所有业务代码全部改为定长数组。

把这两类需求拆开来看，各自的数据路径其实很清楚：

- **变长 POD 大消息**：底层沿用固定步长 `MemPool`。创建内存池时按单帧上限 `capacity` 划分槽位，发布者在槽位里先写入定长头，再紧跟着写入连续元素字节，提交时在描述符中记录从槽位起点算起的实际有效字节数 `size`。订阅者获取 `ReadHandle` 后直接按这段长度原地读取，全程不需要序列化。
- **非 POD 消息**：对象内部持有发布进程的私有堆指针，跨进程地址空间无法直接读取。写入共享内存前必须先做一次扁平化编码，读取端再按需原地视图读取或还原回 C++ 对象。

顺着这个思路，最初想给板内非 POD 搭配一个极速的纯 C++ 二进制序列化器（如 `zpp_bits`），编解码几乎可以接近内存带宽上限；也考虑过直接在 `MemPool` 上增加枚举区分通道类型。后来仔细核对发现，内存池在所有池模式下承担的工作完全相同，只是管理原始字节块和所有权状态，通道模式、序列化器标识与容量校验留在协议层的 `TopicHeader` 才合适，底层 `utils` 应该保持单纯。

真正需要权衡的地方，出现在把本机 IPC 和跨机 TCP（`zenoh-pico`）放在一起考量的时候。极致 IPC 看重零拷贝和最低延迟，跨机通信则要照顾主机端（Foxglove、PlotJuggler、`rqt` 等工具）的直接解码和易用性。如果板内非 POD 槽位里存放的是只有 C++ 能够解码的私有格式，等到需要向主机发送数据时，板上的桥接进程就得先反序列化重建对象，再重新编码成跨语言格式发往 TCP，主机端还要再解码一次。整个传输过程经历两次编码和两次解码，主机观测延时和板卡 CPU 开销都会明显升高。

中间还设想过“双句柄分发”的做法：数据写入共享内存后，如果存在 `zenoh_pub` 订阅，就直接给出两个 `ReadHandle`，一个给本地 IPC，一个给 Zenoh 外发，以为这样只多占用一个句柄的内存就能同时兼顾两边。按物理内存仔细核对后发现，这套办法只对两类载荷成立：一是定长 POD 或槽内连续布局的变长 POD（`MemPool` 本身带有原子所有权追踪，本地订阅者和 `zenoh_pub` 各自借出 `ReadHandle` 指向同一块物理内存，本地零拷贝读取，外发端单独编码一次）；二是本地 IPC 和 Zenoh 共用同一份跨进程与跨设备通用的线格式的非 POD 载荷。只要板内和外发采用两套不同的字节排布，就必须执行两次编码、占用两份槽位内存，这笔开销省不掉。

顺着这个结论继续思考，能够优化的方向只剩一条：在统一跨进程与跨设备线格式的前提下，直接选用更快的通用序列化器。为了拿到真实对比依据，在同一台机器环境（AMD Ryzen 9 7945HX、MSVC 14.50 `/O2` Release、预分配 512 KB 固定槽位、7 轮中位数）下实测了 `zpp_bits v4.7.7`、`flatbuffers v25.12.19`、`fast-cdr v2.4.0` 与 `protobuf-cpp 36.2` 在 40 字节 `Imu`、4 KB 嵌套 `PathPlan` 与 160 KB 变长 `PointCloud` 三类载荷下的往返耗时：

![miniAWARCH 序列化器往返耗时实测对比](../assets/diagrams/comm-serializer-benchmark.zh_CN.svg)

实测结果表明，在 4 KB 嵌套非 POD 载荷上，`FlatBuffers` 编码加零拷贝校验读取总耗时仅 `380.3 ns`（读取仅 `29.2 ns`），快于 `Fast-CDR`（`2337.6 ns`）与 `Protobuf`（原生生成对象 `2548.9 ns`，经 C++ 结构体转换 `3166.1 ns`）；在 160 KB 变长点云上，尾对齐原地写入加零拷贝读取总耗时 `2.65 µs`（单次读取 `18.9 ns`），同时原生对接 Foxglove 与 MCAP，板卡桥接进程不再产生二次转码。因此 [serializer.hpp](../../include/miniawarch/comm/serializer.hpp) 直接基于 `FlatBuffers`（`v25.12.19`）实现 `FixedSlotAllocator`、`SerializerTraits<MsgT>` 与 `Serializer<MsgT>`，并借助 24 字节 `PacketBuffer::Descriptor` 与 32 字节 `MemPool::ReadHandle` 在不增加句柄体积的前提下保存尾对齐 `(offset, size)` 切片。

通道与线格式确定后，实际使用 `.fbs` 消息时又遇到另一层工程问题：如何把通道分派与元信息维护前移到构建期和编译期，减少手写样板并规避调用方配置失误。如果每次发布或订阅变长 POD 都需要手工套用 `RawVariable<HeaderT>` 或补写 `is_raw_variable_v<HeaderT>`，每次新增非 POD 表都要手工特化 `SerializerTraits<FooT>`、重复填写 `file_identifier` 与 `force_align` 内存对齐要求，或者不小心把 `flatc` 生成的线格式只读视图类 `Foo` 误传进 `Publisher<Foo>`，业务代码与 `.fbs` Schema 定义之间就很容易出现脱节。

最初考虑过在 `.fbs` 的 `struct` 中直接加一个 `bool` 字段，期待由 `flatc` 生成头文件后让 C++ 编译器直接推导变长通道。顺着 `flatc --cpp` 的代码生成机制仔细核对后，会遇到两处明确限制：一方面，FlatBuffers 语法不允许为 `struct` 字段设置默认值，普通 `bool` 成员既无法在编译期按值求值，还会真实占用消息载荷字节；另一方面，标准 `flatc --cpp` 不会把自定义 `.fbs` 属性（如 `(raw_variable)`）、根表 `file_identifier` 以及嵌套表递归引入的 `force_align` 内存对齐要求导出为 C++ 编译期特征。

参考 ROS 2 `rosidl_generator_traits` 在构建期直接从 Schema 语法树生成配对特征头文件的思路，并结合编译期概念自动识别机制，最终在保持现有头文件边界清晰的前提下将整个流程拆分为两层协作：

- **构建期反射生成配对特征头文件**：[flatbuffers.lua](../../xmake/rules/flatbuffers.lua) 中的 `rule("miniawarch.flatbuffers")` 对每个 `.fbs` 同步运行 `flatc --cpp --gen-object-api --gen-name-strings` 与 `flatc -b --schema --bfbs-filenames`，并由纯头文件宿主机工具 [fbs_traits_gen.cpp](../../tools/fbs_traits_gen.cpp) 读取 `.bfbs` 二进制反射 Schema 自动生成 `*_traits.hpp`，统一输出 `is_raw_variable_v<T>`、`channel_mode_v<T>`、携带根表 `file_identifier` 与递归 `force_align` 的 `FlatBuffersTableMeta<FooT>` 以及交叉校验 `static_assert`；一旦在 `table` 上标注 `(raw_variable)` 或声明超过 64 字节的内存对齐，构建阶段即直接报错终止。
- **编译期统一读取与自动适配**：[layout.hpp](../../include/miniawarch/comm/layout.hpp) 提供 `consteval layout::getChannelMode<MsgT>()` 统一读取 `channel_mode_v<MsgT>`，并让 `TypeTag<MsgT>` 自动读取 `GetFullyQualifiedName()` 以保证跨编译器类型标识一致；[serializer.hpp](../../include/miniawarch/comm/serializer.hpp) 通过 `FlatBuffersNativeTableCpt<MsgT>` 偏特化自动适配所有生成的原生表对象（解包时先写入全新临时对象再移动赋值，兼顾默认字段重置与强异常安全），同时在 `TopicContract<MsgT>` 中拦截误传视图类 `Foo` 或矛盾通道特化。

### 设计思考（三）：从实验室跑通到真机长期运行

三类通道全部跑通后，如果把这套通信放进真机里长时间运行，会发生什么？设想一台正在工作的机器人：相机进程持续往一个 8 槽共享内存池里发布图像，感知、录包和监控进程各自连上来读取；同时，IMU 以 800 Hz 往内联通道发送采样。在所有进程按预期启动和退出的实验室环境里，早期原型可以平稳运行。把真机里常见的进程崩溃、重启和采样积压逐一放进去推演并用多进程实验验证，单条通信链路立刻暴露出三处底层缺陷（多路同步器层面的两处问题见[多通道同步器设计文档](comm-synchronizer.zh_CN.md#设计思考)）：

1. **订阅进程持有图像句柄期间被 `SIGKILL` 强制终止，共享内存池会怎样？**

   - 在早期原型里，`SlotMetaTable` 为每个槽位保存一个汇总引用计数 `ref`，另外维护一条无锁环形队列 `FreeSlotRing` 存放空闲槽位编号。假设发布者、进程 B 和进程 C 同时在使用 0 号槽位，该槽位的 `ref` 为 `3`；每当一个持有方销毁句柄，就把 `ref` 减 1，减到 `0` 再把槽位编号推回 `FreeSlotRing`。一旦进程 B 在持有 `ReadHandle` 期间被 `SIGKILL` 强制终止，它的析构函数根本来不及运行，它占用的那份引用就永远留在 `ref` 中。在默认 8 槽 `RawPool` 上连续启动 7 个订阅进程，各自借用不同帧后依次被 `SIGKILL` 强制终止，7 个槽位的 `ref` 全部停在 `1`，加上发布者本地保留的最新 1 帧，8 个槽位瞬间占满，发布者随后的 **1,000 次发布全部失败**（`getDroppedCount() == 1000`）。
   - 看到这个现象，很自然会想到让发布者检查哪个订阅进程退出了，把对应的 `ref` 减 1。顺着这个思路往下推，马上会撞上两道墙：第一，`ref = 3` 只记录了总数，无法分辨哪一份来自已终止的进程 B，强行扣减可能会把正在读取同一帧的进程 C 的引用减掉；第二，“把 `ref` 减到 `0`”和“把槽位编号推回 `FreeSlotRing`”分两步执行，进程恰好卡在两步之间被终止会让该槽位永久失踪，`FreeSlotRing` 入队做到一半崩溃还会阻塞后续所有槽位分配。
   - **最终方案（`MemPool` 与 `TopicHeader`）**：把“谁在占用”与“槽位是否空闲”合二为一。`MemPool` 取消汇总计数 `ref` 和 `FreeSlotRing`，把每个槽位的元数据拆成 8 字节代次 `generation` 与 8 字节所有权位图 `owners`：第 0 位固定属于发布者，第 1 至 62 位分别属于最多 62 个订阅者，第 63 位标记正在分配（发布者、进程 B 和进程 C 同时占用 0 号槽位时，`owners = 0b111 = 7`）。只要 `owners == 0`，该槽位自然空闲，仅保留一个 64 字节的 `FreeAllocRing` 保存轮询起点索引 `idx`。进程存活判定交给 Linux 内核：`TopicHeader` 在字节 `192..253` 划出 62 个锁坐标（配合 `active_sub` 掩码），每个订阅映射用独立打开的文件描述符加上 Linux 开放文件描述（OFD）锁（`F_OFD_SETLK`）。进程被 `SIGKILL` 终止时（哪怕还停留在僵尸态），内核立刻释放对应字节锁；存活的订阅进程即使被 `SIGSTOP` 挂起，这把锁依然归它持有。发布者在常规收发之外调用 `cleanupDeadSubscribers()`，取得已释放的字节锁后，只需一条原子 `fetch_and(~bit)` 就能幂等清零异常退出订阅者的占位。同一订阅进程内部可能同时借出同一槽位的多份 `ReadHandle`，因此在本地维护无锁原子数组 `local_handles_[slot]`（高 48 位代次、低 16 位计数），仅在本地计数从 `0` 变 `1` 时设置共享位、从 `1` 变 `0` 时清除共享位，全程不使用自旋锁。
2. **如果崩溃重启的是相机驱动（发布者），一直运行着的原订阅进程会发生什么？**

   - 在早期原型里，新启动的相机进程清理旧名称后，在 `/dev/shm` 下以相同话题名创建了全新的共享内存对象（在内核中对应新的 inode），并连续发出第 201、202、203 帧共 1,000 帧图像。此时新打开的监控程序可以收齐全部 1,000 帧，一直运行的原订阅者收到的却是 **0 / 1,000 帧**，因为它只在构造时打开过一次共享内存，此后一直停留在已解绑目录名的旧内核对象上。
   - 接着可能会想：发现旧发布者退出，直接解除旧映射并重新打开同名共享内存就行。再往前推一步就能看到风险：如果算法线程还持有重启前借出的第 103 帧 `ReadHandle` 正在计算，此刻直接解除旧映射，后续访问像素指针会立刻触发非法内存访问并导致进程崩溃。
   - **最终方案**：把“新帧去哪里读取”与“旧映射保留多久”分开管理。在 `osal::SHM` 中通过 `getID()` 记录 `(st_dev, st_ino)` 对象身份并借助 `isBackingReplaced()` 检测替换，在 `TopicHeader` 缓存行 2 加入 `topic_state`（正常退出时写入 `Closed`）并把字节 `191` 划作发布者 OFD 锁，让 `isSessionOk()` 准确识别发布者退出或对象已被替换。同时，`Subscriber` 将共享内存映射、`header`、`PacketBuffer` 与订阅者编号打包进带引用计数的 `session_t`，并向 `MemPool` 注册句柄获取与释放回调（`addRef()` 与 `releaseRef()`）。应用在维护周期调用 `tryReconnect()` 后，新的读取立即转向新对象；手里尚未释放的第 103 帧旧句柄依然持有旧 `session_t` 的引用，哪怕原 `Subscriber` 本身已经析构，旧像素数据仍然完整可读，直到最后一个旧句柄销毁后才解除旧映射。
3. **假设全程零崩溃，把 800 Hz 的 IMU 采样送给预积分或录包程序，是否就能一帧不漏地收齐？**

   - 实测中连续发布 10 帧 IMU，早期原型订阅者第一次读取直接拿到第 10 帧，再次读取返回空；上次读到序号 9、发布者接着提交 10 至 14 后，下一次读取直接跳到 14，且发布者 `getDroppedCount()` 始终为 `0`。原因在于早期 `PacketBuffer` 在 `ControlBlock` 缓存行 1 内仅存 1 组最新描述符，写入端本地只保留单个 `prev_` 句柄；`Inline` 通道的 `subscribe()` 也只跳转读取最新槽位。
   - **最终方案（`PacketBuffer`）**：为保持 `MemPool` 起始偏移恒定为 448 字节并满足 64 字节边界对齐，`ControlBlock` 缓存行 1 只保留递增发布进度 `head`，把长度为 `slot_count` 的 8 字节顺序号数组 `ring_seq_` 与 24 字节描述符数组 `ring_desc_` 放到 `MemPool` 末尾，记录最近 `depth` 帧历史坐标。写入端本地 `pos_` 保存下一帧将要写入的从 0 开始的帧号，本地 `handles_`（`handle_ring_t`）最多保留 `depth - 1` 帧；池槽位紧张时，发布者按先进先出顺序释放最旧历史句柄并调用 `pool_.tryAllocSlot(slot)` 直接复用，至少保留最新 1 帧。订阅者游标统一命名为 `next_pos_`，构造 `Subscriber` 时选择 `ReceivePolicy::Latest`（默认）或 `ReceivePolicy::Sequential`，并通过 `ReceiveInfo { sequence, missed, reconnected }`、`getMissedCount()` 与 `getHistoryCapacity()`（`Inline` 为 `depth`，池通道为 `depth - 1`）准确汇报跳过数量。当单进程本地句柄达到 `kMaxRefCount` 上限导致暂时借用失败时，通过 `pool_.isSlotInUse()` 确认该帧仍在池中后保持 `next_pos_` 不变等待重试。

| 演进维度               | 早期原型                                                    | 当前设计                                                                                                          |
| ---------------------- | ----------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------- |
| 槽位占用与空闲管理     | 汇总计数 `ref` + 无锁队列 `FreeSlotRing`                    | 64 位所有权位图 `owners` + 64 字节轮转起点 `FreeAllocRing` + 本地无锁 `local_handles_`                            |
| 进程存活检测与异常回收 | 依赖析构函数；`SIGKILL` 导致槽位永久占满                    | 发布者（字节 `191`）与 62 路订阅者（字节 `192..253`）Linux OFD 字节锁 + 幂等 `cleanupDeadSubscribers()`           |
| 订阅者重连与旧句柄     | 构造时单次映射，发布者重启后原订阅者收不到新帧              | `SharedObjectIdentity` + `topic_state` + 引用计数 `session_t` + 显式 `tryReconnect()`                             |
| 描述符与历史窗口       | `ControlBlock` CL1 仅存 1 组最新描述符 + 写入端单个 `prev_` | `ControlBlock` CL1 只存 `head` + 池末尾 `ring_seq_` / `ring_desc_` + 写入端弹性 `handles_`（最多 `depth - 1` 帧） |
| 订阅策略               | 仅读取最新帧                                                | 每个订阅者独立选择 `Latest` / `Sequential` + `ReceiveInfo::missed` + `getMissedCount()`                           |

### 设计思考（四）：面向共享状态、参数与坐标变换的层级共享内存黑板

发布订阅话题适合持续流动的传感器数据与执行器指令，但运行中的机器人还要在多个进程之间共享另一类状态：坐标变换（TF）、PID 增益、限幅阈值与任务模式标志。这类数据有四个共同特征：几十个小型强类型键、按需随机读取最新值、不需要历史帧队列、读取端远多于写入端。

把每个参数拆成独立的 `Publisher` / `Subscriber` 话题，会让 `/dev/shm` 映射、环形缓冲和文件描述符成倍膨胀；而把运行期热更新塞进 [yaml_parser.hpp](../../include/miniawarch/utils/yaml_parser.hpp) 会把磁盘 I/O 与文本解析带入 1 kHz 控制循环。将冷路径 YAML 解析与独立的共享内存键值段（`/dev/shm/aw_bb_<encoded_name>`，在 `layout::encodeTopicSHMName()` 前拼接 `"bb_"` 前缀与话题隔离）拆开后，结合 `BehaviorTree.CPP` 的层级作用域与 `eclipse-iceoryx/iceoryx2` 的共享内存黑板模型，[blackboard.hpp](../../include/miniawarch/comm/blackboard.hpp) 围绕四个具体问题确立了当前机制：

1. **为什么在创建期冻结键表并禁止运行期增删键或扩容？**

   - 第一直觉是像 `std::unordered_map` 一样允许随时增删键和动态扩容。顺着往下推会立刻撞上共享内存并发墙：运行期修改或迁移共享哈希表必须引入进程内表锁以及跨进程加锁或代次回收机制，直接破坏实时读取与写入路径的确定性。
   - **最终方案**：创建端构造 `Blackboard(name)`（或 `Blackboard(name, parent_name)`），通过 `add()` 重载依次登记全部 `LocalData` 键与 `ParentLink` 别名后调用 `create()`。`create()` 自动计算 6 个按 64 字节边界对齐的分区大小，取 `bucket_count = roundUpPow2(entry_count * 2)` 将负载因子压在 `0.5` 及以下，将全部初始值写入缓冲区 `0`，最后以 `memory_order_release` 发布 `AWBB` 魔数并立即释放临时暂存内存。开业后 `buckets[]`（普通 `std::uint32_t` 数组）、`entries[]` 与 `key_pool` 永久只读，彻底去除表锁。读取端无原子开销查表，经 `matchesEntryType<T>()` 核对冻结的 `type_id`（`layout::getTypeID<T>()`）、`sizeof(T)` 与 `alignof(T)`，再以 `std::bit_cast<T>` 还原对象（兼容无默认构造函数的 `RawPODMessageCpt<T>`）。
2. **写入端停止刷新或写中崩溃后，如何防止控制环读到过期、撕裂或断流数据？**

   - 位姿估计停摆或调参工具断开后，继续沿用过期增益会直接引发执行器异常动作；如果原地覆写单块缓冲区，写进程在复制中途被 `SIGKILL` 强制终止会让读取端失去可读快照。
   - **最终方案**：每个 `LocalData` 条目将只读元数据 `entry_t` 与独立 64 字节读写控制块 `ctrl_slot_t` 拆离，控制块内集中存放 `count`、`slot_seq[2]`、`timestamp_ns[2]`、`expiration_ns[2]` 与末字节 `63` 的单槽 OFD 写锁，`data_pool` 则为其分配两块按 64 字节边界对齐的缓冲区（`2 * slot_stride`）。每次 `set()` 总是写入空闲缓冲区 `(count & 1)`，更新时间戳与有效期并闭合偶数 `slot_seq`，最后一步递增并发布 `count + 1`，原子切换当前活跃缓冲区。即使写入端在 `count` 推进前被 `SIGKILL` 强制终止，`count` 仍指向完好的旧缓冲区，读取端持续获取完整旧快照。`readSlotWithMeta<T>()` 在单次 `slot_seq` 前后校验（`s1 == s2`）内完成载荷复制，并通过 `details::isExpiredTimestampLazy()` 惰性判定 `CLOCK_MONOTONIC` 过期状态（`Duration::max()` 与零有效期槽位跳过 `MonotonicTimePoint::now()`）；非模板接口 `isExpired(key)` 通过 `storage_t::isSlotExpired()` 检查同一组原子字段，`getCount(key)` 直接返回 `count` 且零载荷拷贝，`SlotHandle<T>` 在 `resolve()` 期缓存 `(slot_stride_, slot_index_)` 并提供 `readIfChanged(last_count)`，让高频轮询在参数未变时仅凭单次 `acquire` 加载短路返回。
3. **多进程、多线程并发写入时，如何实现零 `std::mutex` 与零热路径系统调用？**

   - 多个线程共用同一 `fd` 会使 Linux OFD 字节锁在同一进程内失效，而每次 `set()` 进出内核调用 `fcntl(F_OFD_SETLKW)` 会在单次覆写中消耗约 2 微秒。
   - **最终方案**：`Blackboard` 采用仅可移动设计，每个实例（以及父链中每一层 `scope_t`）独立持有自己的 `SHM` 文件描述符 `fd`。`create()` 仅持有 `header_t` 字节 `127` 的创建者存活锁，不提前占用任何槽位写锁，允许其他附着进程并行写入各自负责的键。每个 `storage_t` 本地保存长度为 `slot_count` 的 `owned_slots` 字节数组：实例**第一次**对某键调用 `set()` 时，先校验类型，再向 `ctrl_slots_offset + slot_index * 64 + 63` 调用一次非阻塞 `tryLockRange()`；若已被其他实例占用则立刻抛出 `std::system_error(EWOULDBLOCK)`，成功后置 `owned_slots[slot_index] = 1`。后续每次 `set()` 直接跳过 `fcntl`，在纯用户态完成双缓冲写入。需要主动移交写权时调用 `releaseWrite(key)`，对象析构或进程遭遇 `SIGKILL` 时由内核关闭 `fd` 自动释放全部写锁；接手的新写入端通过 `(old_seq & 1) ? old_seq + 2 : old_seq + 1` 自动跳过空闲缓冲区上的异常奇数周期。创建者存活由字节 `127` 与 `BBState::Active` / `BBState::Closed` 共同记录，由 `isSessionOk()` 沿父链核验。
4. **子模块如何隔离私有键并安全复用父黑板中的全局键？**

   - 机械臂、底盘等子模块需要本地私有键，同时希望把本地键 `"pid"` 透明映射到父黑板键 `"control/pid"`。如果在运行期动态改挂父链或别名，会与无锁查找路径产生竞争。
   - **最终方案**：`Blackboard(name, parent_name)` 在创建期把 `parent_name` 写入子段 `key_pool` 开头。通过 `add(local_key, parent_key)` 暂存不可变 `entry_type_t::ParentLink` 别名，调用 `create()` 时先挂载父链（通过定长 `visited_chain_t` 校验无环且深度不超过 16 层）并核对每条别名目标均指向父链中已存在的 `LocalData` 槽位，全部校验通过后再建段发布。纯别名子黑板（`slot_count == 0`、`data_pool_bytes == 0`）不占用 `ctrl_slot_t` 与 `data_pool` 空间。

### 设计思考（五）：跨进程坐标变换（TF）的几何约定、紧凑 POD 与跳边权衡

黑板解决多进程随机键值共享之后，机器人上另一类几乎每个模块都会频繁查询的状态就是坐标变换（TF）：里程计持续刷新 `World -> Base`，云台驱动高频更新 `Base -> GimbalYaw -> GimbalPitch`，感知进程要把相机系检出的目标换算到世界系，还要随时查询 `Imu -> Optical` 这类跨分支变换。在受限嵌入式板卡上同时做到零堆内存分配、多进程并发无锁写入和可预测的纳秒级查询，围绕几何语义、传输布局与多跳路径需要理顺四个具体问题：

1. **`from(parent) -> to(child)`、`target -> source` 与过渡矩阵、主动旋转如何统一？**

   - 工程里最容易绕晕的地方，是 ROS 2 `tf2` 写作 `lookupTransform(target_frame, source_frame)`，而坐标树边与 `miniAWARCH` 写作 `lookupTransform<FromT, ToT>()`。两者第一参都是 $A$、第二参都是 $B$，返回的是**同一张刚体变换矩阵 ${}^A T_B$**，差别只在阅读视角：
     - **坐标系位姿视角（`from(parent) -> to(child)`）**：描述子坐标系 $B$ 在父坐标系 $A$ 下的位置与姿态。在线性代数里，其旋转部分 $R$ 就是从父基 $\alpha$ 到子基 $\beta$ 的**过渡矩阵** $P$（满足 $\beta = \alpha P$），因此同一矢量在两组基下的坐标满足 $v_{\text{Parent}} = P\,v_{\text{Child}}$，沿树向下满足连乘 ${}^A T_C = {}^A T_B \cdot {}^B T_C$。
     - **点数据换算视角（`source -> target`）**：把子系（`source`）中的坐标换算到父系（`target`）中，左乘矩阵自动消去相邻下标：$p_{\text{target}} = {}^{\text{target}}T_{\text{source}} \cdot p_{\text{source}} = R\,p_{\text{source}} + t$。因此 [tf_traits_impl.hpp](../../include/miniawarch/impl/utils/tf_traits_impl.hpp) 的 `cast<ToT>(pose)` 内部统一计算 `lookupTransform<ToT, FromT>() * pose`，第一参放目标坐标系 `ToT`，第二参放数据原坐标系 `FromT`。
     - **为什么过渡矩阵同时等于主动旋转矩阵**：对过渡矩阵 $P$ 做第一次转置得到 $P^T$，对应顺着 `Parent -> Child` 的被动坐标换算（向量不动，把父系坐标换成子系坐标：$v_c = P^T v_p$）；从被动换算切回主动旋转再做第二次转置回到 $(P^T)^T = P$。放到物理直觉里很好记：把固连在子刚体上的局部向量 $v_c$ 换算到父系，等价于先让子刚体与父系重合（此时它在父系里的坐标就是 $v_c$），再用主动旋转矩阵 $P$ 把刚体连同向量一起旋到当前子系姿态并加上平移 $t$。以一维平移为例，若 `World -> Base` 存 $t = (+1, 0, 0)$，目标在 `Base` 中为 $(2, 0, 0)$，左乘即得 `World` 中坐标 $(3, 0, 0)$；若 `Child` 由 `Parent` 逆时针旋转 $+90^\circ$，子系下的 $(1, 0)^T$ 左乘 $P = R(+90^\circ)$ 后正好落在父系的 $(0, 1)^T$。
2. **为什么坚持用 `64 B` 紧凑 POD 存边，并拆分静态树、动态树与按边分槽？**

   - `Blackboard` 槽位要求载荷满足 `RawPODMessageCpt`（标准布局、可平凡复制且无隐式填充）。把三维平移 `Translation`（`24 B`）、Hamilton 单位四元数 `Rotation`（`32 B`）与单调时间戳 `stamp_ns`（`8 B`）顺序排布为 `StampedTransform<double>`，恰好占满单条 `64 B` 缓存行（`float` 特化显式补 4 字节零初始化 `reserved` 字段占 `40 B`）。6 条边的机器人树在本地连续镜像只占 `336 B`，在 `/dev/shm` 中静动合计仅占 `2,048 B` 且零堆内存分配（对照支持运行期动态建帧与历史时间窗的 `tfl`，其 64 帧配置预分配 `8.79 MB`，默认 1024 帧 `140.6 MB`）。
   - 外参标定值与实时关节角生命周期完全不同：`StaticTransform` 受 `FixedChildLinksCpt` 约束，在编译期裁剪全部写接口，附着端启动时一次性拉入本地连续 `tree_`，运行期零原子加载、零共享内存拷贝；`DynamicTransform` 按有向边 `"<ParentName>-><ChildName>"` 注册独立黑板槽位，每条边独享自己的 Linux OFD 字节锁 `63` 与独立单调时钟 TTL，里程计和云台进程可以并行写入各自负责的边，消费进程也能按需附着最小边子集。
   - 在 GCC 13.3（`-O3 -DNDEBUG -DEIGEN_DONT_PARALLELIZE`、Ryzen 9 7945HX）实测的 1 写 + 1 读并发场景中，`miniAWARCH comm` 跨进程实现 `0` 失败，10 kHz 与忙写下的 `p99.9` 为 `220 ns` 与 `471 ns`；进程内线程的 `ROS 2 tf2` 受 `std::mutex` 争用影响，`p99.9` 分别升至 `23.3 µs` 与 `57.8 µs`；`tfl` 受多边公共时间窗与 64 次顺序锁重试上限限制，分别出现 `119` 次与 `13.3%` 空查询。适用边界也由此清晰划定：运行期动态字符串建帧与历史时刻 SLERP 插值由 `tfl` 与 `ROS 2 tf2` 承担，`miniAWARCH` 专注编译期固定拓扑与跨进程最新态确定性同步。
3. **多跳查询第一版为什么慢到每跳 40 ns？如何全链路留在 POD 层提速 3 倍？**

   - 第一版在逐跳累乘时把每条边构造为 `manif::SE3` 再调用 `SE3Base::compose()`。实测 5 跳查询耗去 `186.2 ns`、10 跳耗去 `422.7 ns`，单跳高达 `38–42 ns`。剖析后发现开销全部集中在 `SE3Base::compose()` 每跳将四元数展开为完整 `3×3` 旋转矩阵、构造临时 `manif::SO3` 并执行范数重检与可选雅可比分支。
   - **最终方案**：`Transform<Scalar>` 已经完整描述刚体变换 $(t, q)$，整条 `From -> LCA -> To` 路径的群乘法与求逆完全可以在 POD 层封闭完成：四元数作用向量直接算两次叉乘（$u = 2(q_v \times v)$，$\text{rotate}(q, v) = v + q_w u + q_v \times u$），求逆使用单位共轭 $q^{-1} = (w, -x, -y, -z)$ 与 $-\text{rotate}(q^{-1}, t)$，只在多跳末尾按 `details::kPathNeedsNormalize` 统一归一化一次（消除长链连乘范数漂移与混合 `float`/`double` 拓宽误差），调用 `lookupSE3()` 时再通过 `details::toSE3Unchecked()` 直接填充 7 个系数。改用 POD 多跳合成后，本地 5 跳与 10 跳查询降至 `56–57 ns` 与 `138 ns`，整体提速 `3.1×–3.3×`。
4. **同样是编译期拓扑，10 跳跨分支上 `FastTF` 为什么仍然更快？为什么最终只做“校验前移 + 两阶段拆分”？**

   - 10 跳跨分支 V 树（`L5 -> R5`）中，`FastTF` 耗时 `72.0 ns`，`miniAWARCH utils` 耗时 `138 ns`，早期 `miniAWARCH comm` 耗时 `188–192 ns`。把差距拆开看，分属两类不同性质的成本：
     - **存储表示的固有权衡**：`FastTF` 每条边直接保存预展开的 `128 B` `Eigen::Isometry3d`（`4×4` 矩阵），面向单进程无并发读取且省略末尾正交化，以 `2.3×` 内存占用换取 SIMD 友好的固定尺寸矩阵乘；`miniAWARCH` 兼顾黑板单缓存行 `64 B` POD 传输与写入端零矩阵展开，保留 `56 B` 紧凑四元数并在多跳末尾做一次归一化。
     - **可以无损去掉的跨进程热路径冗余（校验前移 + 两阶段拆分）**：核对 `comm` 相对 `utils` 多出的 `54–70 ns` 发现，旧实现把 `tryPromoteTransform()` 放在每次查询的每一跳上，即使 `DynamicTransform::syncEdge()` 命中 `cur_count == meta.count` 快路径、或者边来自不可变的 `StaticTransform`，仍要逐边重算四元数平方范数与 `std::isfinite`，还把每跳的早退分支穿插在刚体乘法链中间妨碍编译器调度。
     - **最终方案**：在 `BaseTransform::edge_meta_t`（每边 `40 B`）中增加 1 字节 `valid` 标志，将 `isUnitRotation()` 前移到数据进入本地镜像的三个边界完成：`StaticTransform` 构造与 `pullAllImmutableOnce()` 时逐边校验一次；`DynamicTransform::setTransform()` 写入镜像时记录合法性；`DynamicTransform::syncEdge()` 仅在 `cur_count != meta.count` 拉取新快照时校验一次并缓存 `valid`（若遇损坏数据则跳过覆写 `tree_`，但仍记录 `snap->count` 与 `valid = false`，避免同一损坏版本反复拷贝共享内存）。同时将 `comm::tryLookupTransform()`（同时导出为 `mar::tf::tryLookupTransform()`）拆成两个阶段：阶段一通过 `syncValidateChain()` 集中完成路径边同步与有效性判定（动态边走 `syncEdge()`、静态边直读 `edge_meta_.valid`、原始 `mar::tf::TransformTree` 保留 `isUnitRotation()`）；阶段二通过 `accumulateVerifiedTransform()` 对已同步的本地连续镜像做无分支纯 POD 累乘。
     - **同屏障实测收益（GCC 13.3，`-O3 -DNDEBUG -DEIGEN_DONT_PARALLELIZE`，Ryzen 9 7945HX）**：5 跳向下 `comm::tryLookupSE3` 从 `102.5 ns` 降至 `84.2 ns`（`tryLookupTransform` `78.7 ns`），5 跳跨分支 LCA 从 `91.7 ns` 降至 `80.0 ns`（相对本地 `utils` 仅多 `9.1 ns`），10 跳全动态 V 树从 `187.8 ns` 降至 `154.9 ns`（`tryLookupTransform` `150.9 ns`，10 条跨进程动态边总附加开销压至 `17.0 ns`，折合单边 `1.7 ns`），单边写端保持 `6.4 ns`。
     - **明确不做进核心层的其他跳边权衡**：在本地镜像旁额外缓存 `3×4` 仿射矩阵会在高频写入场景增加每次更新的矩阵展开成本，输出 `Transform`/`manif::SE3` 时还需末尾反算四元数并把本地每边占用拉大到 `152 B`；在黑板头部维护共享全局版本号会让多进程并发写者在单条缓存行上产生严重争用，抬高写端尾延迟；以整树 `Root` 为原点做全局前缀缓存在千米级世界坐标下会因先加后减损失局部相对精度。

| 演进阶段                          | 5 跳向下 `comm`            | 5 跳跨分支 LCA `comm` | 10 跳 V 树 `comm`            | 单边写端  | 内存与并发边界                                                                       |
| --------------------------------- | -------------------------- | --------------------- | ---------------------------- | --------- | ------------------------------------------------------------------------------------ |
| 初版（逐跳构造 `manif::SE3`）     | `175.4 ns`                 | `186.2 ns`（`utils`） | `420.9 ns`                   | `10.7 ns` | `64 B`/边 `/dev/shm`，每跳展开 `3×3` 矩阵                                            |
| 第二版（POD 四元数多跳累乘）      | `102.5 ns`                 | `91.7 ns`             | `187.8 ns`                   | `4.9 ns`  | 保留 `64 B`/边 POD，查询期逐边重复校验四元数                                         |
| 当前设计（校验前移 + 两阶段拆分） | `84.2 ns`（POD `78.7 ns`） | `80.0 ns`             | `154.9 ns`（POD `150.9 ns`） | `6.4 ns`  | `/dev/shm` 保持 `64 B`/边，`edge_meta_t` 为 `40 B`/边，10 边跨进程附加开销 `17.0 ns` |

### 设计思考（六）：无中心代理的本地请求应答服务（`comm/ipc/service`）

生命周期切换、传感器标定触发与结构化诊断查询这类控制面调用，需要成对的请求应答投递、按调用关联编号、有界超时、服务端错误文本回传以及即时断连感知。如果强行用一对共享内存发布订阅话题拼装请求应答，需要手写多客户端路由表、额外轮询或唤醒机制以及按客户端隔离的应答通道。

围绕四条 Linux 内核与并发约束，[service.hpp](../../include/miniawarch/comm/ipc/service.hpp) 确立了本地请求应答服务的实现方案：

1. **Linux 抽象命名空间 `AF_UNIX` `SOCK_SEQPACKET` 传输**：
   - `SOCK_SEQPACKET` 提供可靠保序与原子报文边界，单次 `sendmsg(2)` / `recvmsg(2)` 即可收发完整一帧，超长帧由内核置位 `MSG_TRUNC` 标记，省去流式拆包与粘包状态机。
   - 绑定抽象地址（`\0aw_svc_<prefix<=64>_<16hex_fnv1a64>`，复用 `layout::encodeTopicSHMName()` 的路径段校验与 FNV-1a 哈希）不在文件系统留下套接字文件：服务端进程被 `SIGKILL` 强制终止时由内核立刻回收地址，重启可即刻重绑且无 `EADDRINUSE` 窗口；同名存活服务端重复启动则由内核直接以 `EADDRINUSE` 拦截。
   - 全部套接字开启 `SOCK_NONBLOCK | SOCK_CLOEXEC` 并以 `MSG_NOSIGNAL | MSG_DONTWAIT` 发送，防止对端断开触发 `SIGPIPE` 或慢客户端阻塞服务端派发。

2. **零后台线程且恒定占用等待集单个槽位**：
   - 如果把每个已连接客户端套接字直接注册进 `mar::WaitSet<MaxEntries>`，等待集槽位消耗会随 `max_clients` 线性增长，且客户端每次上下线都要修改等待集。
   - `ServiceServer` 在内部用单个 `epoll_create1(EPOLL_CLOEXEC)` 实例统一聚合 `listen_fd_` 与全部已受理客户端描述符，经 `getWaitFD()` 暴露该描述符。Linux 允许 `ppoll(2)` 直接监听 `epoll` 描述符，因此每个 `ServiceServer` 无论接入多少客户端都恒定占用等待集 1 个槽位，且不创建任何隐藏后台线程。

3. **编译期线缆契约校验与双载荷路径**：
   - 每帧请求与应答均以 32 字节、8 字节对齐的 `service_frame_header_t` 开头，携带 `magic`（`0x56535741U`，`"AWSV"`）、`version`（`1`）、帧类型 `kind`、`ServiceError`、64 位 `request_id`、编译期 64 位 `kContractHash`（融合请求与应答两侧 `TopicContract` 的 `typeID`、`typeSize`、`typeAlign` 与 `serializerID`）以及 `payload_size`。
   - 服务端通过 `validateRequestHeader()` 严格先于 `MSG_TRUNC` 与载荷长度检查完成帧头与 `kContractHash` 核验，确保超长且契约不匹配的请求明确回报 `ContractMismatch`。
   - `RawPODMessageCpt` 载荷采用两段 `iovec` 分散聚合直接收发，接收端通过 `std::bit_cast<T>` 还原对象（兼容无默认构造函数的 POD 类型且零额外堆分配）；FlatBuffers 载荷（`HasSerializerTraitsCpt`）复用构造期按 `kCacheLineSize` 对齐的 `service_aligned_buffer_t` 工作区编解码。

4. **HORUS 风格调用模式与游离 `PendingCall` 生命期安全**：
   - `ServiceClient` 统一提供同步阻塞 `call()`、可选返回 `callOptional()`、有界指数退避重试 `callResilient()`（仅在单个单调时钟总预算内重试 `Timeout`、`NoServer` 与 `Transport` 三类瞬时错误）以及流水线非阻塞 `callAsync()`（返回仅可移动的 `PendingCall<RespT>`）。
   - `ServiceClient` 与在途 `PendingCall<RespT>` 通过 `std::shared_ptr` 共享 `details::service_client_state_t<RespT>`，先析构 `ServiceClient` 仍可安全等待已发出的 `PendingCall`，丢弃未消费的 `PendingCall` 则立刻回收对应的 `in_flight_` 槽位。

## 需求与实时边界

关联 [PRD.zh_CN.md](../PRD.zh_CN.md)：`R-RT-01` 至 `R-RT-06`、`R-COMM-01` 至 `R-COMM-03`、`R-COMM-05` 至 `R-COMM-09` 与 `R-COMM-11`。

- **热路径（无锁、零堆内存分配、`noexcept`）**：`publish()`、`tryLoan()`、`tryBorrow()`、`Inline` 与 `RawPool` 的 `subscribe()`、`Serializer<MsgT>::tryView()`、`Blackboard::get()`、`Blackboard::getCount()`、`Blackboard::has()`、`Blackboard::isExpired()`、`SlotHandle::read()`、`SlotHandle::readWithMeta()`、`SlotHandle::readIfChanged()`、`SlotHandle::isExpired()`、`SlotHandle::getCount()` 以及所有 `get*` 计数接口均无堆内存分配且无锁。`Blackboard::set()` 与 `SlotHandle::write()` 在首次写键占锁之后的持续覆写也在纯用户态执行，零互斥锁、零堆内存分配、零系统调用。`SerializedPool` 调用 `subscribe(out)` 解包动态字符串或数组时可能分配堆内存，实时循环中直接通过 `tryView(*handle)` 原地读取。
- **冷路径与控制面 RPC（出错即抛出异常与内核原语）**：`Publisher` 与 `Subscriber` 构造函数、`Blackboard` 构造函数、`Blackboard::add()`、`Blackboard::create()`、`Blackboard::resolve()`、首次调用 `Blackboard::set()` / `SlotHandle::write()`（申请单槽 OFD 锁）、`Blackboard::releaseWrite()`、`BaseSubscriber::isSessionOk()`、`Blackboard::isSessionOk()`（经 `fcntl(F_OFD_GETLK)` 与 `SHM::isBackingReplaced()` 执行内核态存活探测）、`tryReconnect()`、`cleanupDeadSubscribers()` 以及 `ServiceServer`/`ServiceClient` 套接字收发安排在硬实时循环之外（需要从高频循环发起低频控制调用时，可通过非阻塞 `ServiceClient::callAsync()` 搭配 `PendingCall::check()` 避免阻塞等待）。构造函数与创建接口严格校验名称、深度（大于等于 2 的二次幂）、容量、键表条目、头部元数据、类型标识、内存对齐和序列化器标识，不匹配时立即抛出类型化异常。
- **进程边界**：在 `fork()` 或 `exec()` 之后由各进程独立创建发布者、订阅者、黑板与服务端/客户端实例，避免子进程继承文件描述符延长 OFD 锁或监听地址的持有时间；销毁发布者前须释放所有 `WriteHandle`。

## 使用场景

| 场景                                   | 前置配置                                                                                                                                     | 触发动作                                                                                                                         | 预期行为                                                                                                                                         |
| -------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------ |
| 同一 IMU 话题服务异频读者              | `Publisher<ImuSample>("sensors/imu")` 以 800 Hz 发布；状态估计以 `ReceivePolicy::Sequential` 订阅，监控进程以 `ReceivePolicy::Latest` 订阅。 | 两个进程分别以 1 kHz 与 50 Hz 并发读取。                                                                                         | 状态估计按序消费保留样本（`ReceiveInfo::missed == 0`），监控进程读取最新提交并在 `ReceiveInfo::missed` 中获取确切跳过条数。                      |
| 相机图像零拷贝共享并抵御重启与强制终止 | 深度为 8 的 `RawPool` 话题 `camera/left` 由感知与录包进程并发订阅。                                                                          | 某个订阅者在持有句柄期间收到 `SIGKILL`，或相机发布者以同名话题重启。                                                             | `pub.cleanupDeadSubscribers()` 定向清理终止进程占位且不干扰存活读取端，`sub.tryReconnect()` 将存活订阅者切至新段并保持旧 `ReadHandle` 完整可读。 |
| 带有效期的层级共享黑板                 | 根黑板 `robot/state` 注册 `control/pid`，子黑板 `robot/arm` 通过 `add("pid", "control/pid")` 绑定别名并调用 `create()`。                     | 控制循环以 1 kHz 调用 `child.get<PidParams>("pid", now)`，写入端以 200 毫秒有效期持续更新；所有者进程随后被 `SIGKILL` 强制终止。 | 读取保持无锁与零堆内存分配，双缓冲在写入中途终止时保留完整旧快照，超过 200 毫秒自动过期，`isSessionOk()` 立刻检测到所有者退出并支持重启恢复。    |
| 无中心代理进程的本地控制面服务         | `ServiceServer<AddServiceSpec>` 将单个 `getWaitFD()` 注册到 `WaitSet<4>` 并同时服务多个客户端。                                              | 客户端发起 `call()`、`callResilient()` 与流水线 `callAsync()`，服务端进程随后被 `SIGKILL` 强制终止并重启。                       | 等待集始终仅占 1 个槽位即可响应建连与请求，契约不匹配返回 `ContractMismatch`，`SIGKILL` 后内核立刻回收抽象地址，开启 `auto_connect` 的存活客户端在下一次调用自动重连。 |

## 接口与用法

头文件：

- [miniawarch.hpp](../../include/miniawarch/miniawarch.hpp)（统一聚合门面头文件）
- [layout.hpp](../../include/miniawarch/comm/layout.hpp)、[serializer.hpp](../../include/miniawarch/comm/serializer.hpp)、[blackboard.hpp](../../include/miniawarch/comm/blackboard.hpp)、[tf.hpp](../../include/miniawarch/comm/tf.hpp)
- [base_publisher.hpp](../../include/miniawarch/comm/base_publisher.hpp)、[base_subscriber.hpp](../../include/miniawarch/comm/base_subscriber.hpp)
- [publisher.hpp](../../include/miniawarch/comm/ipc/publisher.hpp)、[subscriber.hpp](../../include/miniawarch/comm/ipc/subscriber.hpp)、[service.hpp](../../include/miniawarch/comm/ipc/service.hpp)

所有本地 IPC、黑板与序列化器公共类型均声明于 `mar::comm` / `mar::comm::ipc` 并一跳导出至 `mar::`；`comm/tf.hpp` 中的公共符号同时导出至 `mar::comm` 与 `mar::tf`。定长消息使用 `mar::Publisher<MsgT>(topic, depth)`（默认深度：`Inline` 为 64，池通道为 8）；变长 `RawPool` 与 `SerializedPool` 使用 `mar::Publisher<MsgT>(topic, capacity, depth)`。订阅者通过 `mar::Subscriber<MsgT>(topic, policy)` 连接并从 `TopicHeader` 读取配置。

```cpp
#include "miniawarch/comm/ipc/publisher.hpp"
#include "miniawarch/comm/ipc/subscriber.hpp"

struct Frame {
    std::uint64_t timestamp_ns;
    std::byte pixels[640 * 480];
};

// 超过 64 字节的定长 POD 自动分派至零拷贝 RawPool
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

对于 FlatBuffers 原生表对象（例如 `miniawarch-comm-msgs` 生成的 `mar::msg::LogT`），订阅者借用句柄后直接原地校验访问：

```cpp
if (auto loan = log_sub.tryBorrow())
{
    if (const auto* view = mar::Serializer<mar::msg::LogT>::tryView(*loan))
    {
        // 读取 view 字段期间保持 loan 存活
        (void)view;
    }
}
```

## 实现与内存布局

### 话题名称编码

话题支持 `imu` 这类单段名称或 `robot/sensors/imu` 这类层级路径。`layout::encodeTopicSHMName()` 逐段校验名称，将前 200 个字符内的 `/` 替换为 `_`，并在末尾附上完整名称的 16 位十六进制 FNV-1a 校验值。`SHMType::Normal` 在 `/dev/shm` 下加 `aw_` 前缀，使 `robot/imu` 与 `robot_imu` 映射到各自独立的共享内存对象。

### 定长 POD 流水线（`Inline` 与定长 `RawPool`）

![miniAWARCH 定长 POD 共享内存跨进程通信流水线](../assets/diagrams/comm-ipc-pipeline.zh_CN.svg)

### 变长与非 POD 流水线（变长 `RawPool` 与 `SerializedPool`）

![miniAWARCH 变长与非 POD 共享内存跨进程通信流水线](../assets/diagrams/comm-ipc-variable-pipeline.zh_CN.svg)

### 共享内存字节布局

偏移量均从话题映射起点算起。内联通道在话题头部后直接排列顺序号与数据区；池通道依次放置 `PacketBuffer` 控制块、`MemPool` 与尾部描述符环。

| 区域                   | 所在头文件                                                                           | 内存布局与职责                                                                                                                                                                                                                                                                                                                                                                                                                                                     |
| ---------------------- | ------------------------------------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| 话题头部 `TopicHeader` | [layout.hpp](../../include/miniawarch/comm/layout.hpp)                               | 大小 256 字节，按 64 字节对齐。缓存行 0 保存 `AWIPC` 魔数、`type_size`（序列化对象为 0）、`type_align`（序列化对象取 `Serializer::kSlotAlignment`）、`depth`、`inline_stride`、`type_id`（来自 `getTypeID`、`getRawVariableTypeID` 或 `getSerializedTypeID`）、`total_bytes`、`channel_mode`、`serializer_id` 与 `capacity`。缓存行 1 隔离内联 `head`，缓存行 2 保存 `topic_state` 与 `active_sub`。字节 191 为发布者 OFD 锁，字节 `192..253` 分配给 62 个订阅者。 |
| `PacketBuffer` 控制块  | [packet_buffer.hpp](../../include/miniawarch/utils/packet_buffer.hpp)                | 位于偏移量 `256..447`。三条 64 字节缓存行依次存放配置（`region_bytes`、`slot_count`、`slot_size`、`slot_stride`）、池通道 `head` 与 `dropped`。`tryReserve()` 借出写入句柄，`commit()` 将其存入发布者本地 `handles_` 环，`discard()` 释放中止写入的槽位并递增 `dropped`。                                                                                                                                                                                          |
| `MemPool` 与数据槽位   | [mempool.hpp](../../include/miniawarch/utils/mempool.hpp)                            | 起始偏移 448。池头部与 `FreeAllocRing` 各占 64 字节，每个槽位的元数据占 64 字节（`generation`、`owners`），数据步长为 `alignUp(capacity, 64)`。                                                                                                                                                                                                                                                                                                                    |
| 描述符环               | [packet_buffer_impl.hpp](../../include/miniawarch/impl/utils/packet_buffer_impl.hpp) | 紧接 `MemPool` 之后存放 `depth` 个 8 字节顺序号，并经 `descDataOffset()` 按 `kCacheLineSize` 边界对齐存放 `depth` 个 24 字节描述符（`slot`、`generation`、`(offset << 32) \| size`）。发布者写完条目后推进 `head`。                                                                                                                                                                                                                                                |
| 内联环                 | [seqlock.hpp](../../include/miniawarch/utils/seqlock.hpp)                            | 默认深度 64，`TopicHeader` 后依次是 512 字节顺序号与 4096 字节数据区（槽位 0 位于偏移 768，总计 4864 字节）。订阅者用 `std::atomic_ref` 复制样本。                                                                                                                                                                                                                                                                                                                 |

### 连续采样与遗漏统计

订阅者接入时从当前最新消息开始。读取当前状态使用默认的 `ReceivePolicy::Latest`；要获取接入后的全部连续样本，在采集开始前以 `ReceivePolicy::Sequential` 创建订阅者。

假设订阅者上次读到序号 9，随后发布者提交 10 至 14。样本仍在缓冲区内时，`Sequential` 依次读出 10 至 14（`missed == 0`）；`Latest` 直接读出序号 14 并汇报 `ReceiveInfo::missed == 4`。

- `subscribe(out, info)` 与 `tryBorrow(info)` 返回从 0 开始的发布序号和本次跳过条数；`getMissedCount()` 累计该订阅者跳过的提交，与应用消息内的 `seq` 字段相互独立。
- `Publisher::getDroppedCount()` 统计发布者未成功提交的数量；`Subscriber::getMissedCount()` 统计已提交但被后续写入覆盖的数量。
- `Inline` 的 `getHistoryCapacity()` 等于 `depth`（800 Hz 下 64 槽覆盖 80 毫秒，并发写入期间最多可读 63 条完整样本）；池通道的 `getHistoryCapacity()` 为 `depth - 1`，槽位紧张时发布者可能提前释放最旧历史引用。

### 进程退出后的通信恢复

应用在实时循环之外定期调度 `tryReconnect()` 与 `cleanupDeadSubscribers()`，并与同一订阅者的读取顺序执行。`isConnected()` 检查是否持有本地会话；`isSessionOk()` 核对 `topic_state`、发布者 OFD 锁和同名对象的 `(st_dev, st_ino)`。

#### 跨越发布者重启读取帧

```mermaid
sequenceDiagram
    participant A as 旧段 A
    participant S as 订阅进程
    participant B as 新段 B
    S->>A: tryBorrow()
    A-->>S: 第 103 帧的 ReadHandle
    Note over A,S: 发布者退出，句柄保留 A 的映射
    Note over B: 新发布者提交 201、202、203
    S->>B: tryReconnect() 校验布局并登记订阅者
    B-->>S: Reconnected
    alt Latest
        B-->>S: 203（sequence = 2）
    else Sequential
        B-->>S: 依次读取 201、202、203（sequence = 0、1、2）
    end
    S->>A: 通过旧句柄读取 103，随后释放句柄
    Note over A,S: 最后一个旧引用释放后解除 A 的映射
```

| `sub.tryReconnect()` 返回值 | 应用处理方式                                                                                                                                          |
| --------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------- |
| `UpToDate`                  | 继续读取当前映射。                                                                                                                                    |
| `Unavailable`               | 在下一个维护周期重试（发布者正在初始化，或 62 个订阅登记项已满）。                                                                                    |
| `ContractMismatch`          | 检查通道模式、消息类型、序列化器、容量或内存布局差异（`getContractErrorCount()` 递增）。                                                              |
| `Reconnected`               | `Latest` 从新发布者最新提交开始，`Sequential` 从新发布者序号 0 开始追赶。`getReconnectCount()` 递增，首条消息标记 `ReceiveInfo::reconnected = true`。 |

`getMissedCount()` 统计单次连接内的遗漏数，跨越发布者重启的采样间隔请结合样本时间戳核对。释放最后一个指向旧映射的 `ReadHandle` 可能触发视图析构和解除映射，请安排在实时循环之外。

#### 回收异常退出订阅者留下的引用

每个池话题支持 62 个订阅者登记项（OFD 锁字节 `192..253`）。同一映射内多次借用同一槽位共用 `owners` 中的同一位，最后一个本地句柄释放时清零该位。

```mermaid
sequenceDiagram
    participant R as 订阅者 0
    participant P as 发布者
    participant L as 订阅者 1
    Note over R,L: 两个订阅者持有同一帧（owners = 0b110）
    Note over R: SIGKILL 终止订阅者 0，内核释放其 OFD 锁
    P->>P: cleanupDeadSubscribers() 取得登记项 0 的锁
    P->>P: 清除第 1 位（owners = 0b100）
    Note over P,L: 订阅者 1 即使被 SIGSTOP 挂起也继续持有锁
    L->>L: 释放最后一个本地句柄
    Note over P,L: owners = 0，槽位可再次分配
```

`pub.cleanupDeadSubscribers()` 返回 `CleanupResult { subscribers, cleared_pins, freed_slots }`。图中这次调用返回 `subscribers = 1`、`cleared_pins = 1`、`freed_slots = 0`。

### 层级共享内存黑板（`comm/blackboard`）

头文件：[blackboard.hpp](../../include/miniawarch/comm/blackboard.hpp) 与 [blackboard_impl.hpp](../../include/miniawarch/impl/comm/blackboard_impl.hpp)。

`Blackboard` 在 `/dev/shm/aw_bb_<encoded_name>` 上提供跨进程共享键值状态（在 `layout::encodeTopicSHMName()` 前加 `"bb_"` 前缀，与发布订阅话题隔离）。`Blackboard` 仅可移动并将建表、附着与读写统一封装于单一公开类：创建端构造 `Blackboard(name)` 或 `Blackboard(name, parent_name)`，通过重载 `add(key, initial_value, expiration)` 注册 `LocalData` 键、`add(local_key, parent_key)` 注册 `ParentLink` 别名，再调用 `create(open_mode)` 完成建段；附着端直接构造 `Blackboard(name, SHMOpenMode::OpenExisting)` 或 `Blackboard(name, parent_name, SHMOpenMode::OpenExisting)`。私有 `attach()` 通过定长 `visited_chain_t`（`std::array<SharedObjectIdentity, kMaxHierarchyDepth + 1>`）校验无环父链（最深 `kMaxHierarchyDepth = 16` 层），为父链中每层 `scope_t` 打开独立的 `SHM` 文件描述符。

![miniAWARCH 共享内存黑板流水线](../assets/diagrams/comm-blackboard-pipeline.zh_CN.svg)

| 区域             | 内存布局与协议                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                             |
| ---------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `header_t`       | 大小 128 字节，按 64 字节边界对齐。缓存行 0 保存 `AWBB` 魔数（最后以 `memory_order_release` 发布）、`total_bytes`、`entry_count`、`slot_count`、`bucket_count`（`roundUpPow2(entry_count * 2)`）、`key_pool_bytes`、`data_pool_bytes`、`parent_name_len`、`buckets_offset`、`entries_offset` 与 `ctrl_slots_offset`。缓存行 1 保存 `key_pool_offset`、`data_pool_offset`、`parent_name_offset`、`bb_state`（`BBState::Active` / `BBState::Closed`）以及所有者存活 OFD 锁字节 `127`。                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                       |
| `buckets[]`      | 只读开放寻址普通 `std::uint32_t` 哈希桶数组，初始化为 `UINT32_MAX`（负载因子不超过 `0.5`），随 `header_t::magic` 一次性原子发布。                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                          |
| `entry_t`        | 单条 64 字节，创建后永久只读（`key_hash`、`type_id`、`key_offset`、`key_len`、`value_offset`、`value_size`、`value_align`、`slot_stride`、`slot_index`、`entry_type_t::LocalData` 或 `ParentLink`）。`ParentLink` 条目设 `slot_index = UINT32_MAX`，并将目标父键字节存于 `key_pool`。                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                      |
| `ctrl_slot_t`    | 每个 `LocalData` 槽位占 64 字节（`count`、`slot_seq[2]`、`timestamp_ns[2]`、`expiration_ns[2]` 与末字节 `63` 单槽 OFD 写锁）。活跃缓冲区索引为 `(count - 1) & 1`，`data_pool` 为每槽分配 `2 * alignUp(sizeof(T), 64)` 字节双缓冲空间。                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                     |
| 槽位读写辅助函数 | 供按键名查找的 `Blackboard` 接口与 `SlotHandle<T>` 共用的私有零堆内存分配静态辅助函数：`matchesEntryType<T>()`、`writeSlot<T>()` 与 `readSlotWithMeta<T>()`。`matchesEntryType<T>()` 核对 `LocalData` 类型、`layout::getTypeID<T>()`、`sizeof(T)` 与 `alignof(T)`。实例首次对 `slot_index` 写入时，由 `storage_t::ensureSlotWriteLock()` 执行一次非阻塞 `tryLockRange()` 并记录 `owned_slots[slot_index] = 1`，后续写入在纯用户态完成。`writeSlot<T>()` 写入空闲缓冲区，通过 `(old_seq & 1) ? old_seq + 2 : old_seq + 1` 自愈写入中途被 `SIGKILL` 强制终止留下的奇数 `slot_seq`，最后递增 `count` 原子切换活跃缓冲区。`readSlotWithMeta<T>()` 与 `storage_t::isSlotExpired()` 在读取偶数 `slot_seq[buf_idx]` 后立即复核 `ctrl_->count == cur_count` 以确保快照元数据严格对应当前提交，经 `seqlockAtomicLoadBytes()` 复制载荷，通过 `details::isExpiredTimestampLazy()` 惰性判定 `CLOCK_MONOTONIC` 过期（永不过期与零有效期槽位跳过时钟读取），最后以 `std::bit_cast<T>` 还原（同步返回 `SlotSnapshot<T> { value, count, timestamp_ns, expiration_ns }`）。 |
| `SlotHandle<T>`  | 由冷路径 `Blackboard::resolve<T>(key)`（及返回 `SlotHandle<const ValueType>` 的 `const` 重载）返回的 32 字节公开预解析句柄。创建时一次性校验键存在性、槽位边界、`type_id`、`sizeof` 与 `alignof`，随后直接缓存 `(storage_, ctrl_, base_buf_, slot_stride_, slot_index_)`，热路径操作跳过 `entry_t` 缓存行，且在所属 `Blackboard` 移动后保持有效（`scope_t` 托管于堆内存）。可写 `SlotHandle<T>`（`!kIsConst`）限定为仅可移动以防共享句柄并发写入绕过槽锁，只读 `SlotHandle<const T>` 保持可拷贝；`SlotHandle<T>` 支持隐式转换为 `SlotHandle<const T>`，并通过 `requires(!kIsConst)` 在编译期裁剪 `write()` 与 `releaseWrite()`。按槽写权标记 `owned_slots` 使用 `std::atomic<std::uint8_t>` 并按单个 `Blackboard` 实例配合 `slot_lock_mtx` 同步，因此若从同一实例多次 `resolve<T>()` 取得同一键的可写句柄，需由调用方自行串行并发写入。热路径 `getCount()`、`read()`、`readWithMeta()`、`readIfChanged(last_count)`、`isExpired()`、`write()` 与 `releaseWrite()` 直接访问 `ctrl_slot_t` 与 `data_pool`，跳过字符串哈希查找。 |

- **作用域查找与父链转发**：`get()`、`getCount()`、`has()`、`isExpired()`、`set()`、`resolve()` 与 `releaseWrite()` 共用 `scope_t::resolveValue()`，先查本地只读哈希表，命中 `ParentLink` 时沿 `parent` 跳转，未命中则沿父链向上回查。只读查询与 `SlotHandle` 读取操作全程无锁、零堆内存分配、`noexcept`，支持多线程并发共享同一 `const Blackboard&`。
- **会话活性检测（冷路径）**：`isSessionOk()` 遍历当前段及全部祖先段，逐级检查 `BBState::Active`、所有者 OFD 字节锁 `127`（`fcntl(F_OFD_GETLK)`）与 `!shm.isBackingReplaced()`，安排在实时循环之外的维护周期中调用。

### 共享内存坐标变换（`comm/tf`）

头文件：[tf.hpp](../../include/miniawarch/comm/tf.hpp) 与 [tf_impl.hpp](../../include/miniawarch/impl/comm/tf_impl.hpp)。

`comm/tf` 组合 [utils/tf_traits.hpp](../../include/miniawarch/utils/tf_traits.hpp)（`mar::tf` 命名空间）与 [comm/blackboard.hpp](../../include/miniawarch/comm/blackboard.hpp)，通过基类 `BaseTransform<ChildTs...>` 派生两个终态子类：`StaticTransform<ChildTs...>`（受 `FixedChildLinksCpt` 约束，编译期裁剪写接口）与 `DynamicTransform<ChildTs...>`（受 `DynamicChildLinksCpt` 约束）。`comm/tf.hpp` 中的公共类型、概念与跨树自由函数均定义在 `mar::comm` 中，并同步重导出至 `mar::tf`。

![miniAWARCH 共享内存坐标变换流水线](../assets/diagrams/comm-tf-pipeline.zh_CN.svg)

- **按边分槽黑板协议**：每条有向边 `Parent -> Child` 在 `Blackboard` 中注册独立 `LocalData` 键 `"<ParentName>-><ChildName>"`（优先取 `LinkT::kName`，缺省时取 `layout::TypeTag<LinkT>::getName()`），槽位载荷为无隐式填充的 `mar::tf::StampedTransform<Scalar>`（`double` 占 `64 B`，`float` 占 `40 B`）。按边分槽使多个进程可以并发写入不同动态关节且互不阻塞，支持独立配置每条边的单调时钟 TTL，并允许消费进程仅附着所需的边子集。
- **连续句柄包与缓存局部元数据**：`BaseTransform` 按声明顺序依次持有 `blackboard_`、由 `mar::tf::details::contiguous_pack_t` 存放的预解析句柄包 `SlotPack`（`Blackboard::SlotHandle<StampedTransform<Scalar>>`）、本地连续 `mar::tf::TransformTree<ChildTs...>` 镜像 `tree_`，以及每边 40 字节的缓存局部元数据数组 `std::array<edge_meta_t, kJointCount>`（包含 `count`、`timestamp_ns`、`expiration_ns`、`stamp_ns` 与缓存单位四元数合法性标志 `valid`）。`BaseTransform` 将移动构造、移动赋值与析构限定在 `protected` 作用域，并通过 `clearMovedFrom()` 清空被移走对象的句柄与缓存元数据（同时将 `valid` 置为 `false`）。
- **`StaticTransform` 热路径**：创建端以 `osal::Duration::max()` 一次性发布全部固定外参并直接从 `initial_tree`（或经 `StaticTransform::fromURDF()` 从运行期 `mar::urdf::Model` 按 ADL 路由 `makeStaticTreeFromURDF<ChildTs...>()` 构建，使 `comm/tf.hpp` 与 XML 头文件解耦）初始化本地 `tree_` 与 `edge_meta_`（同时一次性执行 `mar::tf::details::isUnitRotation()` 并将结果缓存到 `edge_meta_.valid`）；附着端在构造期间经 `pullAllImmutableOnce()` 拉取全部边、校验并缓存 `valid`，原地构造本地不可变 `tree_`。带父黑板名的构造重载经 `std::optional<std::string_view>` 透传至 `Blackboard`，传入空父名时立即抛出 `std::invalid_argument`。运行期坐标变换读取（`getTransform()`、`getSE3()`、`lookupSE3()`、`lookupTransform()` 与 `cast()`）全程仅访问本地连续内存，零原子操作、零共享内存拷贝（`getCount()` 直接查询共享内存）。
- **`DynamicTransform` 计数短路同步与两阶段查询**：`setTransform()` 接受 `Transform`、`(Translation, Rotation)` 或 `manif::SE3`，提供单时钟缺省重载（读取一次 `MonotonicTimePoint::now()` 同时写入 `StampedTransform::stamp_ns` 与槽位过期元数据）与显式时间戳重载，经 `SlotHandle::write()` 发布并同步刷新 `tree_` 与 `edge_meta_`（记录当前旋转的 `valid` 标志）；`releaseWrite()` 主动释放单边 OFD 写锁以支持写入进程交接。全部查询接口（`syncEdge()`、`syncAll()`、`isEdgeExpired()`、`tryLookupTransform()`、`tryLookupSE3()`、`tryCast()`）均拆分为无参惰性时钟重载（整条遍历路径共享单个惰性 `cached_now`，对 `Duration::max()` 与零有效期边跳过时钟读取）和显式 `now` 重载。`syncEdge()` 先以 `memory_order_acquire` 读取 `slot.getCount()`：计数未变时直接在本地经 `isExpiredTimestampLazy()` 核对 `meta.valid` 与缓存的 `(timestamp_ns, expiration_ns)` 且零载荷拷贝、零浮点校验；计数递增时调用 `slot.readWithMeta()` 并执行一次 `isUnitRotation()`，仅在合法时更新 `tree_`，同时刷新 `edge_meta_`（遇到损坏旋转时记录 `snap->count` 与 `valid = false`，避免同一损坏版本重复拷贝共享内存）。`tryLookupTransform()`、`tryLookupSE3()` 与 `tryCast()` 均为 `noexcept`，拆分为两阶段执行：阶段一经 `syncValidateChain()` 仅同步并核验 `From -> LCA -> To` 路径涉及的边（动态边调 `syncEdge()`、静态边直读 `edge_meta_.valid`、纯本地 `TransformTree` 源调 `isUnitRotation()`）；阶段二经 `accumulateVerifiedTransform()` 对本地连续镜像执行无分支 POD 累乘并在末尾按 `details::kPathNeedsNormalize` 统一归一化一次，按需通过 `details::toSE3Unchecked()` 构造 `manif::SE3`；任一边过期、并发读取失败或携带非单位旋转时立即返回 `std::nullopt`。
- **静态与动态跨树联合查询及线缆打包**：`noexcept` 自由函数 `mar::tf::tryLookupTransform()`、`mar::tf::tryLookupSE3()` 与 `mar::tf::tryCast()`（同时位于 `mar::comm::`）提供无参惰性时钟与显式 `now` 重载，接受 `const StaticTransform&`、非 `const` `DynamicTransform&` 及纯本地 `mar::tf::TransformTree`/`TransformTreeView` 的任意组合，受 `SyncableTransformSourcesCpt` 约束（编译期校验路径上每条边归属唯一且动态树允许惰性同步）。面向进程间或网络传输场景，`BaseTransform::forEachEdge(visitor)` 在零堆内存分配下遍历本地镜像并输出 `TransformEdgeSnapshot`（`parent_frame`、`child_frame`、`stamp_ns`、`translation`、`rotation`、`is_static`、`valid`；对 `DynamicTransform` 调用前先执行 `syncAll()` 刷新本地缓存），冷路径的 `appendTransformEdges()` 与 `packTransformBatch()` 则在堆上构造 FlatBuffers Object-API `TransformEdgeT` 并填充 `mar::msg::TransformBatchT`（`comm/msg/tf.fbs`，`file_identifier "MTFD"`）。

### 本地请求应答服务（`comm/ipc/service`）

头文件：[service.hpp](../../include/miniawarch/comm/ipc/service.hpp) 与 [service_impl.hpp](../../include/miniawarch/impl/comm/ipc/service_impl.hpp)。公共类型、概念（`ServicePayloadCpt`、`ServiceSpecCpt`）与辅助函数（`toString`、`isTransientServiceError`）均定义于 `mar::comm::ipc` 并一跳重导出至 `mar::`。

| 组件 | 内存布局与协议 |
| --- | --- |
| 抽象套接字地址 | `details::buildAbstractServiceAddress()` 复用 `layout::encodeTopicSHMName()` 的校验与 FNV-1a 摘要生成 `\0aw_svc_<sanitized_prefix<=64>_<16hex_fnv1a64>`，并通过 `static_assert` 保证落入 `sockaddr_un::sun_path`（不超过 `108 B`）。 |
| `service_frame_header_t` | 32 字节、8 字节对齐标准布局 POD（以 `static_assert` 锁定 `sizeof`、`alignof` 与字段偏移）：`magic`（`0x56535741U` `"AWSV"`，偏移 `0`）、`version`（`1U`，偏移 `4`）、`kind`（`Request=1`、`Response=2`、`ErrorResponse=3`，偏移 `6`）、`error`（`ServiceError`，偏移 `7`）、`request_id`（偏移 `8`）、`contract_hash`（偏移 `16`）、`payload_size`（偏移 `24`）与 `flags`（偏移 `28`）。 |
| `ServiceResult<T>` | 值语义调用结果，携带 `ServiceError error`、`std::optional<T> value` 与 128 字节内联 NUL 结尾 UTF-8 错误信息缓冲（`kMaxMessageLen = 127`），全程零堆分配；`ServiceResult::fail(ServiceError::None, ...)` 自动规范为 `ServiceError::ServiceFailed`。 |
| `ServiceServer<ReqT, RespT>` 与 `ServiceServer<SvcT>` | 仅可移动的单线程服务端，将与类型无关的套接字、`epoll`、客户端表（`max_clients`、`SO_PEERCRED`）、按客户端有界 `EPOLLOUT` 应答排队（`kMaxPendingRepliesPerClient = 64`）与线缆帧收发委托给非模板 `details::service_server_transport_t`。提供 `setHandler()`（`Handler` 与 `PeerHandler`）、`clearHandler()`、`getWaitFD()`（单个聚合 `epoll` 描述符）、`process(max_batch)`、`processFor(timeout, max_batch)`、`stop()` 及请求/应答/错误计数；用户回调抛出的异常会被捕获并回传为 `ServiceError::ServiceFailed`。 |
| `ServiceClient<ReqT, RespT>` 与 `ServiceClient<SvcT>` | 仅可移动的单线程客户端，将套接字收发与重试调度委托给非模板 `details::service_client_socket_t` 与 `details::service_retry_schedule_t`，并与 `PendingCall<RespT>` 共享 `details::service_client_state_t<RespT>`。提供 `call()`、`callOptional()`、`callResilient()`（`RetryConfig`：`max_retries`、`initial_backoff`、`max_backoff`、可选 `attempt_timeout` 与默认关闭的 `retry_on_timeout = false`）、`callAsync()`（受 `max_in_flight` 约束的流水线并发）、`waitForService()`、`isConnected()`、`checkConnection()`、`tryReconnect()` 与 `getWaitFD()`。 |

- **载荷编码与无默认构造函数 POD 还原**：`ServicePayloadCpt<T>` 接受定长原始 POD（`RawPODMessageCpt<T>`）与 FlatBuffers 原生表对象（`HasSerializerTraitsCpt<T>`），并在编译期拒绝 `RawVariable<T>` 与 FlatBuffers 视图类（`Foo`）；`ServiceEmpty` 为无参触发端点提供 1 字节 POD 载荷。POD 载荷通过两段 `iovec` 缓冲直接收发并以 `std::bit_cast<T>` 还原（支持删除默认构造函数的 POD 类型）；FlatBuffers 载荷通过构造期按 `kCacheLineSize` 对齐的 `details::service_aligned_buffer_t` 工作区（默认上限 64 KiB）完成编解码。
- **错误优先级与背压边界**：`validateRequestHeader()` 优先检查 `magic`、`version`、`kind`、`request_id != 0` 与 `contract_hash`，随后检查 `MSG_TRUNC` 与载荷长度。内核 `EMSGSIZE` 映射为 `ServiceError::PayloadTooLarge`（含 `flushPendingReplies()` 中的排队应答），非阻塞 `EAGAIN`/`EWOULDBLOCK` 在服务端转入有界 `EPOLLOUT` 排队并在客户端映射为 `ServiceError::QueueFull`，客户端半关闭（`EPOLLRDHUP`）持续排空在途管线请求直至 `recvmsg == 0` 并冲刷排队应答后再关闭连接，对端断开（`EPIPE`、`ECONNRESET`、`recvmsg == 0`、`EPOLLHUP`）关闭套接字并以 `ServiceError::Transport` 结束全部在途槽位（启用 `auto_connect` 且 `in_flight_count_ == 0` 时，陈旧描述符首次遇到 `EPIPE` 会透明重连一次）。

### 远程通信封装（`comm/web`）

头文件：[miniawarch.hpp](../../include/miniawarch/miniawarch.hpp)、[zenoh_session.hpp](../../include/miniawarch/comm/web/zenoh_session.hpp)、[zenoh_publisher.hpp](../../include/miniawarch/comm/web/zenoh_publisher.hpp)、[zenoh_subscriber.hpp](../../include/miniawarch/comm/web/zenoh_subscriber.hpp) 及 `include/miniawarch/impl/comm/web/*_impl.hpp`。公共符号定义于 `mar::comm::web`，并一跳重导出至 `mar::`。

`miniawarch-comm-web` 基于 `zenoh-pico 1.10.2`（开启 `Z_FRAG_MAX_SIZE = 4 MiB`、多线程执行器、单播对等模式、匹配探测、会话检查、自动重连与编码值优化）提供三个浅层 C++20 封装，同时保留 `loan()` / `loanMut()` 供直接调用底层 C 接口：

- **`ZenohSession`**：不可复制且不可移动的 `z_owned_session_t` RAII 持有者，通过 `ZenohSession::Option` 配置 `ZenohMode::Peer`/`Client`、`connect` 连接地址、`listen` 监听地址、`multicast_scouting`、`scouting_timeout_ms`、`add_timestamp` 以及经 `z_open_options_t::executor_task_attributes` 透传的按页对齐工作线程内存上限 `worker_stack_size`。内部通过 `std::shared_ptr<details::zenoh_session_state_t>` 延长底层会话存储生命期，并以无锁原子操作门控（`op_gate`）、三态关闭阶段（`kPhaseOpen` / `kPhaseClosing` / `kPhaseClosed`）、互斥保护的延迟注销链表（`deferred_pub_head` / `deferred_sub_head`）与线程局部回调跟踪（`isOnCallbackThread()`）协调会话关闭：外部 `close()` 排空在途操作后执行 `z_close()` 并清理延迟注销句柄；在推送回调内调用 `close()` 会立即置位 `kCloseBit` 并将 `z_close()` 推迟至非回调 `close()` 或会话析构完成；若最后一个 `shared_ptr` 在回调线程上释放，则将 `z_close()`、延迟注销与 `z_session_drop()` 移交独立分离线程执行，避免执行器线程自回收死锁。提供 `loan()`、`loanMut()`、`getZID()`、`isOpen()` 与幂等 `close()`。
- **`ZenohPublisher<MsgT>`**：继承 `BasePublisher<ZenohPublisher<MsgT>, MsgT>`，编译期推导 `ZenohPayloadType`（`FlatBuffers`、`RawPOD`、`RawVariable`、`ByteVector`、`UTF8String`），拦截直接传入 FlatBuffers 只读视图类（`Foo`）。FlatBuffers 发布者在构造期预分配单个 64 字节对齐编码工作区（上限 `Z_FRAG_MAX_SIZE`，经 `workspace_mtx_` 串行保护并发编码）实现热路径零堆内存编码；默认编码分别为 `"application/octet-stream;flatbuffers;<schema>"`（FlatBuffers）、`"text/plain"`（`UTF8String`）与 `"application/octet-stream"`（二进制载荷），并经 `z_encoding_to_string()` 规范化，使 `getEncoding()` 与订阅端 `meta.encoding` 保持一致。统一 `publish()` 重载同时支持类型值（`const MsgT&`）、借用 `utils::MemPool::ReadHandle` 切片（零反序列化转发）、精确 `std::span<const std::byte>` / `std::span<std::byte>` 以及 UTF-8 `std::string_view`/字面量（`UTF8String`），每组均配双参数附件重载。析构先检查 `isOnCallbackThread()` 以在推送回调内安全入队延迟注销，非回调析构则直接注销并在会话开启时顺带排空延迟注销队列；提供 `hasMatchingSubscribers()`、`loan()`、`getEncoding()`、`getCapacity()` 与 `getSerializeErrorCount()`。
- **`ZenohSubscriber<MsgT>`**：继承 `BaseSubscriber<ZenohSubscriber<MsgT>, MsgT>`，同时支持拉取模式（`ReceivePolicy::Latest` 从环形通道排空取最新样本，`ReceivePolicy::Sequential` 从先进先出通道按序读取，提供 `subscribe(out)`、填充 `ZenohSampleMeta` 的 `subscribe(out, meta)` 与 `subscribeBytes()`）和通配符回调推送模式（`RawCallback`）。外部析构严格按 `z_undeclare_subscriber()`（等待在途回调退出并排空延迟注销队列）→ 释放拉取通道句柄 → 释放回调状态 → 释放共享会话引用的顺序执行；在推送回调线程内析构时，先于 `op_guard_t` 判定 `isOnCallbackThread()` 并将 `sub_` 与拉取通道句柄移入会话延迟注销链表，避免在执行器线程内阻塞自死锁。提供 `loan()`、`getDeserializeErrorCount()` 与 `isCallbackMode()`。

### 内置标准消息、安装导出与规划扩展

- **内置标准消息（`miniawarch-comm-msgs`，`namespace mar.msg;`）**：[header.fbs](../../include/miniawarch/comm/msg/header.fbs)（`Header`，16 字节，`Inline`）、[imu.fbs](../../include/miniawarch/comm/msg/imu.fbs)（`Imu`，40 字节，`Inline`）、[servo.fbs](../../include/miniawarch/comm/msg/servo.fbs)（`Servo`，32 字节，`Inline`）、[log.fbs](../../include/miniawarch/comm/msg/log.fbs)（`Log`/`LogT`，`file_identifier "MLOG"`，`SerializedPool`）与 [tf.fbs](../../include/miniawarch/comm/msg/tf.fbs)（`Vec3`、`Quat`、`TransformEdge`、`TransformBatch`/`TransformBatchT`，`file_identifier "MTFD"`，`SerializedPool`），生成的 C++ 类型位于 `mar::msg` 命名空间。`fbs_traits_gen` 按有序 `--include-root` 路径解析跨目录 Schema 引用并生成包含相对路径的头文件保护宏；`TypeTag<MsgT>` 在 GCC 与 Clang 下对 FlatBuffers 与内置 IPC 类型生成一致的契约标识。执行 `xmake install -o <prefix>` 会自动导出全部已实现公共与生成头文件（排除未完成占位文件）、`miniAWARCHConfig.cmake`、`miniAWARCHConfigVersion.cmake`、`*Targets.cmake` 与可重定位 `.pc` 文件。
- **规划扩展**：阶段一补充 `comm/ipc/bridge.hpp`；阶段四补充面向异构多核间通信的 `comm/amp/`（`wire.hpp`、`transport.hpp`、`publisher.hpp`、`subscriber.hpp`）。

## 验证方案

由 [test_ipc_pubsub.cpp](../../test/test_ipc_pubsub.cpp)、[test_ipc_service.cpp](../../test/test_ipc_service.cpp)、[test_fbs_pubsub.cpp](../../test/test_fbs_pubsub.cpp)、[test_blackboard.cpp](../../test/test_blackboard.cpp)、[test_tf.cpp](../../test/test_tf.cpp) 与 [test_zenoh.cpp](../../test/test_zenoh.cpp) 覆盖：

- 编译期概念检查（`PublisherLikeCpt`、`SubscriberLikeCpt`）、三通道自动分派与误传只读视图类拦截。
- `miniawarch.flatbuffers` 规则与 `fbs_traits_gen` 端到端反射测试（覆盖 `test/fbs/*.fbs` 与 `miniawarch-comm-msgs`），验证 `force_align: 16`、根表 `file_identifier` 及 `subscribe(out)` 字段清空。
- 基于 `fork()` 的跨进程零拷贝传输、发布者反复 `SIGKILL` 重启且旧 `ReadHandle` 保持可读、`SIGKILL` 与 `SIGSTOP` 订阅者清理（含 8 槽池中 7 个终止订阅者各自占用不同槽位），以及顺序读取遗漏计数验证。
- `Blackboard` 的 `RawPODMessageCpt` 与仅可移动编译期约束、无默认构造函数 POD 读写、创建期静态建表与 `OpenExisting` 附着、`resolve()` 与 `SlotHandle` 无哈希读写（`SlotSnapshot`、`readIfChanged()` 快路径与并发单调性、永不过期/零有效期/有限 TTL 槽位的惰性时钟重载、只读句柄转换、移动稳定性与 OFD 写锁交接）、纯别名子黑板、单调时钟过期、`getCount()` 单调性、16 层父子链、`add()` 重载别名转发、单槽 OFD 写权互斥与 `releaseWrite()`、多线程并发无撕裂压测、`fork()` 跨进程共享、`SIGKILL` 所有者恢复与非所有者写锁回收，以及双缓冲写中崩溃保旧快照与奇数 `slot_seq` 自愈验证。
- `StaticTransform` 与 `DynamicTransform` 的编译期写接口裁剪与 `noexcept` `try*` 契约、创建与全量/子集 `OpenExisting` 附着、父子层级绑定与空父名拦截、移动与自移动句柄稳定性（含被移走 `StaticTransform` 返回 `std::nullopt`）、按边 Linux OFD 写锁隔离与 `releaseWrite()` 交接、单时钟缺省 `setTransform()` 时间戳一致性、无参惰性时钟与显式 `now` 查询重载、计数短路 `syncEdge()`、按路径 TTL 过期判定、动态/静态/本地混合源的前移单位四元数校验及恢复（含损坏版本快路径短路与保留旧镜像验证）、在 `Eigen::internal::set_is_malloc_allowed(false)` 下验证的跨树联合 `tryLookupTransform()`/`tryLookupSE3()`/`tryCast()`、先 `fork()` 后映射的多写者并发，以及写者与所有者 `SIGKILL` 强制终止恢复验证。
- `miniawarch-comm-web` 的编译期 `ZenohPayloadType` 推导、`PublisherLikeCpt`/`SubscriberLikeCpt` 概念检查、精确 `std::span` 重载约束、`ZenohSession` 选项校验/`loan()`/`getZID()`/会话提前关闭安全、双会话回环 `RawPOD`、FlatBuffers `mar::msg::LogT`（工作区溢出、规范线编码、自定义编码覆盖与损坏字节拦截）、借用 `MemPool::ReadHandle` 零反序列化转发、`RawVariable`、分片 `ByteVector`、`UTF8String`、`Latest`/`Sequential` 拉取投递、通配符回调推送以及回调线程延迟 `close()`、开会话/关闭竞态句柄销毁和末会话释放安全验证。
- `comm/ipc/service` 的编译期 `ServicePayloadCpt`/`ServiceSpecCpt` 检查与 `kContractHash` 唯一性、非法名称/选项及重复绑定 `EADDRINUSE` 校验、单双模板参数 POD（含无默认构造函数 POD、`ServiceEmpty` 与 `LargePodPayload`）与 FlatBuffers（`LogT`）往返及容量上限、`SO_PEERCRED` 对端凭据、超长服务名前缀哈希消歧、回调失败/异常/未注册/回调内自调用 `stop()` 隔离、`callOptional()` 与 `callResilient()` 指数退避及永久错误早停、`callAsync()` 流水线/`QueueFull`/中途放弃/超时过期/游离 `PendingCall`、单槽位 `WaitSet` 多客户端聚合、`max_clients` 上限与透明重连、服务端与客户端双侧线缆畸形帧注入、`fork()` 跨进程调用与 `SIGKILL` 即刻重绑恢复，以及 `EPIPE`/`EMSGSIZE`/`EAGAIN` 传输边界验证。
